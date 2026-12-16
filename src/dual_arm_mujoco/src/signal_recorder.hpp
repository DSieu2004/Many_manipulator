#pragma once
#include <mujoco/mujoco.h>
#include "arm_layout.hpp"
#include "simulation_control.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <locale>

// Records the actual simulation thread, including planning waits and gripper phases.
// One row per 2 ms step. No ROS subscription queue or Python planner can drop rows.
class SignalRecorder {
 public:
  SignalRecorder(const std::string &directory, const mjModel *model)
      : directory_(directory), m_(model), started_(std::chrono::steady_clock::now()) {
    std::filesystem::create_directories(directory_);
    if (std::filesystem::exists(directory_ / "control_signals.csv"))
      throw std::runtime_error("Recording already exists; use a new output directory");
    signals_.open(directory_ / "control_signals.csv");
    raw_.open(directory_ / "raw_state.csv");
    if (!signals_ || !raw_) throw std::runtime_error("Cannot open signal recording files");
    for (auto *stream : {&signals_, &raw_}) {
      stream->imbue(std::locale::classic());
      *stream << std::setprecision(10) << "time_s,wall_time_s,phase";
    }
    prefixes_ = arm_prefixes(m_);
    for (const std::string &side : prefixes_) {
      signals_ << ',' << side << "_motion_active," << side << "_gripper_active";
      int index = 0;
      for (const char *suffix : arm_joint_suffixes()) {
        ++index;
        const std::string actuator = side + "_" + suffix;
        const int joint = mj_name2id(m_, mjOBJ_JOINT, (actuator + "_joint").c_str());
        const int act = mj_name2id(m_, mjOBJ_ACTUATOR, actuator.c_str());
        if (joint < 0 || act < 0) throw std::runtime_error("Recorder cannot resolve joint " + actuator);
        joints_.push_back(joint); actuators_.push_back(act);
        for (const char *field : {"q_ref_rad", "q_rad", "dq_rad_s", "ddq_rad_s2", "tau_pd_Nm", "tau_ff_Nm", "tau_cmd_Nm"})
          signals_ << ',' << side << "_j" << index << '_' << field;
        for(const char *field:{"dq_ref_rad_s","ddq_ref_rad_s2","smc_error_rad","smc_velocity_error_rad_s",
            "smc_s_rad_s","smc_tau_equivalent_Nm","smc_tau_linear_Nm","smc_tau_switch_Nm","smc_tau_requested_Nm","smc_torque_saturated"})
          signals_ << ',' << side << "_j" << index << '_' << field;
      }
      const int grip = mj_name2id(m_, mjOBJ_ACTUATOR, (side + "_gripper_fingers_actuator").c_str());
      const int driver = mj_name2id(m_, mjOBJ_JOINT, (side + "_gripper_right_driver_joint").c_str());
      const int tcp = mj_name2id(m_, mjOBJ_SITE, (side + "_gripper_pinch").c_str());
      if (grip < 0 || driver < 0 || tcp < 0) throw std::runtime_error("Recorder cannot resolve gripper/TCP");
      grippers_.push_back(grip); drivers_.push_back(driver); sites_.push_back(tcp);
      signals_ << ',' << side << "_gripper_ctrl_0_255," << side << "_gripper_actuator_force,"
               << side << "_gripper_driver_q_rad," << side << "_gripper_aperture_est_m";
      for (const char *field : {"x_m", "y_m", "z_m", "qw", "qx", "qy", "qz"})
        signals_ << ',' << side << "_tcp_" << field;
    }
    for (int b = 1; b < m_->nbody; ++b) {
      if (m_->body_jntnum[b] == 1 && m_->jnt_type[m_->body_jntadr[b]] == mjJNT_FREE) {
        bodies_.push_back(b);
        for (const char *field : {"x_m", "y_m", "z_m", "qw", "qx", "qy", "qz"})
          signals_ << ',' << mj_id2name(m_, mjOBJ_BODY, b) << '_' << field;
      }
    }
    // Auxiliary scalar joints include spindle and thread coordinates in assembly scenes.
    for (int j=0;j<m_->njnt;++j) {
      if (m_->jnt_type[j]!=mjJNT_SLIDE && m_->jnt_type[j]!=mjJNT_HINGE) continue;
      const char *name=mj_id2name(m_,mjOBJ_JOINT,j);
      if (!name || (std::string(name).find("spindle")==std::string::npos &&
          std::string(name).find("bolt_")!=0)) continue;
      auxiliary_.push_back(j);
      for(const char *field:{"position","velocity","actuator_force","reference"})
        signals_ << ",aux_" << name << '_' << field;
    }
    for(int e=0;e<m_->neq;++e) {
      const char *name=mj_id2name(m_,mjOBJ_EQUALITY,e);
      if(name && std::string(name).find("_engage")!=std::string::npos) {
        engagements_.push_back(e); signals_ << ',' << name << "_active";
      }
    }
    signals_ << ",controller_smc_enabled,smc_phi_rad_s\n";
    columns(raw_, "qpos", m_->nq); columns(raw_, "qvel", m_->nv); columns(raw_, "qacc", m_->nv);
    columns(raw_, "ctrl", m_->nu); columns(raw_, "actuator_force", m_->nu);
    columns(raw_, "qfrc_actuator", m_->nv); columns(raw_, "qfrc_applied", m_->nv);
    columns(raw_, "qfrc_constraint", m_->nv);
    raw_ << '\n';
  }

  ~SignalRecorder() { if (active_) finish("interrupted"); }
  bool active() const { return active_; }
  void phase(std::string value) {
    for (char &c : value) if (c == ',' || c == '\n' || c == '\r') c = ';';
    phase_ = value;
  }

  void write(const mjData *d, const SimulationControl *control) {
    if (!active_) return;
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count();
    if (rows_ == 0) first_time_ = d->time;
    controller_name_=control?control->controller_name():"none";
    if(control && control->smc()) {
      lambda_=control->smc()->lambda();ks_=control->smc()->ks();kr_=control->smc()->kr();phi_=control->smc()->phi();
    }
    last_time_ = d->time;
    for (auto *stream : {&signals_, &raw_}) *stream << d->time << ',' << wall << ',' << phase_;
    for (int side = 0; side < static_cast<int>(prefixes_.size()); ++side) {
      signals_ << ',' << (control && control->motion_active(side)) << ',' << (control && control->gripper_active(side));
      for (int j = side * 6; j < (side + 1) * 6; ++j) {
        const int dof = m_->jnt_dofadr[joints_[j]];
        const bool smc=control && control->uses_smc();
        const double actuator=d->qfrc_actuator[dof],applied=d->qfrc_applied[dof];
        const double ref=control?control->q_reference(j):d->ctrl[actuators_[j]];
        signals_ << ',' << ref << ',' << d->qpos[m_->jnt_qposadr[joints_[j]]]
                 << ',' << d->qvel[dof] << ',' << d->qacc[dof] << ',' << (smc?0:actuator)
                 << ',' << (smc?0:applied) << ',' << actuator+applied;
        const SmcState x=smc?control->smc()->state(j):SmcState{};
        signals_ << ',' << x.dq_ref << ',' << x.ddq_ref << ',' << x.error << ',' << x.velocity_error
                 << ',' << x.s << ',' << x.tau_equivalent << ',' << x.tau_linear << ',' << x.tau_switch
                 << ',' << x.tau_raw << ',' << static_cast<int>(x.saturated);
      }
      const double driver = d->qpos[m_->jnt_qposadr[drivers_[side]]];
      signals_ << ',' << d->ctrl[grippers_[side]] << ',' << d->actuator_force[grippers_[side]] << ',' << driver
               << ',' << std::clamp(0.085 * (1 - driver / 0.8), 0.0, 0.085);
      values(signals_, d->site_xpos + 3 * sites_[side], 3);
      mjtNum quat[4]; mjtNum matrix[9];
      for (int i = 0; i < 9; ++i) matrix[i] = d->site_xmat[9 * sites_[side] + i];
      mju_mat2Quat(quat, matrix); values(signals_, quat, 4);
    }
    for (int b : bodies_) { values(signals_, d->xpos + 3 * b, 3); values(signals_, d->xquat + 4 * b, 4); }
    for(int j:auxiliary_) {
      int act=-1;
      for(int a=0;a<m_->nu;++a) if(m_->actuator_trntype[a]==mjTRN_JOINT && m_->actuator_trnid[2*a]==j) {act=a;break;}
      signals_ << ',' << d->qpos[m_->jnt_qposadr[j]] << ',' << d->qvel[m_->jnt_dofadr[j]]
               << ',' << d->qfrc_actuator[m_->jnt_dofadr[j]] << ',' << (act>=0?d->ctrl[act]:0);
    }
    for(int e:engagements_) signals_ << ',' << static_cast<int>(d->eq_active[e]);
    signals_ << ',' << (control && control->uses_smc()) << ',' << phi_ << '\n';
    values(raw_, d->qpos, m_->nq); values(raw_, d->qvel, m_->nv); values(raw_, d->qacc, m_->nv);
    values(raw_, d->ctrl, m_->nu); values(raw_, d->actuator_force, m_->nu);
    values(raw_, d->qfrc_actuator, m_->nv); values(raw_, d->qfrc_applied, m_->nv);
    values(raw_, d->qfrc_constraint, m_->nv); raw_ << '\n';
    ++rows_;
    if (rows_ % 50 == 0) { signals_.flush(); raw_.flush(); }  // Live readers see data every 100 ms.
    if (!signals_ || !raw_) throw std::runtime_error("Signal recording write failed");
  }

  void finish(const std::string &status = "complete") {
    if (!active_) return;
    signals_.flush(); raw_.flush(); signals_.close(); raw_.close(); active_ = false;
    std::ofstream manifest(directory_ / "recording.json");
    manifest << std::setprecision(12) << "{\n  \"status\": \"" << status << "\",\n  \"rows\": " << rows_
             << ",\n  \"timestep_s\": " << m_->opt.timestep << ",\n  \"first_time_s\": " << first_time_
             << ",\n  \"last_time_s\": " << last_time_ << ",\n  \"nq\": " << m_->nq << ",\n  \"nv\": " << m_->nv
             << ",\n  \"nu\": " << m_->nu << ",\n  \"arms\": [";
    for (size_t i = 0; i < prefixes_.size(); ++i) manifest << (i ? "," : "") << '"' << prefixes_[i] << '"';
    manifest << "],\n  \"joint_names\": [";
    for (size_t i = 0; i < joints_.size(); ++i) {
      if (i) manifest << ',';
      manifest << '"' << mj_id2name(m_, mjOBJ_JOINT, joints_[i]) << '"';
    }
    manifest << "],\n  \"raw_qpos_addresses\": [";
    for (size_t i = 0; i < joints_.size(); ++i) { if (i) manifest << ','; manifest << m_->jnt_qposadr[joints_[i]]; }
    manifest << "],\n  \"actuator_names\": [";
    for (int i = 0; i < m_->nu; ++i) {
      if (i) manifest << ',';
      const char *name = mj_id2name(m_, mjOBJ_ACTUATOR, i);
      manifest << '"' << (name ? name : "unnamed") << '"';
    }
    manifest << "],\n  \"joint_map\": [";
    for (int i = 0; i < m_->njnt; ++i) {
      if (i) manifest << ',';
      const char *name = mj_id2name(m_, mjOBJ_JOINT, i);
      manifest << "{\"name\":\"" << (name ? name : "unnamed") << "\",\"type\":" << m_->jnt_type[i]
               << ",\"qpos_address\":" << m_->jnt_qposadr[i] << ",\"qvel_address\":" << m_->jnt_dofadr[i] << '}';
    }
    manifest << "],\n  \"controller\": \"" << controller_name_ << "\",\n  \"arm_ctrl_unit\": \""
             <<(controller_name_=="smc"?"Nm":"rad")<<"\",\n  \"reference_interpolator\": \""
             <<(controller_name_=="smc"?"C2_quintic_Hermite":"linear")<<"\",\n  \"smc\": {\"lambda\":"<<lambda_
             <<",\"ks\":"<<ks_<<",\"kr\":"<<kr_<<",\"phi\":"<<phi_<<"},\n"
             << "  \"control_signals\": \"control_signals.csv\",\n  \"raw_state\": \"raw_state.csv\"\n}\n";
  }

 private:
  template <class N> static void columns(std::ostream &out, const char *name, N count) {
    for (N i = 0; i < count; ++i) out << ',' << name << '_' << i;
  }
  template <class T, class N> static void values(std::ostream &out, const T *v, N count) {
    for (N i = 0; i < count; ++i) out << ',' << v[i];
  }
  std::filesystem::path directory_;
  const mjModel *m_;
  std::ofstream signals_, raw_;
  std::chrono::steady_clock::time_point started_;
  std::vector<std::string> prefixes_;
  std::vector<int> joints_, actuators_, grippers_, drivers_, sites_, bodies_;
  std::vector<int> auxiliary_, engagements_;
  std::string phase_ = "initializing";
  std::uint64_t rows_ = 0;
  double first_time_ = 0, last_time_ = 0;
  bool active_ = true;
  std::string controller_name_="none";
  double lambda_=0,ks_=0,kr_=0,phi_=0;
};
