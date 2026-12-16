#pragma once
#include <mujoco/mujoco.h>
#include <array>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

struct SmcState {
  double q_ref=0,dq_ref=0,ddq_ref=0,error=0,velocity_error=0,s=0;
  double tau_equivalent=0,tau_linear=0,tau_switch=0,tau_raw=0,tau_command=0;
  bool saturated=false;
};

// Acceleration-normalized, model-assisted boundary-layer SMC for all 6N arm
// joints (N = 2 or 4 arms). Gripper/spindle coordinates remain independently actuated and their
// coupling/contact forces enter as disturbances, not canceled constraint forces.
class SmcController {
 public:
  SmcController(mjModel *m,mjData *d,const std::vector<int>& joints,const std::vector<int>& actuators,
                double lambda=16.,double ks=12.,double kr=8.,double phi=.04)
      :m_(m),d_(d),joints_(joints),acts_(actuators),lambda_(lambda),ks_(ks),kr_(kr),phi_(phi),
       states_(joints.size()),eq_(m->nv),linear_(m->nv),sw_(m->nv),eq_force_(m->nv),linear_force_(m->nv),sw_force_(m->nv) {
    if(joints.empty() || joints.size()!=actuators.size())throw std::invalid_argument("SMC requires one actuator per arm joint");
    for(double gain:{lambda,ks,kr,phi})if(!std::isfinite(gain) || gain<=0)throw std::invalid_argument("SMC gains must be finite and positive");
    for(size_t i=0;i<joints_.size();++i){
      const int a=acts_[i],j=joints_[i];
      if(m_->actuator_trntype[a]!=mjTRN_JOINT || m_->actuator_trnid[2*a]!=j ||
         std::abs(m_->actuator_gear[6*a]-1)>1e-12 || m_->actuator_dyntype[a]!=mjDYN_NONE || !m_->actuator_forcelimited[a])
        throw std::runtime_error("SMC requires direct unit-gear arm actuators with torque limits");
      m_->actuator_gaintype[a]=mjGAIN_FIXED;m_->actuator_biastype[a]=mjBIAS_NONE;
      mju_zero(m_->actuator_gainprm+mjNGAIN*a,mjNGAIN);m_->actuator_gainprm[mjNGAIN*a]=1;
      mju_zero(m_->actuator_biasprm+mjNBIAS*a,mjNBIAS);
      m_->actuator_ctrllimited[a]=1;
      m_->actuator_ctrlrange[2*a]=m_->actuator_forcerange[2*a];
      m_->actuator_ctrlrange[2*a+1]=m_->actuator_forcerange[2*a+1];
      states_[i].q_ref=d_->qpos[m_->jnt_qposadr[j]];d_->ctrl[a]=0;
      d_->qfrc_applied[m_->jnt_dofadr[j]]=0;
    }
  }
  void reference(size_t i,double q,double dq=0,double ddq=0){states_.at(i).q_ref=q;states_[i].dq_ref=dq;states_[i].ddq_ref=ddq;}
  const SmcState& state(size_t i)const{return states_.at(i);}
  size_t size()const{return states_.size();}
  double lambda()const{return lambda_;} double ks()const{return ks_;}
  double kr()const{return kr_;} double phi()const{return phi_;}
  void update(){
    // qpos/qvel have advanced since the last integration: refresh M, bias and
    // passive forces at the current state before forming the torque command.
    mj_fwdPosition(m_,d_);mj_fwdVelocity(m_,d_);
    std::fill(eq_.begin(),eq_.end(),0);std::fill(linear_.begin(),linear_.end(),0);std::fill(sw_.begin(),sw_.end(),0);
    for(size_t i=0;i<joints_.size();++i){
      auto &x=states_[i];const int dof=m_->jnt_dofadr[joints_[i]];
      x.error=d_->qpos[m_->jnt_qposadr[joints_[i]]]-x.q_ref;
      x.velocity_error=d_->qvel[dof]-x.dq_ref;x.s=x.velocity_error+lambda_*x.error;
      eq_[dof]=x.ddq_ref-lambda_*x.velocity_error;
      linear_[dof]=-ks_*x.s;sw_[dof]=-kr_*std::clamp(x.s/phi_,-1.,1.);
    }
    mj_mulM(m_,d_,eq_force_.data(),eq_.data());
    mj_mulM(m_,d_,linear_force_.data(),linear_.data());
    mj_mulM(m_,d_,sw_force_.data(),sw_.data());
    for(size_t i=0;i<joints_.size();++i){
      auto &x=states_[i];const int dof=m_->jnt_dofadr[joints_[i]],a=acts_[i];
      x.tau_equivalent=eq_force_[dof]+d_->qfrc_bias[dof]-d_->qfrc_passive[dof];
      x.tau_linear=linear_force_[dof];x.tau_switch=sw_force_[dof];
      x.tau_raw=x.tau_equivalent+x.tau_linear+x.tau_switch;
      if(!std::isfinite(x.tau_raw))throw std::runtime_error("SMC generated non-finite torque");
      x.tau_command=std::clamp(x.tau_raw,m_->actuator_forcerange[2*a],m_->actuator_forcerange[2*a+1]);
      x.saturated=std::abs(x.tau_raw-x.tau_command)>1e-9;
      // Gravity/bias already included above. No second feedforward injection.
      d_->qfrc_applied[dof]=0;d_->ctrl[a]=x.tau_command;
    }
  }
 private:
  mjModel *m_;mjData *d_;std::vector<int> joints_,acts_;
  double lambda_,ks_,kr_,phi_;std::vector<SmcState> states_;
  std::vector<mjtNum> eq_,linear_,sw_,eq_force_,linear_force_,sw_force_;
};
