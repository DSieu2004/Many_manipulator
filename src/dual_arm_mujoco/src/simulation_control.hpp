#pragma once

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <mujoco/mujoco.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include "arm_layout.hpp"
#include "smc_controller.hpp"
#include "trajectory_reference.hpp"

// All action callbacks and physics updates run on the viewer thread.
// Arms are discovered from the model (N = 2 in the two-arm cells, 4 in four-arm cells).
// Sequential mode keeps a global reservation. Parallel mode has per-arm reservations
// and group actions: one trajectory for any subset of arms with a single simulation
// start time, reserving only those arms (e.g. arms a+b share one plan while
// c and d run their own actions). "dual_arm_controller" remains as the legacy name.
class SimulationControl {
 public:
  using Follow = control_msgs::action::FollowJointTrajectory;
  using Grip = control_msgs::action::GripperCommand;
  using FollowHandle = rclcpp_action::ServerGoalHandle<Follow>;
  using GripHandle = rclcpp_action::ServerGoalHandle<Grip>;

  SimulationControl(rclcpp::Node &node, mjModel *model, mjData *data)
      : node_(node), m_(model), d_(data), prefixes_(arm_prefixes(model)) {
    parallel_ = node_.declare_parameter("parallel_control", false);
    // Conveyor picking closes the gripper while the arm tracks a moving item, so a
    // gripper goal may then run alongside an arm trajectory (never two gripper goals).
    concurrent_gripper_ = node_.declare_parameter("concurrent_gripper", false);
    speed_scale_ = node_.declare_parameter("motion_speed_scale", 1.0);
    if (!std::isfinite(speed_scale_) || speed_scale_ < 0.5 || speed_scale_ > 2.0)
      throw std::runtime_error("motion_speed_scale must be in [0.5, 2.0]");
    controller_name_ = node_.declare_parameter<std::string>("joint_controller", "pd");
    if (controller_name_ != "pd" && controller_name_ != "smc")
      throw std::runtime_error("joint_controller must be pd or smc");
    const double lambda=node_.declare_parameter("smc_lambda",16.0), ks=node_.declare_parameter("smc_ks",12.0),
      kr=node_.declare_parameter("smc_kr",8.0), phi=node_.declare_parameter("smc_phi",0.04);
    status_pub_ = node_.create_publisher<std_msgs::msg::String>("simulation_status", 10);
    arms_.resize(prefixes_.size());
    reserved_.assign(prefixes_.size(), false);
    for (size_t side = 0; side < arms_.size(); ++side) {
      auto &a = arms_[side];
      a.offset = side*6;
      a.name = prefixes_[side];
      for (const char *suffix : arm_joint_suffixes()) {
        const std::string actuator = a.name + "_" + suffix;
        a.names.push_back(actuator + "_joint");
        a.joints.push_back(id(mjOBJ_JOINT, a.names.back()));
        a.actuators.push_back(id(mjOBJ_ACTUATOR, actuator));
        all_joints_.push_back(a.joints.back());all_actuators_.push_back(a.actuators.back());
      }
      a.grip_actuator = id(mjOBJ_ACTUATOR, a.name + "_gripper_fingers_actuator");
      a.driver = id(mjOBJ_JOINT, a.name + "_gripper_right_driver_joint");
      follow_servers_.push_back(rclcpp_action::create_server<Follow>(&node_,
        a.name + "_arm_controller/follow_joint_trajectory",
        [this, side](const auto &, std::shared_ptr<const Follow::Goal> goal) {
          if (occupied(side) || faulted_ || !valid_trajectory(side, *goal))
            return rclcpp_action::GoalResponse::REJECT;
          reserved_[side] = true;
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](auto) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this, side](std::shared_ptr<FollowHandle> goal) {
          start_motion(goal, {static_cast<int>(side)});
          RCLCPP_INFO(node_.get_logger(), "%s: executing %zu trajectory points", arms_[side].name.c_str(), goal->get_goal()->trajectory.points.size());
        }));
      grip_servers_.push_back(rclcpp_action::create_server<Grip>(&node_,
        a.name + "_gripper_controller/gripper_cmd",
        [this, side](const auto &, std::shared_ptr<const Grip::Goal> goal) {
          const bool blocked = concurrent_gripper_ ? static_cast<bool>(arms_[side].grip) : occupied(side);
          if (blocked || faulted_ || !std::isfinite(goal->command.position) ||
              goal->command.position < 0 || goal->command.position > 0.085 || goal->command.max_effort != 0)
            return rclcpp_action::GoalResponse::REJECT;
          if (!concurrent_gripper_) reserved_[side] = true;
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](auto) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this, side](std::shared_ptr<GripHandle> goal) {
          auto &arm = arms_[side];
          arm.grip = goal;
          arm.start = d_->time;
          arm.initial_grip_ctrl = d_->ctrl[arm.grip_actuator];
        }));
    }
    if(controller_name_=="smc") smc_=std::make_unique<SmcController>(m_,d_,all_joints_,all_actuators_,lambda,ks,kr,phi);
    RCLCPP_INFO(node_.get_logger(),"Arm controller: %s (%zu arms, %zu joints, %.0f Hz)",controller_name_.c_str(),
      arms_.size(),all_joints_.size(),1/m_->opt.timestep);
    if (parallel_) {
      for (const char *name : {"dual_arm_controller/follow_joint_trajectory", "group_controller/follow_joint_trajectory"}) {
        group_servers_.push_back(rclcpp_action::create_server<Follow>(&node_, name,
          [this](const auto &, std::shared_ptr<const Follow::Goal> goal) {
            std::vector<int> group;
            if (faulted_ || !valid_group(*goal, group)) return rclcpp_action::GoalResponse::REJECT;
            for (int side : group) if (reserved_[side]) return rclcpp_action::GoalResponse::REJECT;
            for (int side : group) reserved_[side] = true;
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
          },
          [](auto) { return rclcpp_action::CancelResponse::ACCEPT; },
          [this](std::shared_ptr<FollowHandle> goal) {
            std::vector<int> group;
            valid_group(*goal->get_goal(), group);
            start_motion(goal, group);
            RCLCPP_INFO(node_.get_logger(), "Arms %s: synchronized %zu-joint trajectory, %zu points",
              label(group).c_str(), 6*group.size(), goal->get_goal()->trajectory.points.size());
          }));
      }
    }
    for (int body = 1; body < m_->nbody; ++body) {
      if (m_->body_jntnum[body] != 1 || m_->jnt_type[m_->body_jntadr[body]] != mjJNT_FREE) continue;
      const char *object = mj_id2name(m_, mjOBJ_BODY, body);
      if (!object) continue;
      object_ids_.push_back(body);
      object_pubs_.push_back(node_.create_publisher<geometry_msgs::msg::PoseStamped>(std::string(object) + "/pose", 10));
    }
  }

  bool faulted() const { return faulted_; }
  bool busy() const { return std::any_of(reserved_.begin(), reserved_.end(), [](bool r) { return r; }); }
  bool side_busy(int side) const { return reserved_.at(side); }
  bool motion_active(int side) const {
    return std::any_of(motions_.begin(), motions_.end(), [side](const Motion &mo) {
      return std::find(mo.arms.begin(), mo.arms.end(), side) != mo.arms.end(); });
  }
  bool gripper_active(int side) const { return static_cast<bool>(arms_[side].grip); }
  size_t arm_count() const { return arms_.size(); }
  const std::vector<std::string> &prefixes() const { return prefixes_; }

  bool uses_smc() const { return static_cast<bool>(smc_); }
  const std::string& controller_name()const{return controller_name_;}
  const SmcController* smc()const{return smc_.get();}
  double q_reference(size_t i)const{return smc_?smc_->state(i).q_ref:d_->ctrl[all_actuators_.at(i)];}
  void update() {
    if(!smc_)for (const auto &arm : arms_)
      for (int j : arm.joints) d_->qfrc_applied[m_->jnt_dofadr[j]] = d_->qfrc_bias[m_->jnt_dofadr[j]];
    if (!faulted_) {
      for (size_t i = 0; i < motions_.size() && !faulted_; ++i) update_motion(motions_[i]);
      motions_.erase(std::remove_if(motions_.begin(), motions_.end(), [](const Motion &mo) { return !mo.handle; }), motions_.end());
      for (size_t side = 0; side < arms_.size() && !faulted_; ++side) if (arms_[side].grip) update_grip(side);
    }
    if(smc_)smc_->update();
  }

 private:
  struct Motion {
    std::shared_ptr<FollowHandle> handle;
    std::vector<int> arms;
    TrajectoryReference reference;
    double start = 0, settled_since = -1, last_feedback = -1;
  };
  struct Arm {
    std::string name;
    size_t offset=0;
    std::vector<std::string> names;
    std::vector<int> joints, actuators;
    int grip_actuator = -1, driver = -1;
    double start = 0, initial_grip_ctrl = 0;
    std::shared_ptr<GripHandle> grip;
  };

  void start_motion(std::shared_ptr<FollowHandle> goal, std::vector<int> group) {
    Motion mo;
    mo.handle = goal; mo.arms = std::move(group);
    if (smc_) mo.reference = make_reference(goal->get_goal()->trajectory);
    mo.start = d_->time;
    motions_.push_back(std::move(mo));
  }

  void release(const Motion &mo) { for (int side : mo.arms) reserved_[side] = false; }

  void update_motion(Motion &mo) {
    auto &handle = mo.handle;
    const bool single = mo.arms.size() == 1;
    if (handle->is_canceling()) {
      for (int side : mo.arms) hold(arms_[side]);
      auto result = std::make_shared<Follow::Result>();
      if (single) result->error_string = "Canceled; holding current joint positions";
      handle->canceled(result); handle.reset(); release(mo); return;
    }
    const double t = d_->time - mo.start;
    const auto &traj = handle->get_goal()->trajectory;
    const auto &points = traj.points;
    size_t upper = 1;
    while (upper + 1 < points.size() && seconds(points[upper].time_from_start) < t) ++upper;
    const auto &p0 = points[upper - 1]; const auto &p1 = points[upper];
    const double alpha = std::clamp((t - seconds(p0.time_from_start)) /
      (seconds(p1.time_from_start) - seconds(p0.time_from_start)), 0.0, 1.0);
    const double finish = seconds(points.back().time_from_start);
    ReferenceSample smooth;
    if(smc_)smooth=mo.reference.sample(t);
    double error = 0, speed = 0;
    for (int side : mo.arms) {
      const auto &a = arms_[side];
      for (size_t j = 0; j < 6; ++j) {
        const auto col = std::find(traj.joint_names.begin(), traj.joint_names.end(), a.names[j]) - traj.joint_names.begin();
        const double target = smc_ ? smooth.q[col] : (t >= finish ? points.back().positions[col] :
          p0.positions[col] + alpha * (p1.positions[col] - p0.positions[col]));
        set_reference(a,j,target,smc_?smooth.dq[col]:0.,smc_?smooth.ddq[col]:0.);
        error = std::max(error, std::abs(target - d_->qpos[m_->jnt_qposadr[a.joints[j]]]));
        speed = std::max(speed, std::abs(d_->qvel[m_->jnt_dofadr[a.joints[j]]]));
      }
    }
    if (mo.last_feedback < 0 || d_->time - mo.last_feedback >= 0.02) {
      auto feedback = std::make_shared<Follow::Feedback>();
      feedback->header.stamp = rclcpp::Time(static_cast<int64_t>(d_->time * 1e9));
      feedback->desired.time_from_start = rclcpp::Duration::from_seconds(t);
      feedback->actual.time_from_start = feedback->desired.time_from_start;
      for (int side : mo.arms) {
        const auto &a = arms_[side];
        for (size_t j = 0; j < 6; ++j) {
          const int dof = m_->jnt_dofadr[a.joints[j]];
          const double desired = q_reference(a.offset+j);
          const double actual = d_->qpos[m_->jnt_qposadr[a.joints[j]]];
          feedback->joint_names.push_back(a.names[j]);
          feedback->desired.positions.push_back(desired);
          feedback->actual.positions.push_back(actual);
          feedback->error.positions.push_back(desired - actual);
          feedback->actual.velocities.push_back(d_->qvel[dof]);
          feedback->actual.effort.push_back(d_->qfrc_actuator[dof] + d_->qfrc_applied[dof]);
        }
      }
      handle->publish_feedback(feedback);
      mo.last_feedback = d_->time;
    }
    if (t >= finish) {
      if (error < 0.008 && speed < 0.03) {
        if (mo.settled_since < 0) mo.settled_since = d_->time;
        if (d_->time - mo.settled_since >= 0.15) {
          auto result = std::make_shared<Follow::Result>();
          result->error_code = Follow::Result::SUCCESSFUL;
          handle->succeed(result); handle.reset(); release(mo); return;
        }
      } else mo.settled_since = -1;
      if (t > finish + 5.0)
        fail(single ? "Trajectory failed to settle within 5 seconds" : "Synchronized trajectory did not settle");
    }
  }

  void update_grip(size_t side) {
    auto &a = arms_[side];
    const double t = (d_->time - a.start) * speed_scale_;
    if (a.grip->is_canceling()) {
      auto result = std::make_shared<Grip::Result>();
      a.grip->canceled(result); a.grip.reset(); if (!concurrent_gripper_) reserved_[side] = false; return;
    }
    const double target = 255.0 * (1.0 - a.grip->get_goal()->command.position / 0.085);
    const double alpha = std::clamp(t / 0.6, 0.0, 1.0);
    d_->ctrl[a.grip_actuator] = a.initial_grip_ctrl + alpha * (target - a.initial_grip_ctrl);
    if (t > 1.5) {
      auto result = std::make_shared<Grip::Result>();
      result->position = std::clamp(0.085 * (1.0 - d_->qpos[m_->jnt_qposadr[a.driver]] / 0.8), 0.0, 0.085);
      result->reached_goal = std::abs(result->position - a.grip->get_goal()->command.position) < 0.005;
      result->stalled = !result->reached_goal;
      a.grip->succeed(result); a.grip.reset(); if (!concurrent_gripper_) reserved_[side] = false;
    }
  }

 public:
  void monitor() {
    for (int c = 0; c < d_->ncon && !faulted_; ++c) {
      const auto &contact = d_->contact[c];
      if (contact.dist >= -0.003) continue;
      const char *a = mj_id2name(m_, mjOBJ_BODY, m_->geom_bodyid[contact.geom1]);
      const char *b = mj_id2name(m_, mjOBJ_BODY, m_->geom_bodyid[contact.geom2]);
      const int side_a = arm_of(prefixes_, a), side_b = arm_of(prefixes_, b);
      if ((side_a >= 0 && side_b >= 0 && side_a != side_b) ||
          (side_a >= 0 && b && std::string(b) == "table") ||
          (side_b >= 0 && a && std::string(a) == "table"))
        fail("Unexpected robot collision: " + std::string(a ? a : "world") + " / " + std::string(b ? b : "world"));
    }
  }

  void publish() {
    std_msgs::msg::String status;
    if (faulted_) status.data = "fault: " + fault_message_;
    else if (!busy()) status.data = "ready";
    else if (arms_.size() == 2) status.data = reserved_[0] && reserved_[1] ? "executing:both" : reserved_[0] ? "executing:" + arms_[0].name : "executing:" + arms_[1].name;
    else {
      std::vector<int> active;
      for (size_t i = 0; i < reserved_.size(); ++i) if (reserved_[i]) active.push_back(static_cast<int>(i));
      status.data = "executing:" + label(active);
    }
    status_pub_->publish(status);
    for (size_t i = 0; i < object_ids_.size(); ++i) {
      geometry_msgs::msg::PoseStamped msg;
      msg.header.frame_id = "world";
      msg.header.stamp = rclcpp::Time(static_cast<int64_t>(d_->time * 1e9));
      const auto *p = d_->xpos + 3 * object_ids_[i];
      const auto *q = d_->xquat + 4 * object_ids_[i];
      msg.pose.position.x = p[0]; msg.pose.position.y = p[1]; msg.pose.position.z = p[2];
      msg.pose.orientation.w = q[0]; msg.pose.orientation.x = q[1]; msg.pose.orientation.y = q[2]; msg.pose.orientation.z = q[3];
      object_pubs_[i]->publish(msg);
    }
  }

 private:
  bool occupied(size_t side) const { return parallel_ ? reserved_[side] : busy(); }

  std::string label(const std::vector<int> &group) const {
    std::string out;
    for (int side : group) out += (out.empty() ? "" : ",") + arms_[side].name;
    return out;
  }

  // A group trajectory names all six joints of each selected arm, once, and nothing else.
  bool valid_group(const Follow::Goal &goal, std::vector<int> &group) {
    const auto &source = goal.trajectory;
    group.clear();
    if (source.joint_names.empty() || source.joint_names.size() % 6 != 0) return false;
    for (size_t side = 0; side < arms_.size(); ++side)
      if (std::count(source.joint_names.begin(), source.joint_names.end(), arms_[side].names[0]))
        group.push_back(static_cast<int>(side));
    if (6 * group.size() != source.joint_names.size()) return false;
    for (int side : group) {
      Follow::Goal selected;
      selected.trajectory.header = source.header;
      selected.trajectory.joint_names = arms_[side].names;
      std::vector<size_t> columns;
      for (const auto &name : arms_[side].names) {
        if (std::count(source.joint_names.begin(), source.joint_names.end(), name) != 1) return false;
        columns.push_back(std::find(source.joint_names.begin(), source.joint_names.end(), name) - source.joint_names.begin());
      }
      for (const auto &point : source.points) {
        if (point.positions.size() != source.joint_names.size()) return false;
        trajectory_msgs::msg::JointTrajectoryPoint p;
        p.time_from_start = point.time_from_start;
        for (auto col : columns) p.positions.push_back(point.positions[col]);
        selected.trajectory.points.push_back(p);
      }
      if (!valid_trajectory(side, selected)) return false;
    }
    return true;
  }

  void set_reference(const Arm &a,size_t j,double q,double dq=0,double ddq=0){
    if(smc_)smc_->reference(a.offset+j,q,dq,ddq);else d_->ctrl[a.actuators[j]]=q;
  }
  static TrajectoryReference make_reference(const trajectory_msgs::msg::JointTrajectory &t){
    std::vector<double> times;std::vector<std::vector<double>> positions;
    for(const auto &p:t.points){times.push_back(seconds(p.time_from_start));positions.push_back(p.positions);}
    return TrajectoryReference(std::move(times),std::move(positions));
  }
  int id(int type, const std::string &name) const {
    const int result = mj_name2id(m_, type, name.c_str());
    if (result < 0) throw std::runtime_error("Missing control object: " + name);
    return result;
  }
  static double seconds(const builtin_interfaces::msg::Duration &duration) {
    return duration.sec + duration.nanosec * 1e-9;
  }
  void hold(const Arm &a) {
    for (size_t j = 0; j < 6; ++j) set_reference(a,j,d_->qpos[m_->jnt_qposadr[a.joints[j]]]);
  }
  bool valid_trajectory(size_t side, const Follow::Goal &goal) {
    const auto &a = arms_[side];
    const auto &traj = goal.trajectory;
    if (traj.joint_names.size() != 6 || traj.points.size() < 2) return false;
    if (traj.header.stamp.sec != 0 || traj.header.stamp.nanosec != 0) return false;
    for (const auto &name : a.names)
      if (std::count(traj.joint_names.begin(), traj.joint_names.end(), name) != 1) return false;
    double previous = -1;
    for (const auto &point : traj.points) {
      const double t = seconds(point.time_from_start);
      if (t < 0 || t <= previous || point.positions.size() != 6) return false;
      for (size_t col = 0; col < 6; ++col) {
        const auto index = std::find(a.names.begin(), a.names.end(), traj.joint_names[col]) - a.names.begin();
        const int joint = a.joints[index];
        if (!std::isfinite(point.positions[col]) || point.positions[col] < m_->jnt_range[2 * joint] ||
            point.positions[col] > m_->jnt_range[2 * joint + 1]) return false;
      }
      previous = t;
    }
    for (size_t col = 0; col < 6; ++col) {
      const auto index = std::find(a.names.begin(), a.names.end(), traj.joint_names[col]) - a.names.begin();
      if (std::abs(traj.points.front().positions[col] - d_->qpos[m_->jnt_qposadr[a.joints[index]]]) > 0.1) return false;
      for (size_t i = 1; i < traj.points.size(); ++i)
        if (std::abs(traj.points[i].positions[col] - traj.points[i - 1].positions[col]) /
            (seconds(traj.points[i].time_from_start) - seconds(traj.points[i - 1].time_from_start)) > 2.0) return false;
    }
    return true;
  }
  void fail(const std::string &message) {
    faulted_ = true; fault_message_ = message;
    RCLCPP_ERROR(node_.get_logger(), "%s", message.c_str());
    for (auto &a : arms_) {
      hold(a);
      if (a.grip) { a.grip->abort(std::make_shared<Grip::Result>()); a.grip.reset(); }
    }
    for (auto &mo : motions_) {
      if (!mo.handle) continue;
      auto result = std::make_shared<Follow::Result>();
      result->error_code = Follow::Result::PATH_TOLERANCE_VIOLATED; result->error_string = message;
      mo.handle->abort(result); mo.handle.reset();
    }
    std::fill(reserved_.begin(), reserved_.end(), false);
  }
  std::string controller_name_;
  std::vector<int> all_joints_,all_actuators_;
  std::unique_ptr<SmcController> smc_;
  rclcpp::Node &node_;
  mjModel *m_;
  mjData *d_;
  std::vector<std::string> prefixes_;
  std::vector<Arm> arms_;
  std::vector<Motion> motions_;
  std::vector<rclcpp_action::Server<Follow>::SharedPtr> follow_servers_, group_servers_;
  std::vector<rclcpp_action::Server<Grip>::SharedPtr> grip_servers_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  std::vector<int> object_ids_;
  std::vector<rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr> object_pubs_;
  std::vector<bool> reserved_;
  bool parallel_ = false;
  double speed_scale_ = 1.0;
  bool concurrent_gripper_ = false;
  bool faulted_ = false;
  std::string fault_message_;
};
