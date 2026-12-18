#pragma once
#include <Eigen/Dense>
#include <array>
#include <cmath>
#include <vector>

// four_arm_sorting core library: depends on Eigen only (no MuJoCo, ROS or planning library).
namespace four_arm_sorting {
using V3 = Eigen::Vector3d;
using M3 = Eigen::Matrix3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat6 = Eigen::Matrix<double, 6, 6>;

struct Pose {
  M3 R = M3::Identity();
  V3 p = V3::Zero();
  Pose operator*(const Pose &o) const { return {R * o.R, R * o.p + p}; }
  V3 operator*(const V3 &x) const { return R * x + p; }
};

inline M3 rotY(double a) { return Eigen::AngleAxisd(a, V3::UnitY()).toRotationMatrix(); }
inline M3 rotZ(double a) { return Eigen::AngleAxisd(a, V3::UnitZ()).toRotationMatrix(); }
inline double wrapPi(double a) { return std::remainder(a, 2 * M_PI); }

// Joint-space state at one instant.
struct State {
  Vec6 q = Vec6::Zero(), v = Vec6::Zero(), a = Vec6::Zero();
};

// Motion limits used by the planner. Speeds are 90 % of the UR10e data sheet
// (120 deg/s shoulder, 180 deg/s elbow and wrists); accelerations are a design choice.
struct Limits {
  Vec6 v = (Vec6() << 1.88, 1.88, 2.82, 2.82, 2.82, 2.82).finished();
  Vec6 a = (Vec6() << 8, 8, 10, 14, 14, 14).finished();
};
}  // namespace four_arm_sorting
