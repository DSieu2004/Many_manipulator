#pragma once
#include "four_arm_sorting/kinematics.hpp"

namespace four_arm_sorting {
// Rigid-body model of the arm: inertia matrix, gravity/Coriolis bias, joint damping.
// Inertial data: UR10e links from the MuJoCo Menagerie model, last link lumped with the 2F-85.
class Dynamics {
 public:
  struct Terms { Mat6 M; Vec6 bias; Vec6 gravity; };
  // payload: point mass held at the TCP (kg).
  Terms terms(const Arm &arm, const Vec6 &q, const Vec6 &v, double payload = 0) const;
  static Vec6 damping() { return (Vec6() << 10, 10, 5, 2, 2, 2).finished(); }
  static Vec6 torqueLimit() { return (Vec6() << 330, 330, 150, 56, 56, 56).finished(); }
  static constexpr double kArmature = 0.1, kGravity = 9.81;
};
}  // namespace four_arm_sorting
