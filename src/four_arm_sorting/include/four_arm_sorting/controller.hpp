#pragma once
#include "four_arm_sorting/dynamics.hpp"

namespace four_arm_sorting {
// Joint torque law for one arm: computed-torque feed-forward from the library's own dynamics
// plus super-twisting sliding mode feedback, with a momentum observer for external torque.
//
//   e = q - qd,  s = de + L e
//   a = ddqd - L de - Ks s - K1 |s|^1/2 sat(s/phi) + z,   dz/dt = -K2 sat(s/phi)
//   tau = M(q) a + h(q, dq) + D dq,  clipped to the actuator limits
//
// z is the integral term that removes constant model error (unknown payload, friction) with a
// continuous torque; it is frozen while the torque is clipped and bounded by z_max.
class SuperTwisting {
 public:
  // The wrists have 10-50 times less inertia than the shoulder, so the same contact force moves
  // them much more; they get proportionally stiffer feedback.
  struct Gains {
    Vec6 lambda = (Vec6() << 20, 20, 22, 35, 35, 35).finished();
    Vec6 ks = (Vec6() << 20, 20, 25, 50, 50, 50).finished();
    Vec6 k1 = (Vec6() << 6, 6, 8, 15, 15, 15).finished();
    Vec6 k2 = (Vec6() << 60, 60, 80, 200, 200, 200).finished();
    Vec6 z_max = (Vec6() << 25, 25, 40, 120, 120, 120).finished();
    Vec6 kr = Vec6::Zero();   // first-order switching gain; only the boundary-layer comparison sets it
    double phi = 0.02, observer = 40;
  };
  struct Output { Vec6 tau, error, s, z, external; bool saturated = false; };   // z: integral state used in this update

  SuperTwisting() = default;
  explicit SuperTwisting(Gains g) : g_(g) {}
  void reset(const Vec6 &q, const Vec6 &v);
  void payload(double kg) { payload_ = kg; }
  Output update(const Arm &arm, const Vec6 &q, const Vec6 &v, const State &ref, double dt);

 private:
  Gains g_;
  Dynamics dyn_;
  double payload_ = 0;
  Vec6 z_ = Vec6::Zero(), residual_ = Vec6::Zero(), integral_ = Vec6::Zero(), last_tau_ = Vec6::Zero();
  bool started_ = false;
};
}  // namespace four_arm_sorting
