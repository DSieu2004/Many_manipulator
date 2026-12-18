#include "four_arm_sorting/controller.hpp"

namespace four_arm_sorting {
void SuperTwisting::reset(const Vec6 &, const Vec6 &) {
  z_.setZero();
  residual_.setZero();
  started_ = false;
}

SuperTwisting::Output SuperTwisting::update(const Arm &arm, const Vec6 &q, const Vec6 &v, const State &ref, double dt) {
  const auto t = dyn_.terms(arm, q, v, payload_);
  const Vec6 damping = Dynamics::damping().cwiseProduct(v), limit = Dynamics::torqueLimit();
  Output o;

  // Momentum observer: r -> external torque. p = M dq, dp/dt = tau - D dq + C^T dq - g + tau_ext,
  // with C^T dq = dM/dt dq - C dq and dM/dt dq taken as a directional derivative.
  const double eps = 1e-5;
  const Vec6 dMv = (dyn_.terms(arm, q + eps * v, v, payload_).M - t.M) * v / eps;
  const Vec6 p = t.M * v, drift = dMv - t.bias;
  if (!started_) { integral_ = p; started_ = true; last_tau_ = t.bias; }
  integral_ += (last_tau_ - damping + drift + residual_) * dt;
  residual_ = g_.observer * (p - integral_);
  o.external = residual_;

  o.error = q - ref.q;
  const Vec6 de = v - ref.v;
  o.s = de + g_.lambda.cwiseProduct(o.error);
  const Vec6 sat = (o.s / g_.phi).cwiseMax(-1).cwiseMin(1);
  const Vec6 root = o.s.cwiseAbs().cwiseSqrt().cwiseProduct(sat);
  const Vec6 a = ref.a - g_.lambda.cwiseProduct(de) - g_.ks.cwiseProduct(o.s) - g_.k1.cwiseProduct(root) - g_.kr.cwiseProduct(sat) + z_;
  o.z = z_;
  const Vec6 raw = t.M * a + t.bias + damping;
  o.tau = raw.cwiseMax(-limit).cwiseMin(limit);
  o.saturated = (raw - o.tau).cwiseAbs().maxCoeff() > 1e-9;
  if (!o.saturated) z_ = (z_ - dt * g_.k2.cwiseProduct(sat)).cwiseMax(-g_.z_max).cwiseMin(g_.z_max);
  last_tau_ = o.tau;
  return o;
}
}  // namespace four_arm_sorting
