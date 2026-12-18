#include "four_arm_sorting/dynamics.hpp"

namespace four_arm_sorting {
namespace {
struct Link { double m; V3 c; V3 I; };
const std::array<Link, 6> kLinks{{{7.778, V3(0, 0, 0), V3(0.0314743, 0.0314743, 0.0218756)},
                                  {12.93, V3(0, 0, 0.3065), V3(0.423074, 0.423074, 0.0363656)},
                                  {3.87, V3(0, 0, 0.2855), V3(0.11059, 0.11059, 0.0108844)},
                                  {1.96, V3(0, 0.135, 0), V3(0.00510825, 0.00510825, 0.0055125)},
                                  {1.96, V3(0, 0, 0.12), V3(0.00510825, 0.00510825, 0.0055125)},
                                  {1.2546083, V3(-6e-5, 0.137871, -1e-5), V3(0.00156285, 0.00078453, 0.00190943)}}};
}  // namespace

Dynamics::Terms Dynamics::terms(const Arm &arm, const Vec6 &q, const Vec6 &v, double payload) const {
  const auto f = arm.links(q);
  std::array<V3, 6> z;
  for (int i = 0; i < 6; ++i) z[i] = Arm::axis(f, i);
  Terms t;
  t.M = Mat6::Zero();
  t.bias = t.gravity = Vec6::Zero();
  // Forward recursion of velocities and velocity-product accelerations (zero joint acceleration).
  V3 w = V3::Zero(), dw = V3::Zero(), acc = V3::Zero(), origin = f[0].p;
  Eigen::Matrix<double, 3, 6> Jv, Jw = Eigen::Matrix<double, 3, 6>::Zero();
  auto add = [&](double m, const V3 &c, const M3 &I, int last) {
    Jv.setZero();
    for (int j = 0; j <= last; ++j) Jv.col(j) = z[j].cross(c - f[j].p);
    const V3 r = c - f[last].p;
    const V3 ac = acc + dw.cross(r) + w.cross(w.cross(r));
    t.M.noalias() += m * Jv.transpose() * Jv + Jw.transpose() * I * Jw;
    t.gravity += Jv.transpose() * V3(0, 0, m * kGravity);
    t.bias += Jv.transpose() * (m * (ac + V3(0, 0, kGravity))) + Jw.transpose() * (I * dw + w.cross(I * w));
  };
  for (int i = 0; i < 6; ++i) {
    const V3 r = f[i].p - origin;
    acc += dw.cross(r) + w.cross(w.cross(r));
    origin = f[i].p;
    dw += w.cross(z[i] * v[i]);
    w += z[i] * v[i];
    Jw.col(i) = z[i];
    const Link &l = kLinks[i];
    add(l.m, f[i] * l.c, f[i].R * l.I.asDiagonal() * f[i].R.transpose(), i);
  }
  if (payload > 0) add(payload, arm.tcp(f).p, M3::Zero(), 5);
  t.M.diagonal().array() += kArmature;
  return t;
}
}  // namespace four_arm_sorting
