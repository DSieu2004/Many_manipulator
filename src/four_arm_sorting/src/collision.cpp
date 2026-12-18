#include "four_arm_sorting/collision.hpp"

#include <algorithm>

namespace four_arm_sorting {
double distance(const Capsule &p, const Capsule &q) {
  const V3 d1 = p.b - p.a, d2 = q.b - q.a, r = p.a - q.a;
  const double a = d1.squaredNorm(), e = d2.squaredNorm(), f = d2.dot(r);
  double s = 0, t = 0;
  if (a <= 1e-12 && e <= 1e-12) return r.norm() - p.r - q.r;
  if (a <= 1e-12) t = std::clamp(f / e, 0.0, 1.0);
  else {
    const double c = d1.dot(r);
    if (e <= 1e-12) s = std::clamp(-c / a, 0.0, 1.0);
    else {
      const double b = d1.dot(d2), den = a * e - b * b;
      s = den > 1e-12 ? std::clamp((b * f - c * e) / den, 0.0, 1.0) : 0.0;
      t = (b * s + f) / e;
      if (t < 0) { t = 0; s = std::clamp(-c / a, 0.0, 1.0); }
      else if (t > 1) { t = 1; s = std::clamp((b - c) / a, 0.0, 1.0); }
    }
  }
  return (p.a + s * d1 - q.a - t * d2).norm() - p.r - q.r;
}

double distance(const Capsule &c, const Box &b) {
  // Point-to-box distance is convex along the segment: golden-section search.
  auto f = [&](double s) {
    const V3 x = c.a + s * (c.b - c.a);
    return (x - x.cwiseMax(b.lo).cwiseMin(b.hi)).norm();
  };
  const double g = 0.6180339887498949;
  double lo = 0, hi = 1, x1 = 1 - g, x2 = g, f1 = f(x1), f2 = f(x2);
  for (int i = 0; i < 18; ++i) {
    if (f1 < f2) { hi = x2; x2 = x1; f2 = f1; x1 = hi - g * (hi - lo); f1 = f(x1); }
    else { lo = x1; x1 = x2; f1 = f2; x2 = lo + g * (hi - lo); f2 = f(x2); }
  }
  return std::min({f1, f2, f(0), f(1)}) - c.r;
}

ArmShape armShape(const Arm &arm, const Vec6 &q) {
  const auto f = arm.links(q);
  const Pose t = arm.tcp(f);
  ArmShape s;
  int n = 0;
  auto add = [&](const Pose &p, V3 a, V3 b, double r) { s.c[n++] = {p * a, p * b, r}; };
  add(f[0], V3(0, 0, -0.07), V3(0, 0, 0.03), 0.078);
  add(f[1], V3(0, -0.13, 0), V3(0, 0.03, 0), 0.078);
  add(f[1], V3(0, 0, 0), V3(0, 0, 0.60), 0.060);
  add(f[2], V3(0, 0.015, 0), V3(0, 0.145, 0), 0.058);
  add(f[2], V3(0, 0, 0.01), V3(0, 0, 0.57), 0.043);
  add(f[3], V3(0, -0.01, 0), V3(0, 0.13, 0), 0.050);
  add(f[4], V3(0, 0, -0.015), V3(0, 0, 0.115), 0.046);
  add(f[4], V3(0, -0.015, 0.12), V3(0, 0.071, 0.12), 0.046);
  add(f[5], V3(0, 0.06, 0), V3(0, 0.09, 0), 0.056);
  // Tool, in the TCP frame (z = approach, y = finger opening).
  add(t, V3(0, 0, -0.125), V3(0, 0, -0.075), 0.057);
  add(t, V3(0, -0.045, -0.09), V3(0, 0.045, -0.09), 0.037);
  add(t, V3(0, 0.060, -0.07), V3(0, 0.060, -0.005), 0.027);
  add(t, V3(0, -0.060, -0.07), V3(0, -0.060, -0.005), 0.027);
  add(t, V3(0, 0, 0), V3(0, 0, 0), 0.043);  // item between the fingers
  V3 lo = V3::Constant(1e9), hi = -lo;
  for (const auto &c : s.c)
    for (const V3 &p : {c.a, c.b}) {
      lo = lo.cwiseMin(p - V3::Constant(c.r));
      hi = hi.cwiseMax(p + V3::Constant(c.r));
    }
  s.center = 0.5 * (lo + hi);
  s.radius = 0.5 * (hi - lo).norm();
  return s;
}

double distance(const ArmShape &a, const ArmShape &b, double cutoff) {
  const double far = (a.center - b.center).norm() - a.radius - b.radius;
  if (far > cutoff) return far;
  double best = 1e9;
  for (const auto &c : a.c)
    for (const auto &d : b.c) {
      // Cheap bound from the midpoints before the exact segment distance.
      const double bound = 0.5 * ((c.a + c.b) - (d.a + d.b)).norm() - 0.5 * ((c.b - c.a).norm() + (d.b - d.a).norm()) - c.r - d.r;
      if (bound < best) best = std::min(best, distance(c, d));
    }
  return best;
}

double selfDistance(const ArmShape &s) {
  double best = 1e9;
  for (int i = 6; i < kBodyCapsules; ++i)
    for (int j = 0; j < (i < 9 ? 3 : 5); ++j) best = std::min(best, distance(s.c[i], s.c[j]));
  return best;
}

double distance(const ArmShape &s, const std::vector<Box> &world, int first, int last) {
  double best = 1e9;
  for (int i = first; i < last; ++i)
    for (const auto &b : world) {
      const V3 mid = 0.5 * (s.c[i].a + s.c[i].b);
      const double bound = (mid - mid.cwiseMax(b.lo).cwiseMin(b.hi)).norm() - 0.5 * (s.c[i].b - s.c[i].a).norm() - s.c[i].r;
      if (bound < best) best = std::min(best, distance(s.c[i], b));
    }
  return best;
}
}  // namespace four_arm_sorting
