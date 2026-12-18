#include "four_arm_sorting/kinematics.hpp"

namespace four_arm_sorting {
namespace {
constexpr double kH = 0.181, kA2 = 0.613, kA3 = 0.571, kD4 = 0.174, kD5 = 0.12;
}

Pose Arm::tool() {
  Pose t;
  t.R << 0, 1, 0, 0, 0, 1, 1, 0, 0;
  t.p = V3(0, kToolLength, 0);
  return t;
}

Arm::Frames Arm::links(const Vec6 &q) const {
  Frames f;
  f[0] = base_ * Pose{rotZ(q[0]), V3(0, 0, kH)};
  f[1] = f[0] * Pose{rotY(M_PI / 2 + q[1]), V3(0, 0.176, 0)};
  f[2] = f[1] * Pose{rotY(q[2]), V3(0, -0.137, kA2)};
  f[3] = f[2] * Pose{rotY(M_PI / 2 + q[3]), V3(0, 0, kA3)};
  f[4] = f[3] * Pose{rotZ(q[4]), V3(0, 0.135, 0)};
  f[5] = f[4] * Pose{rotY(q[5]), V3(0, 0, kD5)};
  return f;
}

Mat6 Arm::jacobian(const Frames &f, const V3 &point) const {
  Mat6 J;
  for (int i = 0; i < 6; ++i) {
    const V3 z = axis(f, i);
    J.block<3, 1>(0, i) = z.cross(point - f[i].p);
    J.block<3, 1>(3, i) = z;
  }
  return J;
}

// Geometry used below (base frame, x' = after rotating by -q1): every pitch axis is y', so the
// wrist centre W satisfies W.y' = d4; the tool direction gives q5 and the pitch sum; the rest
// is a planar two-link problem.
std::vector<Vec6> Arm::ik(const Pose &target) const {
  std::vector<Vec6> out;
  const M3 R = base_.R.transpose() * target.R * tool().R.transpose();  // last link in the base frame
  const V3 p = base_.R.transpose() * (target.p - base_.p);
  const V3 w = p - kToolLength * R.col(1);
  const double r = std::hypot(w.x(), w.y());
  if (r < kD4 + 1e-9) return out;
  const double phi = std::atan2(w.y(), w.x()), off = std::asin(kD4 / r);
  for (double q1 : {phi - off, phi - M_PI + off}) {
    const M3 R1 = rotZ(-q1) * R;
    const V3 a = R1.col(1), w1 = rotZ(-q1) * w;
    const double c5 = std::clamp(a.y(), -1.0, 1.0);
    for (double q5 : {std::acos(c5), -std::acos(c5)}) {
      const double s5 = std::sin(q5);
      if (std::abs(s5) < 1e-6) continue;  // wrist singularity
      const double theta = std::atan2(a.z() / s5, -a.x() / s5);
      const M3 R6 = (rotY(theta) * rotZ(q5)).transpose() * R1;
      const double q6 = std::atan2(R6(0, 2), R6(0, 0));
      const double x = w1.x() - kD5 * std::sin(theta), z = w1.z() - kD5 * std::cos(theta) - kH;
      const double c3 = (x * x + z * z - kA2 * kA2 - kA3 * kA3) / (2 * kA2 * kA3);
      if (std::abs(c3) > 1) continue;
      for (double q3 : {std::acos(c3), -std::acos(c3)}) {
        const double alpha = std::atan2(x, z) - std::atan2(kA3 * std::sin(q3), kA2 + kA3 * std::cos(q3));
        Vec6 q;
        q << q1, alpha - M_PI / 2, q3, theta - M_PI - (alpha - M_PI / 2) - q3, q5, q6;
        out.push_back(q.unaryExpr([](double v) { return wrapPi(v); }));
      }
    }
  }
  return out;
}

bool Arm::onBranch(const Vec6 &q) {
  return q[1] > -3.10 && q[1] < 0.0 && q[2] > 0.10 && q[2] < 3.0 && q[3] > -4.2 && q[3] < 0.9 && q[4] > -2.9 &&
         q[4] < -0.25 && std::abs(q[0]) < 4.5 && std::abs(q[5]) < 4.5;
}

bool Arm::ikNear(const Pose &target, const Vec6 &near, Vec6 &q) const {
  double best = 1e9;
  for (Vec6 s : ik(target)) {
    for (int i = 0; i < 6; ++i) s[i] = near[i] + wrapPi(s[i] - near[i]);
    if (!onBranch(s)) continue;
    const double d = (s - near).cwiseAbs().maxCoeff();
    if (d < best) { best = d; q = s; }
  }
  return best < 1e8;
}
}  // namespace four_arm_sorting
