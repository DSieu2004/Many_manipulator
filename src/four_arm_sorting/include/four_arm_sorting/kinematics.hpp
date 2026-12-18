#pragma once
#include "four_arm_sorting/types.hpp"

namespace four_arm_sorting {
// UR10e with a fixed tool (Robotiq 2F-85). Link frames follow the MJCF body frames.
// TCP frame: z = approach direction, y = finger opening direction.
class Arm {
 public:
  Arm() = default;
  Arm(const V3 &base, double mount_yaw) : base_{rotZ(mount_yaw + M_PI), base} {}

  using Frames = std::array<Pose, 6>;
  Frames links(const Vec6 &q) const;
  Pose tcp(const Frames &f) const { return f[5] * tool(); }
  Pose tcp(const Vec6 &q) const { return tcp(links(q)); }
  // World axis of joint i for the given link frames.
  static V3 axis(const Frames &f, int i) { return f[i].R.col(i == 0 || i == 4 ? 2 : 1); }
  // 6x6 geometric Jacobian (linear, angular) of a point rigidly attached to the last link.
  Mat6 jacobian(const Frames &f, const V3 &point) const;

  // All closed-form solutions (up to 8), angles in (-pi, pi].
  std::vector<Vec6> ik(const Pose &target) const;
  // Solution on the elbow-up / wrist-down working branch, 2*pi-unwrapped next to `near`.
  bool ikNear(const Pose &target, const Vec6 &near, Vec6 &q) const;
  // True when q lies on the working branch inside the planning window.
  static bool onBranch(const Vec6 &q);

  const Pose &base() const { return base_; }
  static Pose tool();
  static constexpr double kToolLength = 0.2558;

 private:
  Pose base_;
};
}  // namespace four_arm_sorting
