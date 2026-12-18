#pragma once
#include <array>

#include "four_arm_sorting/kinematics.hpp"

namespace four_arm_sorting {
struct Capsule { V3 a, b; double r; };
struct Box { V3 lo, hi; };  // axis aligned in the world

double distance(const Capsule &a, const Capsule &b);
double distance(const Capsule &a, const Box &b);

// Capsule cover of one arm, its gripper and (optionally) the held item.
constexpr int kBodyCapsules = 14;   // 0-8 arm links, 9-13 tool
struct ArmShape {
  std::array<Capsule, kBodyCapsules> c;
  V3 center; double radius;          // bounding sphere, broad phase
};
ArmShape armShape(const Arm &arm, const Vec6 &q);

double distance(const ArmShape &a, const ArmShape &b, double cutoff);   // returns >= cutoff early when far
double selfDistance(const ArmShape &s);
// Distance to static boxes; links fixed next to the pedestal are skipped.
double distance(const ArmShape &s, const std::vector<Box> &world, int first = 2, int last = kBodyCapsules);
}  // namespace four_arm_sorting
