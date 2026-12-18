#pragma once
#include "four_arm_sorting/types.hpp"

namespace four_arm_sorting {
// Joint trajectory as time-stamped states joined by quintic Hermite segments (C2).
// Outside its range it holds the end states at rest.
class Trajectory {
 public:
  void add(double t, const State &s);                    // strictly increasing times
  void append(const Trajectory &o);                      // o starts where this one ends
  State sample(double t) const;
  // Same motion restricted to [from, to]; a quintic cut at an inner point is the same quintic.
  Trajectory cut(double from, double to) const;
  double begin() const { return t_.front(); }
  double end() const { return t_.back(); }
  bool empty() const { return t_.empty(); }
  const State &back() const { return s_.back(); }
  const std::vector<double> &times() const { return t_; }
  const std::vector<State> &states() const { return s_; }

 private:
  std::vector<double> t_;
  std::vector<State> s_;
};

State quintic(const State &a, const State &b, double T, double t);
// Largest |v|/limit and sqrt(|a|/limit) over the quintic; <= 1 means feasible.
double limitRatio(const State &a, const State &b, double T, const Limits &lim);
// Shortest feasible duration (searched upwards in 4 % steps from `min`); negative if above `max`.
double minDuration(const State &a, const State &b, const Limits &lim, double min = 0.2, double max = 8);
// Quintic with a smooth detour: q(t) += bump * 64 u^3 (1-u)^3, which vanishes to second order at
// both ends. Returns false when it breaks the limits.
bool flight(const State &a, const State &b, double t0, double T, const Vec6 &bump, const Limits &lim, Trajectory &out);
}  // namespace four_arm_sorting
