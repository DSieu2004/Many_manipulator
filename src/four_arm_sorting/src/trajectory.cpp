#include "four_arm_sorting/trajectory.hpp"

#include <algorithm>
#include <stdexcept>

namespace four_arm_sorting {
void Trajectory::add(double t, const State &s) {
  if (!t_.empty() && t <= t_.back() + 1e-9) throw std::invalid_argument("trajectory times must increase");
  t_.push_back(t);
  s_.push_back(s);
}

void Trajectory::append(const Trajectory &o) {
  for (size_t i = 0; i < o.t_.size(); ++i)
    if (t_.empty() || o.t_[i] > t_.back() + 1e-7) add(o.t_[i], o.s_[i]);
}

State quintic(const State &a, const State &b, double T, double t) {
  const double u = t / T;
  const Vec6 c1 = T * a.v, c2 = 0.5 * T * T * a.a;
  const Vec6 D = b.q - a.q - c1 - c2, V = T * b.v - c1 - 2 * c2, A = T * T * b.a - 2 * c2;
  const Vec6 c3 = 10 * D - 4 * V + 0.5 * A, c4 = -15 * D + 7 * V - A, c5 = 6 * D - 3 * V + 0.5 * A;
  State s;
  s.q = a.q + u * (c1 + u * (c2 + u * (c3 + u * (c4 + u * c5))));
  s.v = (c1 + u * (2 * c2 + u * (3 * c3 + u * (4 * c4 + u * 5 * c5)))) / T;
  s.a = (2 * c2 + u * (6 * c3 + u * (12 * c4 + u * 20 * c5))) / (T * T);
  return s;
}

State Trajectory::sample(double t) const {
  if (t_.empty()) throw std::runtime_error("empty trajectory");
  if (t <= t_.front()) return t < t_.front() - 1e-9 ? State{s_.front().q, Vec6::Zero(), Vec6::Zero()} : s_.front();
  if (t >= t_.back()) return t > t_.back() + 1e-9 ? State{s_.back().q, Vec6::Zero(), Vec6::Zero()} : s_.back();
  const size_t i = std::upper_bound(t_.begin(), t_.end(), t) - t_.begin() - 1;
  return quintic(s_[i], s_[i + 1], t_[i + 1] - t_[i], t - t_[i]);
}

Trajectory Trajectory::cut(double from, double to) const {
  Trajectory out;
  out.add(from, sample(from));
  for (size_t i = 0; i < t_.size(); ++i)
    if (t_[i] > from + 1e-6 && t_[i] < to - 1e-6) out.add(t_[i], s_[i]);
  if (to > from + 1e-6) out.add(to, sample(to));
  return out;
}

double limitRatio(const State &a, const State &b, double T, const Limits &lim) {
  double r = 0;
  for (int k = 0; k <= 24; ++k) {
    const State s = quintic(a, b, T, T * k / 24);
    r = std::max({r, s.v.cwiseAbs().cwiseQuotient(lim.v).maxCoeff(), std::sqrt(s.a.cwiseAbs().cwiseQuotient(lim.a).maxCoeff())});
  }
  return r;
}

double minDuration(const State &a, const State &b, const Limits &lim, double min, double max) {
  const double bound = (b.q - a.q).cwiseAbs().cwiseQuotient(lim.v).maxCoeff();
  for (double T = std::max(min, bound); T <= max; T *= 1.04)
    if (limitRatio(a, b, T, lim) <= 1) return T;
  return -1;
}

bool flight(const State &a, const State &b, double t0, double T, const Vec6 &bump, const Limits &lim, Trajectory &out) {
  out = Trajectory();
  if (bump.isZero()) {
    if (limitRatio(a, b, T, lim) > 1.0001) return false;
    out.add(t0, a);
    out.add(t0 + T, b);
    return true;
  }
  const int n = std::max(8, static_cast<int>(std::ceil(T / 0.05)));
  for (int k = 0; k <= n; ++k) {
    const double u = static_cast<double>(k) / n, w = 1 - u;
    State s = quintic(a, b, T, T * u);
    s.q += bump * (64 * u * u * u * w * w * w);
    s.v += bump * (192 * u * u * w * w * (w - u) / T);
    s.a += bump * (384 * u * w * (w * w - 3 * u * w + u * u) / (T * T));
    if (k && k < n && (s.v.cwiseAbs().cwiseQuotient(lim.v).maxCoeff() > 1 || s.a.cwiseAbs().cwiseQuotient(lim.a).maxCoeff() > 1)) return false;
    out.add(t0 + T * u, s);
  }
  return true;
}
}  // namespace four_arm_sorting
