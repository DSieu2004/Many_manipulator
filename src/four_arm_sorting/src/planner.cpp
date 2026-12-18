#include "four_arm_sorting/planner.hpp"

#include <algorithm>

namespace four_arm_sorting {
namespace {
// Gripper pointing down with the fingers opening along the horizontal angle psi.
M3 down(double psi) {
  M3 R;
  const V3 y(std::cos(psi), std::sin(psi), 0), z(0, 0, -1);
  R.col(0) = y.cross(z); R.col(1) = y; R.col(2) = z;
  return R;
}
}  // namespace

Planner::Planner(CellModel cell, PlannerOptions options) : cell_(std::move(cell)), opt_(options) {
  for (int k = 0; k < kArms; ++k) {
    Trajectory t;
    State s;
    s.q = cell_.ready[k];
    t.add(0, s);
    commit(k, 0, t);
  }
}

void Planner::commit(int arm, double at, const Trajectory &motion) {
  Trajectory t;
  if (!plans_[arm].empty() && at > plans_[arm].begin() + 1e-6) {
    // Keep only the recent past of the old motion, then the new one.
    t = plans_[arm].cut(std::max(plans_[arm].begin(), at - 2.0), at);
    t.append(motion);
  } else {
    t = motion;
  }
  plans_[arm] = std::move(t);
  Cache &c = cache_[arm];
  c.first = static_cast<long>(std::floor(plans_[arm].begin() / opt_.check_dt));
  c.last = static_cast<long>(std::ceil(plans_[arm].end() / opt_.check_dt));
  c.shape.assign(c.last - c.first + 1, {});
  c.known.assign(c.last - c.first + 1, 0);
  c.rest = armShape(cell_.arms[arm], plans_[arm].back().q);
}

const ArmShape &Planner::reserved(int arm, long k) {
  Cache &c = cache_[arm];
  if (k >= c.last) return c.rest;
  const long i = std::max(0L, k - c.first);
  if (!c.known[i]) {
    c.shape[i] = armShape(cell_.arms[arm], plans_[arm].sample((c.first + i) * opt_.check_dt).q);
    c.known[i] = 1;
  }
  return c.shape[i];
}

bool Planner::collisionFree(int arm, const Trajectory &t, double world_margin, bool to_rest,
                            const std::vector<Item> *items, int target_item) {
  const long a = static_cast<long>(std::floor(t.begin() / opt_.check_dt)), b = static_cast<long>(std::ceil(t.end() / opt_.check_dt));
  auto free = [&](long k, const ArmShape &s) {
    for (int o = 0; o < kArms; ++o) {
      if (o == arm) continue;
      if (distance(s, reserved(o, k), opt_.arm_margin) < opt_.arm_margin) return false;
      if (opt_.swept_reservation)
        for (long j = a; j <= cache_[o].last + 3; j += 4)
          if (distance(s, reserved(o, j), opt_.arm_margin) < opt_.arm_margin) return false;
    }
    return true;
  };
  ++checks;
  // Coarse-to-fine order finds most collisions after a few samples.
  for (long stride : {8L, 1L})
    for (long k = a; k <= b; k += stride) {
      if (stride == 1 && (k - a) % 8 == 0) continue;
      const ArmShape s = armShape(cell_.arms[arm], t.sample(std::clamp(k * opt_.check_dt, t.begin(), t.end())).q);
      if (!free(k, s) || distance(s, cell_.world) < world_margin || selfDistance(s) < opt_.self_margin) return false;
      if (items) {
        const double time = std::clamp(k * opt_.check_dt, t.begin(), t.end());
        for (const Item &item : *items) {
          if (item.id == target_item) continue;  // planned contact with the selected item is intentional
          const double dt = time - item.t;
          const V3 center = item.p + V3(item.vx * dt, item.vy * dt, 0);
          const Capsule obstacle{center, center, item.square ? 0.049 : 0.042};
          for (int i = 2; i < kBodyCapsules; ++i)
            if (distance(s.c[i], obstacle) < std::max(0.005, world_margin)) return false;
        }
      }
    }
  if (to_rest) {
    // The arm stays at the end posture: check it against everything still reserved later.
    long last = b;
    for (int o = 0; o < kArms; ++o) if (o != arm) last = std::max(last, cache_[o].last);
    const ArmShape s = armShape(cell_.arms[arm], t.back().q);
    for (long k = b; k <= last; ++k) if (!free(k, s)) return false;
  }
  return true;
}

double Planner::clearance(double from, double to) {
  double best = 1e9;
  for (long k = std::lround(from / opt_.check_dt); k <= std::lround(to / opt_.check_dt); ++k)
    for (int a = 0; a < kArms; ++a)
      for (int b = a + 1; b < kArms; ++b) best = std::min(best, distance(reserved(a, k), reserved(b, k), best));
  return best;
}

bool Planner::cartesianState(int arm, const Pose &pose, const V3 &vel, const V3 &acc, const Vec6 &near, State &s) const {
  const Arm &A = cell_.arms[arm];
  if (!A.ikNear(pose, near, s.q)) return false;
  auto f = A.links(s.q);
  const Mat6 J = A.jacobian(f, pose.p);
  const Eigen::PartialPivLU<Mat6> lu(J);
  if (std::abs(lu.determinant()) < 2e-3) return false;   // near a singular posture
  Vec6 twist;
  twist << vel, V3::Zero();
  s.v = lu.solve(twist);
  const double eps = 1e-5;
  const auto g = A.links(s.q + eps * s.v);
  twist << acc, V3::Zero();
  s.a = lu.solve(twist - (A.jacobian(g, A.tcp(g).p) - J) * s.v / eps);
  return true;
}

std::vector<double> Planner::fingerAngles(const Item &item) const {
  std::vector<double> out;
  if (item.square) for (int k = 0; k < 4; ++k) out.push_back(item.yaw + k * M_PI / 2);
  else for (int k = 0; k < 12; ++k) out.push_back(k * M_PI / 6);
  return out;
}

bool Planner::hoverState(int arm, const V3 &p, double speed, double psi, const Vec6 &near, State &s) const {
  // Already sinking slowly when the descent starts, so the arm does not stop above the item.
  return cartesianState(arm, {down(psi), p + V3(0, 0, opt_.hover)}, V3(speed, 0, -0.10), V3::Zero(), near, s);
}

V3 Planner::dropPoint(int arm, int category) const {
  const auto it = drops_.find({cell_.drop[arm][category].y() > 0, category});
  const int n = it == drops_.end() ? 0 : it->second;
  const V3 &d = cell_.drop_offset;
  return cell_.drop[arm][category] + V3((n / 2) % 2 ? -d.x() : d.x(), n % 2 ? -d.y() : d.y(), d.z());
}

bool Planner::dropState(int arm, const V3 &point, const Vec6 &from, State &s) const {
  double best = 1e9;
  for (int k = 0; k < 12; ++k) {
    State c;
    if (!cartesianState(arm, {down(k * M_PI / 6), point}, V3::Zero(), V3::Zero(), from, c)) continue;
    const double d = (c.q - from).cwiseAbs().cwiseQuotient(opt_.limits.v).maxCoeff();
    if (d < best) { best = d; s = c; }
  }
  return best < 1e8;
}

bool Planner::estimate(int arm, const Item &item, double ts, const State &start, Estimate &e) const {
  const double speed = item.vx;
  const auto &w = cell_.window[arm];
  const double grasp = opt_.descend_s + opt_.close_s + opt_.lift_s;
  const double x0 = item.p.x() + speed * (ts - item.t);
  const double step = 0.06;
  double T = 0.3;
  if (speed > 1e-6) T = std::max(T, (w[0] - x0) / speed);
  const auto angles = fingerAngles(item);
  for (; T <= opt_.max_approach_s; T += step) {
    const V3 p(x0 + speed * T, item.p.y(), item.p.z() + opt_.grasp_dz);
    if (p.x() + speed * grasp > w[1]) return false;
    if (p.x() < w[0] - 1e-6) return false;
    double best = 1e9;
    for (double psi : angles) {
      State h;
      if (!hoverState(arm, p, speed, psi, start.q, h)) continue;
      if ((h.q - start.q).cwiseAbs().cwiseQuotient(opt_.limits.v).maxCoeff() > T) continue;
      const double r = limitRatio(start, h, T, opt_.limits);
      if (r < best) { best = r; e.psi = psi; }
      if (best < 0.8) break;
    }
    if (best <= 1) {
      e.hover = ts + T;
      State h, d;
      hoverState(arm, p, speed, e.psi, start.q, h);
      if (!dropState(arm, dropPoint(arm, item.category), h.q, d)) return false;
      // Carry time from the joint distance; the factor is the quintic peak/mean speed ratio.
      e.done = e.hover + grasp + std::max(0.5, 1.9 * (d.q - h.q).cwiseAbs().cwiseQuotient(opt_.limits.v).maxCoeff()) + opt_.release_s;
      return true;
    }
  }
  return false;
}

bool Planner::graspMotion(int arm, const Item &, double speed, double psi, double t0, const State &hover, Trajectory &out) const {
  const Pose top = cell_.arms[arm].tcp(hover.q);
  const double dt = 0.05, total = opt_.descend_s + opt_.close_s + opt_.lift_s;
  // Vertical profile: quintic down, hold, quintic up leaving with upward speed.
  auto vertical = [&](double t, double &z, double &v, double &a) {
    auto q1 = [](double z0, double v0, double z1, double v1, double T, double t, double &z, double &v, double &a) {
      State s, e;
      s.q[0] = z0; s.v[0] = v0; e.q[0] = z1; e.v[0] = v1;
      const State r = quintic(s, e, T, t);
      z = r.q[0]; v = r.v[0]; a = r.a[0];
    };
    if (t <= opt_.descend_s) q1(0, -0.10, -opt_.hover, 0, opt_.descend_s, t, z, v, a);
    else if (t <= opt_.descend_s + opt_.close_s) { z = -opt_.hover; v = a = 0; }
    else q1(-opt_.hover, 0, -opt_.hover + opt_.lift, 0.25, opt_.lift_s, t - opt_.descend_s - opt_.close_s, z, v, a);
  };
  out = Trajectory();
  out.add(t0, hover);
  Vec6 near = hover.q;
  const int n = static_cast<int>(std::lround(total / dt));
  for (int i = 1; i <= n; ++i) {
    const double t = total * i / n;
    double z, v, a;
    vertical(t, z, v, a);
    State s;
    if (!cartesianState(arm, {down(psi), top.p + V3(speed * t, 0, z)}, V3(speed, 0, v), V3(0, 0, a), near, s)) return false;
    if (s.v.cwiseAbs().cwiseQuotient(opt_.limits.v).maxCoeff() > 1 || (s.q - near).cwiseAbs().maxCoeff() > 0.3) return false;
    out.add(t0 + t, s);
    near = s.q;
  }
  return true;
}

Vec6 Planner::liftBump(int arm, const Vec6 &a, const Vec6 &b, double height) const {
  if (height == 0) return Vec6::Zero();
  const Vec6 mid = 0.5 * (a + b);
  Pose p = cell_.arms[arm].tcp(mid);
  p.p.z() += height;
  Vec6 q;
  return cell_.arms[arm].ikNear(p, mid, q) && (q - mid).cwiseAbs().maxCoeff() < 1.2 ? Vec6(q - mid) : Vec6(Vec6::Zero());
}

bool Planner::planReturn(int arm, double ts, const State &start, Trajectory &out) {
  State goal;
  goal.q = cell_.ready[arm];
  const double T0 = minDuration(start, goal, opt_.limits, 0.4);
  if (T0 < 0) return false;
  for (double stretch : {1.15, 1.6, 2.4, 3.5})
    for (double h : {0.0, 0.12, 0.25}) {
      Trajectory t;
      if (flight(start, goal, ts, T0 * stretch, liftBump(arm, start.q, goal.q, h), opt_.limits, t) &&
          collisionFree(arm, t, opt_.world_margin, true)) { out = t; return true; }
    }
  return false;
}

bool Planner::carry(int arm, const State &from, double t0, int category, long stop,
                    const std::vector<Item> &items, int target_item,
                    Trajectory &out, double &release, double &free) {
  State drop;
  if (!dropState(arm, dropPoint(arm, category), from.q, drop)) return false;
  const double T0 = minDuration(from, drop, opt_.limits, 0.4);
  if (T0 < 0) return false;
  for (double extra : {0.0, 0.25, 0.6, 1.1, 1.8})
    for (double h : {0.0, 0.10, 0.22}) {
      if (checks > stop) return false;
      Trajectory c;
      if (!flight(from, drop, t0, T0 + extra, liftBump(arm, from.q, drop.q, h), opt_.limits, c)) continue;
      const double arrive = c.end();
      c.add(arrive + opt_.release_s, drop);
      if (!collisionFree(arm, c, opt_.world_margin, false, &items, target_item)) continue;
      Trajectory back;
      if (!planReturn(arm, c.end(), drop, back)) continue;
      release = arrive; free = c.end();
      out = c;
      out.append(back);
      ++drops_[{cell_.drop[arm][category].y() > 0, category}];
      return true;
    }
  return false;
}

void Planner::brake(int arm, double now, double T) {
  // Path time sigma runs at rate r(u) = 1 - smoothstep(u), so the arm never leaves its path.
  const Trajectory path = plans_[arm];
  Trajectory t;
  const int n = 12;
  for (int i = 0; i <= n; ++i) {
    const double u = double(i) / n, u2 = u * u, u3 = u2 * u;
    const double sigma = now + T * (u - (2.5 * u2 * u2 - 3 * u2 * u3 + u3 * u3));
    const double r = 1 - (10 * u3 - 15 * u2 * u2 + 6 * u2 * u3), dr = -(30 * u2 - 60 * u3 + 30 * u2 * u2) / T;
    const State p = path.sample(sigma);
    State s;
    s.q = p.q; s.v = r * p.v; s.a = r * r * p.a + dr * p.v;
    if (i == n) { s.v.setZero(); s.a.setZero(); }
    t.add(now + u * T, s);
  }
  commit(arm, now, t);
}

bool Planner::apart(int a, int b, double from, double limit) {
  const long last = std::max(cache_[a].last, cache_[b].last);
  for (long k = static_cast<long>(std::floor(from / opt_.check_dt)); k <= last; ++k)
    if (distance(reserved(a, k), reserved(b, k), limit) < limit) return false;
  return true;
}

bool Planner::planRecovery(int arm, double ts, const State &start, int category, Trajectory &out, double &release, double &free) {
  Trajectory up;
  up.add(ts, start);
  const Pose at = cell_.arms[arm].tcp(start.q);
  const double height = cell_.belt_top + 0.18 - at.p.z();
  if (height > 0.02) {
    const int n = 20;
    const double T = std::max(0.6, 5 * height);
    State a, b;
    b.q[0] = height;
    Vec6 near = start.q;
    for (int i = 1; i <= n; ++i) {
      const State z = quintic(a, b, T, T * i / n);
      State s;
      if (!cartesianState(arm, {at.R, at.p + V3(0, 0, z.q[0])}, V3(0, 0, z.v[0]), V3(0, 0, z.a[0]), near, s) ||
          (s.q - near).cwiseAbs().maxCoeff() > 0.3) return false;
      up.add(ts + T * i / n, s);
      near = s.q;
    }
    if (!collisionFree(arm, up, -0.02)) return false;
  }
  Trajectory rest;
  if (category >= 0) {
    if (!carry(arm, up.back(), up.end(), category, checks + opt_.max_checks,
               {}, -1, rest, release, free)) return false;
  } else {
    if (!planReturn(arm, up.end(), up.back(), rest)) return false;
    release = free = up.end();
  }
  if (up.times().size() > 1) { up.append(rest); out = up; } else out = rest;
  return true;
}

bool Planner::plan(int arm, const Item &item, const std::vector<Item> &others, double ts, const State &start, PickPlan &out) {
  const double speed = item.vx;
  Estimate e;
  if (!estimate(arm, item, ts, start, e)) return false;
  const auto &w = cell_.window[arm];
  const double grasp = opt_.descend_s + opt_.close_s + opt_.lift_s;
  const long stop = checks + opt_.max_checks;
  for (double wait : {0.0, 0.15, 0.35, 0.6, 1.0, 1.5}) {
    const double T = e.hover - ts + wait;
    const double x = item.p.x() + speed * (ts + T - item.t);
    if (x + speed * grasp > w[1]) return false;
    const V3 p(x, item.p.y(), item.p.z() + opt_.grasp_dz);
    // Finger angles ordered by how easily the arm reaches them.
    std::vector<std::pair<double, std::pair<double, State>>> options;
    for (double psi : fingerAngles(item)) {
      State h;
      if (!hoverState(arm, p, speed, psi, start.q, h)) continue;
      const double r = limitRatio(start, h, T, opt_.limits);
      if (r <= 1) options.push_back({r, {psi, h}});
    }
    std::sort(options.begin(), options.end(), [](const auto &a, const auto &b) { return a.first < b.first; });
    int tried = 0;
    for (const auto &[r, o] : options) {
      (void)r;
      if (checks > stop) return false;
      if (tried >= 3) break;
      const auto &[psi, hover] = o;
      Trajectory g;
      if (!graspMotion(arm, item, speed, psi, ts + T, hover, g)) continue;
      // Open fingers must not touch the neighbours, which travel along with the item.
      const ArmShape at = armShape(cell_.arms[arm], g.sample(ts + T + opt_.descend_s).q);
      bool clear = true;
      for (const Item &n : others) {
        if (n.id == item.id) continue;
        const V3 c(n.p.x() + n.vx * (ts + T + opt_.descend_s - n.t), n.p.y(), n.p.z());
        for (int i = 9; i < 13; ++i) clear &= distance(at.c[i], Capsule{c, c, 0.042}) > 0.003;
      }
      if (!clear) continue;
      ++tried;
      if (!collisionFree(arm, g, -0.015, false, &others, item.id)) continue;
      Trajectory a;
      bool ok = false;
      for (double h : {0.0, 0.10, 0.22})
        if ((ok = flight(start, hover, ts, T, liftBump(arm, start.q, hover.q, h), opt_.limits, a) &&
                  collisionFree(arm, a, opt_.world_margin, false, &others, item.id))) break;
      if (!ok) continue;
      Trajectory c;
      PickPlan r2;
      if (!carry(arm, g.back(), g.end(), item.category, stop, others, item.id, c, r2.release, r2.free)) continue;
      out = r2;
      out.arm = arm; out.category = item.category; out.item = item; out.speed = speed;
      out.start = ts; out.hover = ts + T; out.close = out.hover + opt_.descend_s; out.lifted = g.end();
      out.motion = a;
      out.motion.append(g); out.motion.append(c);
      return true;
    }
  }
  return false;
}
}  // namespace four_arm_sorting
