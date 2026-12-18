#include "four_arm_sorting/coordinator.hpp"

#include <algorithm>
#include <chrono>

namespace four_arm_sorting {
bool Coordinator::gripperClosed(int arm, double t) const {
  if (stopped_[arm]) return held_[arm];
  return active_[arm] && !open_[arm] && t >= plans_[arm].close && t < plans_[arm].release;
}

bool Coordinator::carrying(int arm, double t) const {
  if (stopped_[arm]) return held_[arm];
  return active_[arm] && !open_[arm] && t >= plans_[arm].close + planner_.options().close_s && t < plans_[arm].release;
}

void Coordinator::abandon(int arm, double now, Event e) {
  PickPlan &p = plans_[arm];
  open_[arm] = true;
  if (on_event) on_event(e, p, now);
  blocked_[{arm, p.item.id}] = now + 1.0;
  // The committed motion is collision free as it is, so keep it if no shortcut home exists yet.
  const double ts = now + opt_.latency;
  Trajectory back;
  if (planner_.planReturn(arm, ts, reference(arm, ts), back)) {
    planner_.commit(arm, ts, back);
    p.free = ts;
    queued_[arm] = false;   // its motion was the tail that has just been replaced
  }
  p.item.id = -1;
  grip_change_[arm] = now;
}

bool Coordinator::delivering(int k, int category) const {
  if (queued_[k] && queue_[k].category == category) return true;
  const PickPlan &p = plans_[k];
  const bool job = (active_[k] && !released_[k] && !open_[k]) || (stopped_[k] && held_[k]);
  return job && p.item.id >= 0 && p.category == category;
}

bool Coordinator::contactExpected(int arm, double t) const {
  if (t < grip_change_[arm] + 0.5) return true;
  if (!active_[arm]) return false;
  const PickPlan &p = plans_[arm];
  return (t > p.close - 0.1 && t < p.lifted) || t > p.release - 0.02;
}

void Coordinator::stop(int arm, double now) {
  std::vector<int> todo{arm};
  while (!todo.empty()) {
    const int k = todo.back();
    todo.pop_back();
    if (stopped_[k]) continue;
    const bool held = active_[k] && checked_[k] && !released_[k] && !open_[k];
    if (on_event) {
      PickPlan p = active_[k] ? plans_[k] : PickPlan();
      p.arm = k;
      on_event(Event::Stopped, p, now);
    }
    if (active_[k] && !held && plans_[k].item.id >= 0) blocked_[{k, plans_[k].item.id}] = now + 2.0;
    stopped_[k] = true; held_[k] = held;
    active_[k] = active_[k] && held; queued_[k] = false;
    retry_[k] = now + opt_.stop_s + opt_.hold_s;
    grip_change_[k] = now;
    planner_.brake(k, now, opt_.stop_s);
    for (int o = 0; o < kArms; ++o)
      if (o != k && !stopped_[o] && !planner_.apart(k, o, now, opt_.cascade)) todo.push_back(o);
  }
}

void Coordinator::enable(int arm, bool on, double now) {
  if (!on) stop(arm, now);
  disabled_[arm] = !on;
}

void Coordinator::recover(int arm, double now) {
  if (disabled_[arm] || now < retry_[arm]) return;
  const double ts = now + opt_.latency;
  Trajectory t;
  PickPlan &p = plans_[arm];
  double release, free;
  if (!planner_.planRecovery(arm, ts, reference(arm, ts), held_[arm] ? p.category : -1, t, release, free)) { retry_[arm] = now + 0.15; return; }
  planner_.commit(arm, ts, t);
  stopped_[arm] = false;
  grip_change_[arm] = now;
  if (held_[arm]) { p.release = release; p.free = free; }
  else {
    // A free-standing job without an item covers the way up; after it the arm takes new work.
    p = PickPlan();
    p.arm = arm; p.start = now; p.close = p.lifted = p.release = p.free = free;
    active_[arm] = true; checked_[arm] = released_[arm] = open_[arm] = true;
  }
  held_[arm] = false;
  if (on_event) on_event(Event::Recovered, p, now);
}

int Coordinator::serving(int g) const {
  int n = 0;
  for (int k = 0; k < kArms; ++k) n += stage(k) == g && !disabled_[k];
  return n;
}

int Coordinator::stage(int arm) const {
  double first = 1e9;
  for (const auto &w : planner_.cell().window) first = std::min(first, w[1]);
  return planner_.cell().window[arm][1] > first + 0.1;
}

void Coordinator::share(double speed, const std::vector<Item> &free) {
  std::array<int, 2> load{};
  for (int k = 0; k < kArms; ++k) load[stage(k)] += jobs_[k];
  const std::array<int, 2> crew{serving(0), serving(1)};
  std::map<int, int> kept;
  for (const Item &i : free) {
    const auto it = share_.find(i.id);
    if (it != share_.end()) { kept[i.id] = it->second; ++load[it->second]; }
  }
  int waiting = 0;
  double reach = 1e9;
  for (int k = 0; k < kArms; ++k) if (stage(k) == 1) reach = std::min(reach, planner_.cell().window[k][0]);
  double room = 1e9;
  for (const Item &i : free) {
    if (!kept.count(i.id)) { const int g = crew[1] && (!crew[0] || load[1] * crew[0] < load[0] * crew[1]); kept[i.id] = g; ++load[g]; }
    if (kept[i.id] == 1) { ++waiting; room = std::min(room, i.p.x()); }
  }
  // Items still upstream give the second stage time to clear its queue before they arrive.
  const double travel = speed > 1e-6 && waiting ? std::max(0.0, (reach - room) / speed) : 0;
  overflow_ = waiting > crew[1] + opt_.stage_rate * crew[1] / 2 * travel;
  share_ = std::move(kept);
}

void Coordinator::update(double now, double speed, const std::vector<Item> &items, const std::array<bool, kArms> &holding) {
  for (int k = 0; k < kArms; ++k) {
    if (stopped_[k]) { recover(k, now); continue; }
    if (!active_[k]) continue;
    PickPlan &p = plans_[k];
    if (p.item.id >= 0 && !open_[k] && now < p.close) {
      // The plan relies on the predicted motion of the item: verify it until the fingers close.
      const auto it = std::find_if(items.begin(), items.end(), [&](const Item &i) { return i.id == p.item.id; });
      const V3 expected = p.item.p + V3(p.speed * (now - p.item.t), 0, 0);
      if (it == items.end() || (it->p - expected).norm() > opt_.deviation || std::abs(it->vx - p.speed) > 0.03) { abandon(k, now, Event::Aborted); continue; }
    }
    if (p.item.id >= 0 && !checked_[k] && now >= p.lifted) {
      checked_[k] = true;
      if (holding[k]) { if (on_event) on_event(Event::Picked, p, now); }
      else { abandon(k, now, Event::Missed); continue; }
    }
    if (p.item.id >= 0 && !released_[k] && now >= p.release) {
      released_[k] = true;
      grip_change_[k] = now;
      if (on_event) on_event(Event::Released, p, now);
    }
    if (now >= p.free) {
      active_[k] = queued_[k];
      if (queued_[k]) { plans_[k] = queue_[k]; queued_[k] = false; }
      checked_[k] = released_[k] = open_[k] = false;
    }
  }
  if (now < next_) return;
  if (!accept_new) return;

  std::array<bool, kArms> due{};
  for (int k = 0; k < kArms; ++k) due[k] = !stopped_[k] && !queued_[k] && now >= freeAt(k) - opt_.lookahead;
  if (std::none_of(due.begin(), due.end(), [](bool b) { return b; })) return;

  const auto begin = std::chrono::steady_clock::now();
  std::set<int> claimed;
  for (int k = 0; k < kArms; ++k) {
    if (active_[k] && plans_[k].item.id >= 0) claimed.insert(plans_[k].item.id);
    if (queued_[k]) claimed.insert(queue_[k].item.id);
  }
  std::vector<Item> free;
  for (const Item &i : items) if (!claimed.count(i.id)) free.push_back(i);
  // Items furthest downstream first; more than ten never matter at once.
  std::sort(free.begin(), free.end(), [](const Item &a, const Item &b) { return a.p.x() > b.p.x(); });
  if (free.size() > 10) free.resize(10);
  const int n = static_cast<int>(free.size());

  std::array<double, kArms> ts;
  std::array<State, kArms> from;
  std::vector<std::array<double, kArms>> value(n);
  double last_x = -1e9;
  for (const auto &w : planner_.cell().window) last_x = std::max(last_x, w[1]);
  for (int k = 0; k < kArms; ++k) {
    ts[k] = std::max(now + opt_.latency, freeAt(k));
    from[k] = reference(k, ts[k]);
    for (int i = 0; i < n; ++i) {
      value[i][k] = -1;
      if (stopped_[k] || closed.count({k, free[i].category})) continue;
      const auto b = blocked_.find({k, free[i].id});
      if (b != blocked_.end() && b->second > now) continue;
      Planner::Estimate e;
      if (std::abs(free[i].vy) > opt_.settled || !planner_.estimate(k, free[i], ts[k], from[k], e)) continue;
      // Serve many items, quickly, and first those about to leave the last arm's reach.
      const double slack = speed > 1e-6 ? (last_x - free[i].p.x()) / speed : 1e3;
      value[i][k] = 20 - (e.done - now) + opt_.urgency * std::exp(-slack / opt_.urgency_s);
    }
  }
  share(speed, free);
  for (int k = 0; k < kArms; ++k) {
    int least = jobs_[k];
    for (int o = 0; o < kArms; ++o) if (stage(o) == stage(k)) least = std::min(least, jobs_[o]);
    for (int i = 0; i < n; ++i) {
      if (value[i][k] < 0) continue;
      if (stage(k) == 0 && share_[free[i].id] == 1 && !overflow_) value[i][k] = -1;
      else value[i][k] = std::max(0.1, value[i][k] - opt_.fairness * std::min(6, jobs_[k] - least));
    }
  }
  {
    // Exhaustive matching: at most 11^4 leaves, usually a few dozen. One plan per call keeps the
    // decision time bounded; the next call continues with the remaining arms.
    std::array<int, kArms> pick, best;
    pick.fill(-1); best.fill(-1);
    double top = -1;
    std::vector<char> used(n, 0);
    std::function<void(int, double)> search = [&](int k, double sum) {
      if (k == kArms) { if (sum > top) { top = sum; best = pick; } return; }
      pick[k] = -1;
      search(k + 1, sum);
      for (int i = 0; i < n; ++i)
        if (!used[i] && value[i][k] > 0) { used[i] = 1; pick[k] = i; search(k + 1, sum + value[i][k]); used[i] = 0; pick[k] = -1; }
    };
    search(0, 0);
    int arm = -1;
    for (int k = 0; k < kArms; ++k) if (best[k] >= 0 && due[k] && (arm < 0 || ts[k] < ts[arm])) arm = k;
    if (arm < 0) { next_ = now + opt_.period; return; }
    const int i = best[arm];
    PickPlan p;
    const auto t0 = std::chrono::steady_clock::now();
    const bool ok = planner_.plan(arm, free[i], items, ts[arm], from[arm], p);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    max_plan_ms = std::max(max_plan_ms, ms); total_plan_ms += ms; ++plans;
    if (ok) {
      // An arm planned ahead of its release still has events of the old plan to come.
      if (active_[arm]) { queue_[arm] = p; queued_[arm] = true; }
      else { plans_[arm] = p; active_[arm] = true; checked_[arm] = released_[arm] = open_[arm] = false; }
      planner_.commit(arm, ts[arm], p.motion);
      ++jobs_[arm];
    } else {
      ++rejected;
      blocked_[{arm, free[i].id}] = now + 0.2;
    }
  }
  max_cycle_ms = std::max(max_cycle_ms, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count());
  for (auto it = blocked_.begin(); it != blocked_.end();) it = it->second < now ? blocked_.erase(it) : std::next(it);
}
}  // namespace four_arm_sorting
