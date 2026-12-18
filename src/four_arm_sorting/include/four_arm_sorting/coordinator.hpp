#pragma once
#include <functional>
#include <map>
#include <set>

#include "four_arm_sorting/planner.hpp"

namespace four_arm_sorting {
// Decides which arm takes which item and keeps all arms supplied with work.
// Rolling assignment: whenever an arm is about to become free, all four arms (at the time and
// place they become free) are matched with the items on the belt; only arms that need a
// decision now get a plan, the others' matches just keep items from being taken by a worse arm.
class Coordinator {
 public:
  enum class Event { Picked, Missed, Released, Aborted, Stopped, Recovered };
  struct Options {
    double lookahead = 0.6;      // plan this long before an arm becomes free
    double latency = 0.12;       // a new motion never starts sooner than this after the decision
    double stage_rate = 0.30;    // items/s one pair of facing arms can be trusted to clear
    double fairness = 0.8;       // seconds of cycle time worth one job of imbalance between facing arms
    double period = 0.05;
    double stop_s = 0.30;        // protective stop: braking time along the path
    double hold_s = 1.0;         // standstill before an arm goes back to work
    double cascade = 0.04;       // arms whose reserved motion comes this close to a stopped arm stop too
    double deviation = 0.012;    // abort when the item is this far from its predicted place
    double urgency = 4, urgency_s = 6;   // extra value of an item about to leave the last arm's reach
    double settled = 0.01;       // items moving sideways faster than this are left to settle
  };
  Coordinator(Planner &planner, Options options) : planner_(planner), opt_(options) {}

  // items: everything on the belt. holding[k]: gripper k reports an object between its fingers.
  void update(double now, double belt_speed, const std::vector<Item> &items, const std::array<bool, kArms> &holding);

  State reference(int arm, double t) const { return planner_.committed(arm).sample(t); }
  bool gripperClosed(int arm, double t) const;
  bool carrying(int arm, double t) const;
  const PickPlan *plan(int arm) const { return active_[arm] ? &plans_[arm] : nullptr; }
  // Protective stop, e.g. after an unexpected contact. Arms whose reserved motion would come too
  // close to the stopped one are stopped as well; all of them resume on their own after hold_s.
  void stop(int arm, double now);
  // Takes an arm out of service where it stands; the others take over its items.
  void enable(int arm, bool on, double now);
  bool stopped(int arm) const { return stopped_[arm]; }
  // The fingers are closing on, or letting go of, an item: contact forces are normal.
  bool contactExpected(int arm, double t) const;
  std::function<void(Event, const PickPlan &, double)> on_event;
  bool accept_new = true;
  std::set<std::pair<int, int>> closed;   // (arm, category) whose bin takes no new picks
  // True while the arm still has an item of this category on its way to the bin.
  bool delivering(int arm, int category) const;

  // Wall-clock planning effort, and how often no collision-free plan was found.
  double max_plan_ms = 0, total_plan_ms = 0, max_cycle_ms = 0;
  long plans = 0, rejected = 0;

 private:
  void abandon(int arm, double now, Event e);
  void recover(int arm, double now);
  double freeAt(int arm) const { return queued_[arm] ? queue_[arm].free : active_[arm] ? plans_[arm].free : 0; }

  Planner &planner_;
  Options opt_;
  std::array<PickPlan, kArms> plans_, queue_;   // current job, and the one that follows it
  std::array<bool, kArms> active_{}, queued_{}, checked_{}, released_{}, open_{};
  std::array<bool, kArms> stopped_{}, held_{}, disabled_{};
  std::array<double, kArms> retry_{}, grip_change_{};
  std::map<std::pair<int, int>, double> blocked_;   // (arm, item) -> retry time
  // Arms facing each other form a stage; items are shared out between the upstream (0) and the
  // downstream (1) stage when they first appear, so all four arms get work at any feed rate.
  int stage(int arm) const;
  int serving(int stage) const;
  void share(double belt_speed, const std::vector<Item> &free);
  std::array<int, kArms> jobs_{};
  std::map<int, int> share_;           // waiting item -> stage
  bool overflow_ = false;              // the downstream stage has more than it can clear
  double next_ = 0;
};
}  // namespace four_arm_sorting
