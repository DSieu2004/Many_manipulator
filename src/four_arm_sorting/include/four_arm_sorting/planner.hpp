#pragma once
#include <map>
#include <string>
#include <vector>

#include "four_arm_sorting/collision.hpp"
#include "four_arm_sorting/trajectory.hpp"

namespace four_arm_sorting {
constexpr int kArms = 4;

// An item on the belt as observed at time t.
struct Item {
  int id = -1, category = -1;
  V3 p = V3::Zero();
  double vx = 0, vy = 0;   // measured; a ball does not follow a belt that changes speed
  double yaw = 0;
  bool square = false;   // needs the fingers aligned with a face
  double t = 0;
};

struct CellModel {
  std::array<Arm, kArms> arms;
  std::array<Vec6, kArms> ready;                    // waiting postures beside the belt
  std::array<std::vector<V3>, kArms> drop;          // bin drop point per category, on the arm's own side
  V3 drop_offset = V3::Zero();                      // alternate drops go to point +/- offset
  std::vector<Box> world;
  double belt_top = 0.8;
  std::array<std::array<double, 2>, kArms> window;  // belt stretch (x) where an arm may grasp
};

struct PlannerOptions {
  Limits limits;
  double arm_margin = 0.04, world_margin = 0.012, self_margin = 0.0;
  double check_dt = 0.025;
  // Comparison baseline: an arm must stay clear of everything the others will still sweep, not
  // only of where they are at the same instant.
  bool swept_reservation = false;
  double hover = 0.09, lift = 0.12, grasp_dz = 0.003;
  double descend_s = 0.40, close_s = 0.35, lift_s = 0.35, release_s = 0.22;
  double max_approach_s = 2.6;
  int max_checks = 90;             // trajectory checks per plan() call, bounds the planning time
};

// Everything an arm will do for one item. Times are absolute simulation seconds.
struct PickPlan {
  int arm = -1, category = -1;
  Item item;
  double speed = 0;      // predicted item speed along the belt
  double start = 0, hover = 0, close = 0, lifted = 0, release = 0, free = 0;
  Trajectory motion;     // start -> ... -> release -> waiting posture
};

// Space-time reservation planner. Every arm always has one committed trajectory that ends at
// rest; the set of committed trajectories is pairwise collision free for all future time. A new
// motion is accepted only after checking it against the others' reservations at equal times, so
// no zone locks are needed and each arm may replace its tail whenever it has new work.
class Planner {
 public:
  Planner(CellModel cell, PlannerOptions options);

  const Trajectory &committed(int arm) const { return plans_[arm]; }
  void commit(int arm, double at, const Trajectory &motion);

  // Earliest grasp of the item for an arm leaving `start` at time ts, ignoring the other arms.
  struct Estimate { double hover = 0, done = 0; double psi = 0; };
  bool estimate(int arm, const Item &item, double ts, const State &start, Estimate &e) const;
  bool plan(int arm, const Item &item, const std::vector<Item> &others, double ts, const State &start, PickPlan &out);
  // Collision-free motion to the waiting posture.
  bool planReturn(int arm, double ts, const State &start, Trajectory &out);
  // Slows down along the committed path and stops within `duration`; commits the result.
  void brake(int arm, double now, double duration);
  // Way out of a stop: straight up if low, then to the bin (category >= 0) or the waiting posture.
  bool planRecovery(int arm, double ts, const State &start, int category, Trajectory &out, double &release, double &free);
  // Do two committed motions stay at least `limit` apart from `from` on?
  bool apart(int a, int b, double from, double limit);
  // Smallest distance between committed arms over [from, to].
  double clearance(double from, double to);

  const CellModel &cell() const { return cell_; }
  const PlannerOptions &options() const { return opt_; }
  long checks = 0;
  // Where the next item of a category goes; alternates between two spots of the bin.
  V3 dropPoint(int arm, int category) const;

 private:
  struct Grasp { Trajectory motion; State hover, lifted; };
  bool hoverState(int arm, const V3 &p, double belt_speed, double psi, const Vec6 &near, State &s) const;
  bool graspMotion(int arm, const Item &item, double belt_speed, double psi, double t_hover, const State &hover, Trajectory &out) const;
  bool dropState(int arm, const V3 &point, const Vec6 &from, State &s) const;
  bool cartesianState(int arm, const Pose &pose, const V3 &vel, const V3 &acc, const Vec6 &near, State &s) const;
  // Carry to the bin, release, and the way home. Gives up after `stop` collision checks.
  bool carry(int arm, const State &from, double t0, int category, long stop,
             const std::vector<Item> &items, int target_item,
             Trajectory &out, double &release, double &free);
  bool collisionFree(int arm, const Trajectory &t, double world_margin, bool to_rest = false,
                     const std::vector<Item> *items = nullptr, int target_item = -1);
  Vec6 liftBump(int arm, const Vec6 &a, const Vec6 &b, double height) const;
  const ArmShape &reserved(int arm, long k);
  std::vector<double> fingerAngles(const Item &item) const;

  CellModel cell_;
  PlannerOptions opt_;
  std::array<Trajectory, kArms> plans_;
  std::map<std::pair<bool, int>, int> drops_;   // (side, category) -> drops planned so far
  struct Cache { long first = 0; std::vector<ArmShape> shape; std::vector<char> known; long last = -1; ArmShape rest; };
  std::array<Cache, kArms> cache_;
};
}  // namespace four_arm_sorting
