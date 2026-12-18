#pragma once
#include <mujoco/mujoco.h>

#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <random>
#include <string>

#include "four_arm_sorting/controller.hpp"
#include "four_arm_sorting/coordinator.hpp"

// The simulated plant: MuJoCo scene, belt, item feeder, gripper and torque interface,
// with the four_arm_sorting library in the loop. MuJoCo is used only to simulate the world; arm
// kinematics, dynamics, collision checks, planning and control come from the library.
// Something that goes wrong at a given time, for testing.
struct Fault {
  double time = 0;
  std::string type;          // push (N for 0.1 s on the forearm), slip (next grasp fails), stuck, resume, speed (m/s)
  int arm = 0;
  double value = 0;
};

struct CellOptions {
  std::string scene;
  double belt_speed = 0.10, spawn_period = 3.0, jitter = 0.10;
  unsigned seed = 7;
  std::string record;        // directory for events.jsonl and signals.csv
  int record_every = 5;      // physics steps per signal row
  int bin_capacity = 3;      // items a bin holds
  // false (the paper's runs): the oldest item returns to the stock when a bin reaches the capacity.
  // true: items stay; a full bin slides out with its load and comes back empty. Needs the scene
  // with the larger item stock (conveyor_scene_bins.xml) for capacities above 2.
  bool bin_exchange = false;
  double payload = 0.15;
  bool payload_known = true;
  std::vector<Fault> faults;
  double stop_s = 0.30;             // protective-stop braking time
  double cascade = 0.04;            // protective-stop spreading distance, see Coordinator::Options
  bool swept_reservation = false;   // comparison baseline, see PlannerOptions
};

struct CellStats {
  int spawned = 0, sorted = 0, wrong = 0, rejected = 0, dropped = 0;
  int bins_exchanged = 0;
  int picks = 0, missed = 0, released = 0, aborted = 0, stops = 0, contact_stops = 0;
  long robot_contacts = 0;              // physics steps in which an arm touched another arm or equipment
  long robot_item_contacts = 0;          // physics steps in which an arm touched a non-target item
  std::map<std::string, int> contact_pairs;
  double deepest = 0;
  std::array<int, 4> per_arm{};
  std::array<double, 5> moving{};       // seconds with 0..4 arms moving
  std::array<double, 4> busy{};         // seconds an arm has an item job
  double sum_sq = 0, peak_error = 0; long samples = 0;
  double peak_tau_ratio = 0, peak_external = 0; long saturated = 0;
  double min_clearance = 10;
  double min_clearance_stop = 10;
  // Geometry of the real arms against the committed trajectories, every 10 ms (see Cell::step).
  double dev_free = 0, dev_stop = 0, act_min = 10, act_min_stop = 10;   // max link-point deviation [m], min arm-arm distance of the real arms [m]
  double dev_sq = 0; long dev_n = 0;
  double min_clearance_stop_unused = 0;   // sampled every 10 ms while any arm is in a protective stop
};

class Cell {
 public:
  explicit Cell(const CellOptions &o);
  void step();                              // one 2 ms physics step
  double time() const { return d_->time; }
  mjModel *model() { return m_.get(); }
  mjData *data() { return d_.get(); }
  const CellStats &stats() const { return stats_; }
  four_arm_sorting::Coordinator &coordinator() { return *coord_; }
  four_arm_sorting::Planner &planner() { return *planner_; }
  void beltSpeed(double v) { opt_.belt_speed = v; }
  void spawnPeriod(double s) { opt_.spawn_period = s; }
  double beltSpeed() const { return running_ ? opt_.belt_speed : 0; }
  void run(bool on) { running_ = on; }
  void feed(bool on) { feeding_ = on; }
  int onBelt() const;
  std::string statusJson() const;
  std::string binFill() const;             // items per bin: back row | front row, red blue green yellow
  bool exchanging() const { return opt_.bin_exchange; }
  std::string summaryJson(double wall_seconds);

 private:
  enum class Where { Stock, Belt, Held, Sorted, Rejected, Dropped };
  struct Thing {
    std::string name, color, shape, bin;
    int body = 0, qpos = 0, dof = 0, category = 0, color_id = 0;
    double half = 0, since = 0;
    std::array<double, 7> slot{};
    Where where = Where::Stock;
  };
  struct Bin {
    std::string name;
    four_arm_sorting::V3 lo, hi;
    int mocap = -1, look = -1, category = -1;   // moving parts and colour; -1 for the reject bin
    enum class State { Open, Full, Out, Away, Back } state = State::Open;
    int count = 0;
    double since = 0, last_in = 0, offset = 0;
  };
  struct ArmIo { std::array<int, 6> q{}, v{}, act{}; int grip = 0, driver = 0; };

  int id(int type, const std::string &n) const;
  void buildModel(four_arm_sorting::CellModel &c);
  void conveyor();
  void spawn();
  void put(Thing &t, const double *pose, double vx);
  void classify();
  void emptyBin(const std::string &bin);
  void exchangeBins();
  void slide(Bin &b, double offset);
  void contacts();
  void faults();
  void event(const std::string &type, const std::string &fields);
  std::vector<four_arm_sorting::Item> observe() const;

  CellOptions opt_;
  std::unique_ptr<mjModel, void (*)(mjModel *)> m_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, void (*)(mjData *)> d_{nullptr, mj_deleteData};
  std::array<ArmIo, 4> io_;
  std::array<four_arm_sorting::Arm, 4> arms_;
  std::array<four_arm_sorting::SuperTwisting, 4> control_;
  std::unique_ptr<four_arm_sorting::Planner> planner_;
  std::unique_ptr<four_arm_sorting::Coordinator> coord_;
  std::vector<Thing> things_;
  std::vector<Bin> bins_;
  std::vector<int> owner_;                 // geom -> arm index, -3 item, -2 equipment, -1 other
  int belt_q_ = 0, belt_v_ = 0;
  double belt_top_ = 0, belt_period_ = 0, spawn_x_ = 0, next_spawn_ = 0.5;
  std::mt19937 rng_;
  bool running_ = true, feeding_ = true;
  long tick_ = 0;
  size_t next_fault_ = 0;
  std::array<double, 4> push_until_{};
  std::array<int, 4> over_{}, forearm_{};
  std::array<bool, 4> slip_{};
  CellStats stats_;
  std::ofstream events_, signals_;
};
