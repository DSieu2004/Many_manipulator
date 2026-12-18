#include "cell.hpp"

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <stdexcept>
using namespace four_arm_sorting;

namespace {
const char *kArm[4] = {"a", "b", "c", "d"};
const char *kJoint[6] = {"shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"};
const char *kColor[4] = {"red", "blue", "green", "yellow"};
std::string bodyName(const mjModel *m, int b) { const char *n = mj_id2name(m, mjOBJ_BODY, b); return n ? n : ""; }
bool starts(const std::string &s, const std::string &p) { return s.rfind(p, 0) == 0; }
int colorId(const std::string &c) {
  for (int i = 0; i < 4; ++i) if (c == kColor[i]) return i;
  throw std::runtime_error("unknown colour " + c);
}
}  // namespace

int Cell::id(int type, const std::string &n) const {
  const int i = mj_name2id(m_.get(), type, n.c_str());
  if (i < 0) throw std::runtime_error("scene has no " + n);
  return i;
}

Cell::Cell(const CellOptions &o) : opt_(o), rng_(o.seed) {
  char err[2000] = "";
  m_.reset(mj_loadXML(o.scene.c_str(), nullptr, err, sizeof err));
  if (!m_) throw std::runtime_error(std::string("cannot load scene: ") + err);
  mjModel *m = m_.get();
  d_.reset(mj_makeData(m));
  mjData *d = d_.get();
  mj_kinematics(m, d);

  CellModel cell;
  buildModel(cell);
  PlannerOptions planning;
  planning.swept_reservation = o.swept_reservation;
  planner_ = std::make_unique<Planner>(cell, planning);
  Coordinator::Options copt;
  copt.cascade = opt_.cascade;
  copt.stop_s = opt_.stop_s;
  coord_ = std::make_unique<Coordinator>(*planner_, copt);
  coord_->on_event = [this](Coordinator::Event e, const PickPlan &p, double) {
    if (e == Coordinator::Event::Stopped) ++stats_.stops;
    if (p.item.id < 0) {
      if (e == Coordinator::Event::Stopped || e == Coordinator::Event::Recovered)
        event(e == Coordinator::Event::Stopped ? "stopped" : "recovered", std::string(",\"arm\":\"") + kArm[p.arm] + "\"");
      return;
    }
    Thing &t = things_[p.item.id];
    const char *names[] = {"picked", "missed", "released", "aborted", "stopped", "recovered"};
    std::ostringstream f;
    f << ",\"arm\":\"" << kArm[p.arm] << "\",\"item\":\"" << t.name << '"';
    if (e == Coordinator::Event::Picked) { ++stats_.picks; ++stats_.per_arm[p.arm]; t.where = Where::Held; }
    if (e == Coordinator::Event::Missed) { ++stats_.missed; slip_[p.arm] = false; }
    if (e == Coordinator::Event::Released) ++stats_.released;
    if (e == Coordinator::Event::Aborted) ++stats_.aborted;
    f << ",\"start\":" << p.start << ",\"hover\":" << p.hover << ",\"release\":" << p.release;
    event(names[static_cast<int>(e)], f.str());
  };

  for (int k = 0; k < 4; ++k) {
    for (int i = 0; i < 6; ++i) {
      const int a = io_[k].act[i];
      // Direct torque interface: no hidden position servo in the simulated actuator.
      m->actuator_gaintype[a] = mjGAIN_FIXED; m->actuator_biastype[a] = mjBIAS_NONE;
      mju_zero(m->actuator_gainprm + mjNGAIN * a, mjNGAIN); m->actuator_gainprm[mjNGAIN * a] = 1;
      mju_zero(m->actuator_biasprm + mjNBIAS * a, mjNBIAS);
      m->actuator_ctrlrange[2 * a] = m->actuator_forcerange[2 * a];
      m->actuator_ctrlrange[2 * a + 1] = m->actuator_forcerange[2 * a + 1];
      d->qpos[io_[k].q[i]] = cell.ready[k][i];
    }
    control_[k].reset(cell.ready[k], Vec6::Zero());
  }
  if (!o.record.empty()) {
    std::filesystem::create_directories(o.record);
    events_.open(o.record + "/events.jsonl");
    signals_.open(o.record + "/signals.csv");
    signals_ << "time_s";
    for (const char *a : kArm) {
      signals_ << ',' << a << "_job," << a << "_grip";
      for (const char *f : {"qref", "q", "dqref", "dq", "tau", "s", "ext"}) for (int i = 1; i <= 6; ++i) signals_ << ',' << a << '_' << f << i;
    }
    signals_ << ",min_separation_m,real_separation_m,link_deviation_m\n";
  }
  mj_forward(m, d);
}

void Cell::buildModel(CellModel &c) {
  mjModel *m = m_.get();
  mjData *d = d_.get();
  auto numeric = [&](const char *n) { return m->numeric_data[m->numeric_adr[id(mjOBJ_NUMERIC, n)]]; };
  belt_top_ = numeric("belt_top_m"); belt_period_ = numeric("belt_period_m");
  const double x0 = numeric("belt_x_min_m"), x1 = numeric("belt_x_max_m");
  spawn_x_ = d->site_xpos[3 * id(mjOBJ_SITE, "belt_spawn")];
  const int slide = id(mjOBJ_JOINT, "belt_slide");
  belt_q_ = m->jnt_qposadr[slide]; belt_v_ = m->jnt_dofadr[slide];
  c.belt_top = belt_top_;
  c.drop_offset = V3(opt_.bin_exchange ? 0.03 : 0.0, 0.045, 0);

  for (int k = 0; k < 4; ++k) {
    const std::string p = std::string(kArm[k]) + "_";
    const double *b = m->body_pos + 3 * id(mjOBJ_BODY, p + "mount");
    const double side = b[1] > 0 ? 1 : -1;
    arms_[k] = c.arms[k] = Arm(V3(b[0], b[1], b[2]), side * M_PI / 2);
    for (int i = 0; i < 6; ++i) {
      const int j = id(mjOBJ_JOINT, p + kJoint[i] + "_joint");
      io_[k].q[i] = m->jnt_qposadr[j]; io_[k].v[i] = m->jnt_dofadr[j];
      io_[k].act[i] = id(mjOBJ_ACTUATOR, p + kJoint[i]);
    }
    forearm_[k] = id(mjOBJ_BODY, p + "forearm_link");
    io_[k].grip = id(mjOBJ_ACTUATOR, p + "gripper_fingers_actuator");
    io_[k].driver = m->jnt_qposadr[id(mjOBJ_JOINT, p + "gripper_right_driver_joint")];
    const std::string row = side > 0 ? "bin_back_" : "bin_front_";
    for (const char *color : kColor) {
      const double *s = d->site_xpos + 3 * id(mjOBJ_SITE, row + color + "_drop");
      c.drop[k].push_back(V3(s[0], s[1], s[2] - 0.03));
    }
    // Belt stretch each arm may grasp in, relative to its base; trimmed to the belt.
    const double flow = b[0] < 0 ? -1 : 1;
    c.window[k] = {std::max(x0 + 0.20, b[0] - (flow < 0 ? 0.70 : 0.95)), std::min(x1 - 0.12, b[0] + (flow < 0 ? 0.95 : 0.78))};
    // Waiting posture: gripper down, beside the belt, in front of the arm's own base.
    const Vec6 home = (Vec6() << 0, -2.0, 2.6, -2.1708, -M_PI / 2, 0).finished();
    Pose ready;
    ready.p = V3(b[0], side * 0.31, belt_top_ + 0.24);
    ready.R.col(2) = V3(0, 0, -1); ready.R.col(1) = V3(1, 0, 0); ready.R.col(0) = ready.R.col(1).cross(ready.R.col(2));
    if (!c.arms[k].ikNear(ready, home, c.ready[k])) throw std::runtime_error("waiting posture is unreachable");
  }

  owner_.assign(m->ngeom, -1);
  auto box = [&](int body) {
    Box b{V3::Constant(1e9), V3::Constant(-1e9)};
    for (int g = m->body_geomadr[body]; g < m->body_geomadr[body] + m->body_geomnum[body]; ++g) {
      if (!m->geom_contype[g]) continue;
      const V3 p(d->geom_xpos[3 * g], d->geom_xpos[3 * g + 1], d->geom_xpos[3 * g + 2]), h(m->geom_size[3 * g], m->geom_size[3 * g + 1], m->geom_size[3 * g + 2]);
      b.lo = b.lo.cwiseMin(p - h); b.hi = b.hi.cwiseMax(p + h);
    }
    return b;
  };
  for (int b = 1; b < m->nbody; ++b) {
    const std::string n = bodyName(m, b);
    int own = -2;
    for (int k = 0; k < 4; ++k) if (starts(n, std::string(kArm[k]) + "_")) own = k;
    if (starts(n, "item_") && n != "item_shelf") {
      own = -3;
      Thing t;
      t.name = n; t.body = b; t.qpos = m->jnt_qposadr[m->body_jntadr[b]]; t.dof = m->jnt_dofadr[m->body_jntadr[b]];
      std::stringstream parts(n.substr(5));
      std::string index;
      std::getline(parts, index, '_'); std::getline(parts, t.color, '_'); std::getline(parts, t.shape, '_');
      t.color_id = t.category = colorId(t.color);
      const double *s = m->geom_size + 3 * m->body_geomadr[b];
      t.half = t.shape == "box" ? s[2] : t.shape == "cylinder" ? s[1] : s[0];
      std::copy(d->qpos + t.qpos, d->qpos + t.qpos + 7, t.slot.begin());
      things_.push_back(t);
    }
    for (int g = m->body_geomadr[b]; g < m->body_geomadr[b] + m->body_geomnum[b]; ++g) if (m->geom_contype[g]) owner_[g] = own;
    if (starts(n, "bin_") && !starts(n, "bin_stand")) {
      const Box x = box(b);
      Bin bin{n.substr(4), x.lo, x.hi};
      if (bin.name != "reject") {
        const size_t cut = bin.name.find('_');
        bin.category = colorId(bin.name.substr(cut + 1));
        bin.mocap = m->body_mocapid[b];
        const int look = mj_name2id(m, mjOBJ_BODY, ("look_" + bin.name).c_str());
        if (look >= 0) bin.look = m->body_mocapid[look];
        if (opt_.bin_exchange && bin.mocap < 0) throw std::runtime_error("bin exchange needs movable bins in the scene");
      }
      bins_.push_back(bin);
    }
    if (starts(n, "bin_") || starts(n, "pedestal_") || n == "item_shelf") c.world.push_back(box(b));
  }
  // Belt with its frame, then the two side guards.
  c.world.push_back({V3(x0, -0.23, 0), V3(x1, 0.23, belt_top_)});
  for (int g = 0; g < m->ngeom; ++g) if (m->geom_bodyid[g] == 0 && m->geom_contype[g]) owner_[g] = -2;
  for (double y : {-0.215, 0.215}) c.world.push_back({V3(x0, y - 0.008, belt_top_), V3(x1, y + 0.008, belt_top_ + 0.03)});
}

void Cell::event(const std::string &type, const std::string &fields) {
  if (events_.is_open()) events_ << "{\"time\":" << std::fixed << std::setprecision(3) << d_->time << ",\"event\":\"" << type << '"' << fields << "}\n" << std::flush;
}

void Cell::put(Thing &t, const double *pose, double vx) {
  std::copy(pose, pose + 7, d_->qpos + t.qpos);
  std::fill(d_->qvel + t.dof, d_->qvel + t.dof + 6, 0.0);
  d_->qvel[t.dof] = vx;
}

int Cell::onBelt() const {
  return static_cast<int>(std::count_if(things_.begin(), things_.end(), [](const Thing &t) { return t.where == Where::Belt || t.where == Where::Held; }));
}

std::vector<Item> Cell::observe() const {
  std::vector<Item> out;
  for (size_t i = 0; i < things_.size(); ++i) {
    const Thing &t = things_[i];
    const double *p = d_->qpos + t.qpos;
    if (t.where != Where::Belt || p[2] < belt_top_ || p[2] > belt_top_ + 0.06) continue;
    Item it;
    it.id = static_cast<int>(i); it.category = t.category; it.p = V3(p[0], p[1], p[2]); it.vx = d_->qvel[t.dof]; it.vy = d_->qvel[t.dof + 1]; it.square = t.shape == "box"; it.t = d_->time;
    it.yaw = std::atan2(2 * (p[3] * p[6] + p[4] * p[5]), 1 - 2 * (p[5] * p[5] + p[6] * p[6]));
    out.push_back(it);
  }
  return out;
}

void Cell::spawn() {
  for (const Thing &t : things_)
    if (t.where == Where::Belt && std::abs(d_->qpos[t.qpos] - spawn_x_) < 0.12) { next_spawn_ = d_->time + 0.1; return; }
  std::vector<Thing *> stock;
  for (Thing &t : things_) if (t.where == Where::Stock) stock.push_back(&t);
  if (stock.empty()) {
    if (opt_.bin_exchange) { next_spawn_ = d_->time + 0.1; return; }
    // Reuse the item that has been in a bin longest.
    Thing *old = nullptr;
    for (Thing &t : things_) if (t.where == Where::Sorted && d_->time - t.since > 1 && (!old || t.since < old->since)) old = &t;
    if (!old) { next_spawn_ = d_->time + 0.1; return; }
    stock.push_back(old);
  }
  Thing &t = *stock[std::uniform_int_distribution<size_t>(0, stock.size() - 1)(rng_)];
  const double y = std::uniform_real_distribution<double>(-opt_.jitter, opt_.jitter)(rng_), yaw = std::uniform_real_distribution<double>(-M_PI, M_PI)(rng_);
  const double pose[7] = {spawn_x_, y, belt_top_ + t.half + 0.001, std::cos(yaw / 2), 0, 0, std::sin(yaw / 2)};
  put(t, pose, beltSpeed());
  t.where = Where::Belt; t.since = d_->time; ++stats_.spawned;
  next_spawn_ = d_->time + opt_.spawn_period;
  event("spawn", ",\"item\":\"" + t.name + "\"");
}

// Bins are small: keep at most `bin_capacity` items in each, as if a full bin were swapped.
void Cell::emptyBin(const std::string &bin) {
  Thing *old = nullptr;
  int count = 0;
  for (Thing &t : things_)
    if (t.where == Where::Sorted && t.bin == bin) { ++count; if (!old || t.since < old->since) old = &t; }
  if (count < opt_.bin_capacity) return;
  put(*old, old->slot.data(), 0);
  old->where = Where::Stock;
}

void Cell::slide(Bin &b, double offset) {
  const double side = b.name.rfind("back", 0) == 0 ? 1 : -1, step = side * (offset - b.offset);
  b.offset = offset;
  if (b.mocap >= 0) d_->mocap_pos[3 * b.mocap + 1] += step;
  if (b.look >= 0) d_->mocap_pos[3 * b.look + 1] += step;
  for (Thing &t : things_)
    if (t.where == Where::Sorted && t.bin == b.name) {          // the load travels with its bin
      d_->qpos[t.qpos + 1] += step;
      std::fill(d_->qvel + t.dof, d_->qvel + t.dof + 6, 0.0);
    }
}

// A full bin takes no new picks, waits for what is already on its way, slides out from the robots
// on its rails, is swapped for an empty one and slides back.
void Cell::exchangeBins() {
  constexpr double kTravel = 0.75, kMove = 2.5, kSwap = 1.5;
  auto ease = [](double s) { s = std::clamp(s, 0.0, 1.0); return s * s * (3 - 2 * s); };
  const double now = d_->time;
  for (Bin &b : bins_) {
    if (b.category < 0) continue;
    const bool back = b.name.rfind("back", 0) == 0;
    const std::array<int, 2> arms = back ? std::array<int, 2>{0, 1} : std::array<int, 2>{2, 3};
    int coming = 0;
    for (int k : arms) coming += coord_->delivering(k, b.category);
    if (coming) b.last_in = now;                 // a released item still needs a moment to land
    switch (b.state) {
      case Bin::State::Open:
        if (b.count + coming >= opt_.bin_capacity) {
          b.state = Bin::State::Full;
          for (int k : arms) coord_->closed.insert({k, b.category});
          event("bin_full", ",\"bin\":\"" + b.name + "\"");
        }
        break;
      case Bin::State::Full:
        if (coming || now - b.last_in < 1.0) break;
        if (b.count >= opt_.bin_capacity) { b.state = Bin::State::Out; b.since = now; }
        else {                                                   // a pick was given up: still room
          b.state = Bin::State::Open;
          for (int k : arms) coord_->closed.erase({k, b.category});
        }
        break;
      case Bin::State::Out:
        slide(b, kTravel * ease((now - b.since) / kMove));
        if (now - b.since >= kMove) {
          for (Thing &t : things_)
            if (t.where == Where::Sorted && t.bin == b.name) { put(t, t.slot.data(), 0); t.where = Where::Stock; }
          b.count = 0; b.state = Bin::State::Away; b.since = now; ++stats_.bins_exchanged;
          event("bin_exchanged", ",\"bin\":\"" + b.name + "\"");
        }
        break;
      case Bin::State::Away:
        if (now - b.since >= kSwap) { b.state = Bin::State::Back; b.since = now; }
        break;
      case Bin::State::Back:
        slide(b, kTravel * (1 - ease((now - b.since) / kMove)));
        if (now - b.since >= kMove) {
          b.state = Bin::State::Open;
          for (int k : arms) coord_->closed.erase({k, b.category});
        }
        break;
    }
  }
  // Signal tower: amber while a bin is being exchanged.
  const int lamp = mj_name2id(m_.get(), mjOBJ_MATERIAL, "lamp_amber_off");
  if (lamp >= 0) {
    const bool busy = std::any_of(bins_.begin(), bins_.end(), [](const Bin &b) { return b.state != Bin::State::Open; });
    m_->mat_emission[lamp] = busy ? 0.9f : 0.0f;
    m_->mat_rgba[4 * lamp] = busy ? 1.0f : 0.45f;
    m_->mat_rgba[4 * lamp + 1] = busy ? 0.65f : 0.30f;
  }
}

void Cell::classify() {
  for (Thing &t : things_) {
    const double *p = d_->qpos + t.qpos, *v = d_->qvel + t.dof;
    const double speed = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (t.where == Where::Belt || t.where == Where::Held) {
      for (Bin &b : bins_) {
        // A heaped bin may hold an item slightly above its rim.
        const double top = b.hi.z() + (opt_.bin_exchange && b.category >= 0 ? 0.06 : 0.0);
        if (b.offset > 0 || p[0] < b.lo.x() || p[0] > b.hi.x() || p[1] < b.lo.y() || p[1] > b.hi.y() || p[2] > top || speed > 0.05) continue;
        t.since = d_->time;
        if (b.name == "reject") { t.where = Where::Rejected; ++stats_.rejected; }
        else {
          // Ground truth check: the bin's colour against the item's own colour.
          const bool right = b.name.substr(b.name.find('_') + 1) == t.color;
          t.where = Where::Sorted; t.bin = b.name; ++(right ? stats_.sorted : stats_.wrong);
          if (opt_.bin_exchange) { ++b.count; b.last_in = d_->time; }
          else emptyBin(b.name);
        }
        event(b.name == "reject" ? "rejected" : "sorted", ",\"item\":\"" + t.name + "\",\"bin\":\"" + b.name + "\"");
        break;
      }
      if ((t.where == Where::Belt || t.where == Where::Held) && p[2] < belt_top_ - 0.10 && speed < 0.05) {
        t.where = Where::Dropped; t.since = d_->time; ++stats_.dropped;
        event("dropped", ",\"item\":\"" + t.name + "\"");
      } else if (t.where == Where::Held && p[2] < belt_top_ + 0.035 && std::abs(p[1]) < 0.2 && std::abs(v[0] - beltSpeed()) < 0.01) {
        t.where = Where::Belt;   // slipped out of a gripper back onto the belt
        event("slipped", ",\"item\":\"" + t.name + "\"");
      }
    } else if ((t.where == Where::Rejected || t.where == Where::Dropped) && d_->time - t.since > 1) {
      put(t, t.slot.data(), 0);
      t.where = Where::Stock;
    }
  }
}

void Cell::conveyor() {
  d_->qvel[belt_v_] = beltSpeed();
  if (d_->qpos[belt_q_] >= belt_period_) d_->qpos[belt_q_] -= belt_period_;
  if (tick_ % 10) return;
  classify();
  if (running_ && feeding_ && d_->time >= next_spawn_) spawn();
}

void Cell::faults() {
  while (next_fault_ < opt_.faults.size() && d_->time >= opt_.faults[next_fault_].time) {
    const Fault &f = opt_.faults[next_fault_++];
    if (f.type == "push") { push_until_[f.arm] = d_->time + 0.1; d_->xfrc_applied[6 * forearm_[f.arm]] = f.value; }
    else if (f.type == "slip") slip_[f.arm] = true;
    else if (f.type == "stuck") coord_->enable(f.arm, false, d_->time);
    else if (f.type == "resume") coord_->enable(f.arm, true, d_->time);
    else if (f.type == "speed") opt_.belt_speed = f.value;
    else throw std::runtime_error("unknown fault " + f.type);
    event("fault", ",\"type\":\"" + f.type + "\",\"arm\":\"" + kArm[f.arm] + "\",\"value\":" + std::to_string(f.value));
  }
  for (int k = 0; k < 4; ++k)
    if (push_until_[k] > 0 && d_->time >= push_until_[k]) { d_->xfrc_applied[6 * forearm_[k]] = 0; push_until_[k] = 0; }
}

void Cell::contacts() {
  bool hit = false;
  bool item_hit = false;
  for (int c = 0; c < d_->ncon; ++c) {
    const auto &k = d_->contact[c];
    const int a = owner_[k.geom1], b = owner_[k.geom2];
    const std::string x = bodyName(m_.get(), m_->geom_bodyid[k.geom1]), y = bodyName(m_.get(), m_->geom_bodyid[k.geom2]);
    if (k.dist > 0) continue;
    if ((a == -3 && b >= 0) || (b == -3 && a >= 0)) {
      const int arm = a >= 0 ? a : b;
      const std::string &item_name = a == -3 ? x : y;
      const PickPlan *plan = coord_->plan(arm);
      if (plan && plan->item.id >= 0 && things_[plan->item.id].name == item_name) continue;
      item_hit = true;
      ++stats_.contact_pairs[kArm[arm] + std::string(" / ") + item_name];
      stats_.deepest = std::min(stats_.deepest, k.dist);
      continue;
    }
    if ((a < 0 && b < 0) || a == -1 || b == -1 || a == b) continue;
    if ((starts(x, "pedestal_") && y.find("_base") == 1) || (starts(y, "pedestal_") && x.find("_base") == 1)) continue;
    hit = true;
    ++stats_.contact_pairs[x + " / " + y];
    stats_.deepest = std::min(stats_.deepest, k.dist);
  }
  stats_.robot_contacts += hit;
  stats_.robot_item_contacts += item_hit;
}

void Cell::step() {
  mjModel *m = m_.get();
  mjData *d = d_.get();
  faults();
  conveyor();
  const double t = d->time;
  std::array<bool, 4> holding;
  for (int k = 0; k < 4; ++k) {
    const double driver = d->qpos[io_[k].driver];        // 0 open, 0.8 closed on nothing
    holding[k] = driver > 0.12 && driver < 0.60;
  }
  if (tick_ % 5 == 0) coord_->update(t, beltSpeed(), observe(), holding);
  if (opt_.bin_exchange) exchangeBins();

  int moving = 0;
  const bool row = signals_.is_open() && tick_ % opt_.record_every == 0;
  if (row) signals_ << std::setprecision(7) << t;
  std::array<Vec6, 4> qa, qr;
  for (int k = 0; k < 4; ++k) {
    Vec6 q, v;
    for (int i = 0; i < 6; ++i) { q[i] = d->qpos[io_[k].q[i]]; v[i] = d->qvel[io_[k].v[i]]; }
    const State ref = coord_->reference(k, t);
    qa[k] = q; qr[k] = ref.q;
    control_[k].payload(opt_.payload_known && coord_->carrying(k, t) ? opt_.payload : 0);
    const auto u = control_[k].update(arms_[k], q, v, ref, m->opt.timestep);
    for (int i = 0; i < 6; ++i) d->ctrl[io_[k].act[i]] = u.tau[i];
    const double goal = coord_->gripperClosed(k, t) && !slip_[k] ? 255 : 0, step = 255 * m->opt.timestep / 0.12;
    double &grip = d->ctrl[io_[k].grip];
    grip += std::clamp(goal - grip, -step, step);

    // Unexpected contact: the momentum observer sees almost nothing in free motion (< 0.5 Nm).
    const Vec6 limit = coord_->contactExpected(k, t) ? (Vec6() << 25, 55, 36, 12, 10, 3).finished() : (Vec6() << 6, 6, 5, 4, 4, 3).finished();
    over_[k] = (u.external.cwiseAbs().array() > limit.array()).any() && t > 0.2 ? over_[k] + 1 : 0;
    if (over_[k] == 3 && !coord_->stopped(k)) {
      ++stats_.contact_stops;
      event("contact", std::string(",\"arm\":\"") + kArm[k] + "\",\"torque\":" + std::to_string(u.external.cwiseAbs().maxCoeff()));
      coord_->stop(k, t);
    }

    const bool is_moving = v.norm() > 0.01, job = coord_->plan(k) && coord_->plan(k)->item.id >= 0;
    moving += is_moving;
    stats_.busy[k] += job * m->opt.timestep;
    stats_.sum_sq += u.error.squaredNorm(); stats_.samples += 6;
    stats_.peak_error = std::max(stats_.peak_error, u.error.cwiseAbs().maxCoeff());
    stats_.peak_tau_ratio = std::max(stats_.peak_tau_ratio, u.tau.cwiseAbs().cwiseQuotient(Dynamics::torqueLimit()).maxCoeff());
    stats_.peak_external = std::max(stats_.peak_external, u.external.cwiseAbs().maxCoeff());
    stats_.saturated += u.saturated;
    if (row) {
      signals_ << ',' << job << ',' << grip;
      for (const Vec6 &x : {ref.q, q, ref.v, v, u.tau, u.s, u.external}) for (int i = 0; i < 6; ++i) signals_ << ',' << x[i];
    }
  }
  if (row) signals_ << ',' << planner_->clearance(t, t);
  if (tick_ % 5 == 0 || row) {
    // How far the real arms are from their committed trajectories, and how close they really are to one another.
    std::array<ArmShape, 4> act, com;
    bool any_stop = false;
    double dev_all = 0, sep_all = 10;
    for (int k = 0; k < 4; ++k) {
      act[k] = armShape(arms_[k], qa[k]); com[k] = armShape(arms_[k], qr[k]);
      double dev = 0;
      for (int i = 0; i < kBodyCapsules; ++i) dev = std::max({dev, (act[k].c[i].a - com[k].c[i].a).norm(), (act[k].c[i].b - com[k].c[i].b).norm()});
      dev_all = std::max(dev_all, dev);
      const bool stp = coord_->stopped(k);
      any_stop |= stp;
      (stp ? stats_.dev_stop : stats_.dev_free) = std::max(stp ? stats_.dev_stop : stats_.dev_free, dev);
      if (!stp) { stats_.dev_sq += dev * dev; ++stats_.dev_n; }
    }
    for (int a = 0; a < 4; ++a) for (int b = a + 1; b < 4; ++b) {
      const double g = distance(act[a], act[b], 1.0);
      sep_all = std::min(sep_all, g);
      stats_.act_min = std::min(stats_.act_min, g);
      if (any_stop) stats_.act_min_stop = std::min(stats_.act_min_stop, g);
    }
    if (row) signals_ << ',' << sep_all << ',' << dev_all;
  }
  if (row) signals_ << '\n';
  stats_.moving[moving] += m->opt.timestep;
  mj_step(m, d);
  contacts();
  for (int w : {mjWARN_BADQPOS, mjWARN_BADQVEL, mjWARN_BADQACC, mjWARN_BADCTRL})
    if (d->warning[w].number) throw std::runtime_error("MuJoCo reported an unstable simulation");
  if (tick_ % 50 == 0) stats_.min_clearance = std::min(stats_.min_clearance, planner_->clearance(t, t));
  if (tick_ % 5 == 0) for (int k = 0; k < 4; ++k) if (coord_->stopped(k)) { stats_.min_clearance_stop = std::min(stats_.min_clearance_stop, planner_->clearance(t, t)); break; }
  ++tick_;
}

std::string Cell::binFill() const {
  std::ostringstream s;
  for (const char *row : {"back_", "front_"}) {
    if (s.tellp() > 0) s << " | ";
    for (const char *color : kColor)
      for (const Bin &b : bins_) if (b.name == std::string(row) + color) s << (b.state == Bin::State::Open ? std::to_string(b.count) : std::string("FULL")) << ' ';
  }
  return s.str();
}

std::string Cell::statusJson() const {
  std::ostringstream s;
  s << std::fixed << std::setprecision(3) << "{\"time\":" << d_->time << ",\"running\":" << (running_ ? "true" : "false") << ",\"speed\":" << opt_.belt_speed
    << ",\"spawned\":" << stats_.spawned << ",\"sorted\":" << stats_.sorted << ",\"wrong\":" << stats_.wrong << ",\"rejected\":" << stats_.rejected
    << ",\"dropped\":" << stats_.dropped << ",\"missed\":" << stats_.missed << ",\"arms\":{";
  for (int k = 0; k < 4; ++k) {
    const PickPlan *p = coord_->plan(k);
    s << (k ? "," : "") << '"' << kArm[k] << "\":\"" << (p && p->item.id >= 0 ? things_[p->item.id].name : "") << '"';
  }
  s << "}";
  if (opt_.bin_exchange) {
    s << ",\"bins_exchanged\":" << stats_.bins_exchanged << ",\"bins\":{";
    bool first = true;
    for (const Bin &b : bins_) if (b.category >= 0) { s << (first ? "" : ",") << '"' << b.name << "\":" << b.count; first = false; }
    s << "}";
  }
  s << "}";
  return s.str();
}

std::string Cell::summaryJson(double wall) {
  const auto &s = stats_;
  std::ostringstream o;
  const double T = d_->time;
  const int finished = s.sorted + s.wrong + s.rejected + s.dropped;
  o << std::fixed << std::setprecision(4) << "{\n \"belt_speed_m_s\": " << opt_.belt_speed << ", \"spawn_period_s\": " << opt_.spawn_period << ", \"seed\": " << opt_.seed
    << ",\n \"sim_s\": " << T << ", \"wall_s\": " << wall
    << ",\n \"spawned\": " << s.spawned << ", \"sorted_right\": " << s.sorted << ", \"sorted_wrong\": " << s.wrong << ", \"rejected\": " << s.rejected
    << ", \"dropped\": " << s.dropped << ", \"left_in_cell\": " << onBelt()
    << (opt_.bin_exchange ? ",\n \"bins_exchanged\": " + std::to_string(s.bins_exchanged) : std::string())
    << ",\n \"sorted_fraction\": " << (finished ? double(s.sorted) / finished : 0)
    << ",\n \"picks\": " << s.picks << ", \"missed\": " << s.missed << ", \"aborted\": " << s.aborted << ", \"stops\": " << s.stops << ", \"contact_stops\": " << s.contact_stops << ", \"per_arm\": [" << s.per_arm[0] << ", " << s.per_arm[1] << ", " << s.per_arm[2] << ", " << s.per_arm[3] << "]"
    << ",\n \"items_per_min\": " << 60 * s.sorted / T
    << ",\n \"fraction_0_to_4_arms_moving\": [";
  for (int i = 0; i < 5; ++i) o << (i ? ", " : "") << s.moving[i] / T;
  o << "],\n \"busy_fraction\": [";
  for (int i = 0; i < 4; ++i) o << (i ? ", " : "") << s.busy[i] / T;
  o << "],\n \"robot_contact_steps\": " << s.robot_contacts
    << ", \"robot_item_contact_steps\": " << s.robot_item_contacts
    << ", \"min_clearance_in_stop_m\": " << s.min_clearance_stop
    << ", \"link_deviation_free_max_m\": " << s.dev_free << ", \"link_deviation_free_rms_m\": " << std::sqrt(s.dev_sq / std::max(1L, s.dev_n)) << ", \"link_deviation_stop_max_m\": " << s.dev_stop
    << ", \"actual_arm_distance_min_m\": " << s.act_min << ", \"actual_arm_distance_in_stop_m\": " << s.act_min_stop
    << ", \"deepest_contact_m\": " << s.deepest << ", \"contact_pairs\": {";
  bool first = true;
  for (const auto &[n, c] : s.contact_pairs) { o << (first ? "" : ", ") << '"' << n << "\": " << c; first = false; }
  o << "},\n \"min_arm_clearance_m\": " << s.min_clearance
    << ",\n \"plans\": " << coord_->plans << ", \"plans_rejected\": " << coord_->rejected << ", \"plan_ms_mean\": " << (coord_->plans ? coord_->total_plan_ms / coord_->plans : 0)
    << ", \"plan_ms_max\": " << coord_->max_plan_ms << ", \"decision_ms_max\": " << coord_->max_cycle_ms
    << ",\n \"tracking_rms_rad\": " << std::scientific << std::sqrt(s.sum_sq / std::max(1L, s.samples)) << ", \"tracking_peak_rad\": " << s.peak_error << std::fixed
    << ",\n \"peak_torque_ratio\": " << s.peak_tau_ratio << ", \"saturated_updates\": " << s.saturated << ", \"peak_external_torque_nm\": " << s.peak_external << "\n}\n";
  return o.str();
}
