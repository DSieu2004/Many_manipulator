#pragma once
#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <vector>

// Endless conveyor belt and item feeder for the four-arm sorting cell.
//
// The belt is a body on the slide joint "belt_slide". Every step its velocity is set
// to the belt speed; after it has travelled one period (numeric "belt_period_m",
// equal to the stripe spacing) it is shifted back by that period. The surface is
// uniform along x, so the shift is invisible to items, which are carried purely by
// contact friction. Items ("item_<nn>_<category>_<shape>", free joints) start on a
// stock shelf; the feeder places one on the belt at site "belt_spawn" every
// spawn period, classifies where items end up (a bin, the reject bin, the floor)
// and returns rejected/dropped items to their shelf slot so the line never runs dry.
class ConveyorControl {
 public:
  using Trigger = std_srvs::srv::Trigger;
  enum class State { Stock, OnBelt, Sorted, Rejected, Dropped };

  ConveyorControl(rclcpp::Node &node, mjModel *m, mjData *d) : node_(node), m_(m), d_(d) {
    const int joint = mj_name2id(m_, mjOBJ_JOINT, "belt_slide");
    if (joint < 0) throw std::runtime_error("Conveyor requires joint belt_slide");
    belt_qpos_ = m_->jnt_qposadr[joint];
    belt_dof_ = m_->jnt_dofadr[joint];
    period_ = numeric("belt_period_m");
    top_ = numeric("belt_top_m");
    x_min_ = numeric("belt_x_min_m");
    x_max_ = numeric("belt_x_max_m");
    half_width_ = numeric("belt_half_width_m");
    const int spawn = mj_name2id(m_, mjOBJ_SITE, "belt_spawn");
    if (spawn < 0) throw std::runtime_error("Conveyor requires site belt_spawn");
    mj_kinematics(m_, d_);
    spawn_x_ = d_->site_xpos[3 * spawn];

    speed_ = declare("belt_speed", 0.10);
    spawn_period_ = declare("spawn_period_s", 3.0);
    lateral_jitter_ = declare("spawn_lateral_jitter_m", 0.10);
    running_ = declare_bool("conveyor_running", true);
    rng_.seed(static_cast<unsigned>(node_.declare_parameter("spawn_seed", 7)));
    if (speed_ < 0 || speed_ > 0.5) throw std::runtime_error("belt_speed must be in [0, 0.5] m/s");
    if (spawn_period_ <= 0) throw std::runtime_error("spawn_period_s must be positive");
    params_ = node_.add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> &list) {
      rcl_interfaces::msg::SetParametersResult result; result.successful = true;
      for (const auto &p : list) {
        if (p.get_name() == "belt_speed") {
          const double v = p.as_double();
          if (v < 0 || v > 0.5) { result.successful = false; result.reason = "belt_speed must be in [0, 0.5] m/s"; }
          else speed_ = v;
        } else if (p.get_name() == "spawn_period_s") {
          if (p.as_double() <= 0) { result.successful = false; result.reason = "spawn_period_s must be positive"; }
          else spawn_period_ = p.as_double();
        }
      }
      return result;
    });

    for (int b = 1; b < m_->nbody; ++b) {
      const char *raw = mj_id2name(m_, mjOBJ_BODY, b);
      if (!raw || std::string(raw).rfind("item_", 0) != 0) continue;
      if (m_->body_jntnum[b] != 1 || m_->jnt_type[m_->body_jntadr[b]] != mjJNT_FREE) continue;
      Item item;
      item.name = raw; item.body = b;
      item.qpos = m_->jnt_qposadr[m_->body_jntadr[b]];
      item.dof = m_->jnt_dofadr[m_->body_jntadr[b]];
      std::stringstream parts(item.name.substr(5)); std::string index;
      std::getline(parts, index, '_'); std::getline(parts, item.category, '_'); std::getline(parts, item.shape, '_');
      const int g = m_->body_geomadr[b];
      const double *size = m_->geom_size + 3 * g;
      item.half_height = m_->geom_type[g] == mjGEOM_BOX ? size[2] : m_->geom_type[g] == mjGEOM_CYLINDER ? size[1] : size[0];
      std::copy(d_->qpos + item.qpos, d_->qpos + item.qpos + 7, item.slot.begin());
      items_.push_back(item);
    }
    if (items_.empty()) throw std::runtime_error("Conveyor found no item_* free bodies");

    // Bin interiors from the bins' wall geoms (axis-aligned boxes).
    for (int b = 1; b < m_->nbody; ++b) {
      const char *raw = mj_id2name(m_, mjOBJ_BODY, b);
      if (!raw || std::string(raw).rfind("bin_", 0) != 0 || std::string(raw).rfind("bin_stand", 0) == 0) continue;
      Box box; box.name = std::string(raw).substr(4);
      box.lo = {1e9, 1e9, 1e9}; box.hi = {-1e9, -1e9, -1e9};
      for (int g = m_->body_geomadr[b]; g < m_->body_geomadr[b] + m_->body_geomnum[b]; ++g)
        for (int k = 0; k < 3; ++k) {
          box.lo[k] = std::min(box.lo[k], d_->geom_xpos[3 * g + k] - m_->geom_size[3 * g + k]);
          box.hi[k] = std::max(box.hi[k], d_->geom_xpos[3 * g + k] + m_->geom_size[3 * g + k]);
        }
      bins_.push_back(box);
    }

    status_ = node_.create_publisher<std_msgs::msg::String>("conveyor/status", 10);
    services_.push_back(node_.create_service<Trigger>("conveyor/start",
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> out) {
        running_ = true; out->success = true; out->message = "Conveyor running"; event("start", "");
      }));
    services_.push_back(node_.create_service<Trigger>("conveyor/stop",
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> out) {
        running_ = false; out->success = true; out->message = "Conveyor stopped"; event("stop", "");
      }));
    const auto directory = node_.has_parameter("record_directory") ? node_.get_parameter("record_directory").as_string()
                                                                     : node_.declare_parameter<std::string>("record_directory", "");
    if (!directory.empty()) {
      std::filesystem::create_directories(directory);
      events_.open(directory + "/conveyor_events.jsonl");
      samples_.open(directory + "/conveyor_items.csv");
      samples_ << "time_s,belt_offset_m,belt_speed_m_s";
      for (const auto &item : items_)
        samples_ << ',' << item.name << "_x," << item.name << "_y," << item.name << "_z," << item.name << "_vx," << item.name << "_state";
      samples_ << '\n';
    }
    next_spawn_ = d_->time + 0.5;
    RCLCPP_INFO(node_.get_logger(), "Conveyor: %zu items, %zu bins, belt %.2f m/s, one item every %.1f s, period %.2f m",
                items_.size(), bins_.size(), speed_, spawn_period_, period_);
  }

  bool running() const { return running_; }

  // After mj_resetData: every item is back on its shelf slot and the belt at zero.
  void reset() {
    for (auto &item : items_) { item.state = State::Stock; item.since = 0; }
    spawned_ = rejected_ = dropped_ = 0; sorted_.clear();
    next_spawn_ = d_->time + 0.5; tick_ = 0;
    event("reset", "");
  }

  // Before mj_step: drive the belt, feed and classify items.
  void update() {
    const double v = running_ ? speed_ : 0.0;
    d_->qvel[belt_dof_] = v;
    if (d_->qpos[belt_qpos_] >= period_) d_->qpos[belt_qpos_] -= period_;
    if (++tick_ % 25) return;                           // bookkeeping at 20 Hz
    classify();
    if (running_ && d_->time >= next_spawn_) {
      if (spawn()) next_spawn_ = d_->time + spawn_period_;
      else next_spawn_ = d_->time + 0.2;               // spawn area busy or no stock: retry soon
    }
    if (samples_.is_open() && tick_ % 25 == 0) sample();
  }

  void publish() {
    std::ostringstream s;
    s << std::fixed << std::setprecision(4);
    s << "{\"time\":" << d_->time << ",\"running\":" << (running_ ? "true" : "false") << ",\"speed\":" << speed_
      << ",\"spawned\":" << spawned_ << ",\"rejected\":" << rejected_ << ",\"dropped\":" << dropped_ << ",\"sorted\":{";
    bool first = true;
    for (const auto &[bin, count] : sorted_) { s << (first ? "" : ",") << '"' << bin << "\":" << count; first = false; }
    s << "},\"items\":[";
    first = true;
    for (const auto &item : items_) {
      if (item.state != State::OnBelt) continue;
      const double *p = d_->xpos + 3 * item.body;
      const double *q = d_->xquat + 4 * item.body;
      s << (first ? "" : ",") << "{\"name\":\"" << item.name << "\",\"category\":\"" << item.category << "\",\"shape\":\""
        << item.shape << "\",\"pos\":[" << p[0] << ',' << p[1] << ',' << p[2] << "],\"quat\":["
        << q[0] << ',' << q[1] << ',' << q[2] << ',' << q[3] << "],\"vel\":["
        << d_->qvel[item.dof] << ',' << d_->qvel[item.dof + 1] << ',' << d_->qvel[item.dof + 2] << "],\"since\":" << item.since << '}';
      first = false;
    }
    s << "]}";
    std_msgs::msg::String msg; msg.data = s.str();
    status_->publish(msg);
  }

  void finish() {
    RCLCPP_INFO(node_.get_logger(), "Conveyor summary: spawned=%d rejected=%d dropped=%d sorted=%d", spawned_, rejected_, dropped_, total_sorted());
    if (events_.is_open()) events_.close();
    if (samples_.is_open()) samples_.close();
  }

 private:
  struct Item {
    std::string name, category, shape;
    int body{}, qpos{}, dof{};
    double half_height{}, since{};
    std::array<double, 7> slot{};
    State state{State::Stock};
  };
  struct Box { std::string name; std::array<double, 3> lo{}, hi{}; };

  double numeric(const char *name) const {
    const int id = mj_name2id(m_, mjOBJ_NUMERIC, name);
    if (id < 0) throw std::runtime_error(std::string("Conveyor requires numeric ") + name);
    return m_->numeric_data[m_->numeric_adr[id]];
  }
  double declare(const char *name, double value) {
    return node_.has_parameter(name) ? node_.get_parameter(name).as_double() : node_.declare_parameter(name, value);
  }
  bool declare_bool(const char *name, bool value) {
    return node_.has_parameter(name) ? node_.get_parameter(name).as_bool() : node_.declare_parameter(name, value);
  }
  int total_sorted() const { int n = 0; for (const auto &[b, c] : sorted_) n += c; return n; }

  void event(const std::string &type, const std::string &item, const std::string &where = "") {
    if (!events_.is_open()) return;
    events_ << std::fixed << std::setprecision(4) << "{\"time\":" << d_->time << ",\"event\":\"" << type << '"';
    if (!item.empty()) events_ << ",\"item\":\"" << item << '"';
    if (!where.empty()) events_ << ",\"where\":\"" << where << '"';
    events_ << "}\n";
    events_.flush();
  }

  void place(Item &item, const double *pose, const double vx) {
    std::copy(pose, pose + 7, d_->qpos + item.qpos);
    for (int k = 0; k < 6; ++k) d_->qvel[item.dof + k] = 0;
    d_->qvel[item.dof] = vx;
  }

  bool spawn() {
    // Keep the spawn area clear (no item within 12 cm of the spawn point on the belt).
    for (const auto &item : items_) {
      if (item.state != State::OnBelt) continue;
      const double *p = d_->xpos + 3 * item.body;
      if (std::abs(p[0] - spawn_x_) < 0.12 && p[2] > top_ - 0.02) return false;
    }
    std::vector<Item *> stock;
    for (auto &item : items_) if (item.state == State::Stock) stock.push_back(&item);
    if (stock.empty()) {
      // Line ran dry: recycle the item that has been sitting in a bin longest.
      Item *oldest = nullptr;
      for (auto &item : items_) if (item.state == State::Sorted && (!oldest || item.since < oldest->since)) oldest = &item;
      if (!oldest) return false;
      to_stock(*oldest, "recycle_sorted");
      stock.push_back(oldest);
    }
    Item &item = *stock[std::uniform_int_distribution<size_t>(0, stock.size() - 1)(rng_)];
    const double y = std::uniform_real_distribution<double>(-lateral_jitter_, lateral_jitter_)(rng_);
    const double yaw = std::uniform_real_distribution<double>(-M_PI, M_PI)(rng_);
    const double pose[7] = {spawn_x_, y, top_ + item.half_height + 0.002, std::cos(yaw / 2), 0, 0, std::sin(yaw / 2)};
    place(item, pose, running_ ? speed_ : 0.0);
    item.state = State::OnBelt; item.since = d_->time; ++spawned_;
    event("spawn", item.name);
    return true;
  }

  void to_stock(Item &item, const std::string &why) {
    place(item, item.slot.data(), 0.0);
    item.state = State::Stock; item.since = d_->time;
    event(why, item.name);
  }

  const Box *inside_bin(const double *p) const {
    for (const auto &box : bins_)
      if (p[0] > box.lo[0] && p[0] < box.hi[0] && p[1] > box.lo[1] && p[1] < box.hi[1] && p[2] < box.hi[2]) return &box;
    return nullptr;
  }

  void classify() {
    for (auto &item : items_) {
      const double *p = d_->xpos + 3 * item.body;
      const double speed = std::sqrt(d_->qvel[item.dof] * d_->qvel[item.dof] + d_->qvel[item.dof + 1] * d_->qvel[item.dof + 1] +
                                     d_->qvel[item.dof + 2] * d_->qvel[item.dof + 2]);
      if (item.state == State::OnBelt) {
        const bool on_belt_area = p[0] > x_min_ - 0.05 && p[0] < x_max_ + 0.05 && std::abs(p[1]) < half_width_ + 0.05;
        if (on_belt_area && p[2] > top_ - 0.03) continue;  // on the belt or held above it
        if (const Box *box = inside_bin(p)) {
          if (speed > 0.05) continue;                      // still falling / settling
          item.since = d_->time;
          if (box->name == "reject") { item.state = State::Rejected; ++rejected_; event("rejected", item.name, box->name); }
          else { item.state = State::Sorted; ++sorted_[box->name]; event("sorted", item.name, box->name); }
        } else if (p[2] < 0.25 && speed < 0.05) {
          item.state = State::Dropped; item.since = d_->time; ++dropped_; event("dropped", item.name);
        }
      } else if ((item.state == State::Rejected || item.state == State::Dropped) && d_->time - item.since > 1.0) {
        to_stock(item, "restock");
      }
    }
  }

  void sample() {
    samples_ << std::fixed << std::setprecision(5) << d_->time << ',' << d_->qpos[belt_qpos_] << ',' << d_->qvel[belt_dof_];
    for (const auto &item : items_) {
      const double *p = d_->xpos + 3 * item.body;
      samples_ << ',' << p[0] << ',' << p[1] << ',' << p[2] << ',' << d_->qvel[item.dof] << ',' << static_cast<int>(item.state);
    }
    samples_ << '\n';
  }

  rclcpp::Node &node_;
  mjModel *m_;
  mjData *d_;
  int belt_qpos_{}, belt_dof_{};
  double period_{}, top_{}, x_min_{}, x_max_{}, half_width_{}, spawn_x_{};
  double speed_{}, spawn_period_{}, lateral_jitter_{}, next_spawn_{};
  bool running_{true};
  long tick_{0};
  int spawned_{0}, rejected_{0}, dropped_{0};
  std::map<std::string, int> sorted_;
  std::vector<Item> items_;
  std::vector<Box> bins_;
  std::mt19937 rng_;
  std::ofstream events_, samples_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> services_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr params_;
};
