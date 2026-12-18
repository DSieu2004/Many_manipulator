// ROS 2 node: the sorting cell in a MuJoCo window, running in real time.
#include <cstring>
#include <GLFW/glfw3.h>

#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "cell.hpp"

class Window {
 public:
  Window(Cell &cell, std::function<void()> pause) : cell_(cell), pause_(std::move(pause)) {
    glfwSetErrorCallback([](int, const char *e) { std::fprintf(stderr, "GLFW: %s\n", e); });
    if (!glfwInit()) throw std::runtime_error("cannot open a window; check DISPLAY or use headless:=true");
    const GLFWvidmode *mode = glfwGetVideoMode(glfwGetPrimaryMonitor());
    glfwWindowHint(GLFW_SAMPLES, 4);
    w_ = glfwCreateWindow(mode ? mode->width * 4 / 5 : 1280, mode ? mode->height * 4 / 5 : 800, "Four-arm sorting", nullptr, nullptr);
    if (!w_) { glfwTerminate(); throw std::runtime_error("cannot create the window"); }
    glfwMakeContextCurrent(w_);
    glfwSwapInterval(1);
    mjv_defaultCamera(&camera_); mjv_defaultOption(&option_); mjv_defaultScene(&scene_); mjr_defaultContext(&context_);
    mjv_defaultFreeCamera(cell.model(), &camera_);
    camera_.lookat[0] = 0; camera_.lookat[1] = 0; camera_.lookat[2] = 0.9;
    camera_.distance = 5.0; camera_.azimuth = 90; camera_.elevation = -38;
    mjv_makeScene(cell.model(), &scene_, 4000);
    mjr_makeContext(cell.model(), &context_, mjFONTSCALE_150);
    glfwSetWindowUserPointer(w_, this);
    glfwSetKeyCallback(w_, [](GLFWwindow *w, int key, int, int action, int) {
      if (action != GLFW_PRESS) return;
      Window *self = static_cast<Window *>(glfwGetWindowUserPointer(w));
      if (key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(w, 1);
      if (key == GLFW_KEY_SPACE) self->pause_();
      if (key >= GLFW_KEY_1 && key <= GLFW_KEY_4) {
        const int k = key - GLFW_KEY_1;
        self->out_[k] = !self->out_[k];
        self->cell_.coordinator().enable(k, !self->out_[k], self->cell_.time());
      }
    });
    glfwSetCursorPosCallback(w_, [](GLFWwindow *w, double x, double y) {
      Window *self = static_cast<Window *>(glfwGetWindowUserPointer(w));
      const double dx = x - self->x_, dy = y - self->y_;
      self->x_ = x; self->y_ = y;
      const bool left = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_LEFT), right = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_RIGHT);
      if (!left && !right) return;
      int width, height;
      glfwGetWindowSize(w, &width, &height);
      mjv_moveCamera(self->cell_.model(), left ? mjMOUSE_ROTATE_V : mjMOUSE_MOVE_V, dx / height, dy / height, &self->camera_);
    });
    glfwSetScrollCallback(w_, [](GLFWwindow *w, double, double dy) {
      Window *self = static_cast<Window *>(glfwGetWindowUserPointer(w));
      mjv_moveCamera(self->cell_.model(), mjMOUSE_ZOOM, 0, -0.05 * dy, &self->camera_);
    });
  }
  ~Window() {
    mjr_freeContext(&context_); mjv_freeScene(&scene_);
    glfwDestroyWindow(w_); glfwTerminate();
  }
  bool open() const { return !glfwWindowShouldClose(w_); }
  void draw(double factor, bool paused) {
    glfwPollEvents();
    mjrRect view{0, 0, 0, 0};
    glfwGetFramebufferSize(w_, &view.width, &view.height);
    mjv_updateScene(cell_.model(), cell_.data(), &option_, nullptr, &camera_, mjCAT_ALL, &scene_);
    mjr_render(view, &scene_, &context_);
    const CellStats &s = cell_.stats();
    char left[300], right[300];
    const std::string bins = cell_.exchanging() ? "\n" + cell_.binFill() : "";
    std::snprintf(left, sizeof left, "Time\nBelt\nSorted right\nWrong bin\nRejected\nItems/min\nPer arm A B C D\nReal-time factor%s", cell_.exchanging() ? "\nBins R B G Y (back | front)\nBins exchanged" : "");
    std::snprintf(right, sizeof right, "%.1f s%s\n%.2f m/s\n%d\n%d\n%d\n%.1f\n%d %d %d %d\n%.2f", cell_.time(), paused ? " (paused)" : "", cell_.beltSpeed(),
                  s.sorted, s.wrong, s.rejected, 60 * s.sorted / std::max(1.0, cell_.time()), s.per_arm[0], s.per_arm[1], s.per_arm[2], s.per_arm[3], factor);
    if (cell_.exchanging()) std::snprintf(right + std::strlen(right), sizeof right - std::strlen(right), "%s\n%d", bins.c_str(), s.bins_exchanged);
    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, view, left, right, &context_);
    mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, view, "Space: pause   1-4: take arm A-D out of / back into service   mouse: camera   Esc: quit", nullptr, &context_);
    glfwSwapBuffers(w_);
  }

 private:
  Cell &cell_;
  std::function<void()> pause_;
  GLFWwindow *w_ = nullptr;
  mjvCamera camera_; mjvOption option_; mjvScene scene_; mjrContext context_;
  double x_ = 0, y_ = 0;
  std::array<bool, 4> out_{};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    auto node = std::make_shared<rclcpp::Node>("four_arm_sorting");
    CellOptions o;
    o.scene = node->declare_parameter<std::string>("scene_path", "");
    o.belt_speed = node->declare_parameter("belt_speed", 0.15);
    o.spawn_period = node->declare_parameter("spawn_period_s", 1.5);
    o.seed = static_cast<unsigned>(node->declare_parameter("seed", 7));
    o.record = node->declare_parameter<std::string>("record_directory", "");
    o.bin_exchange = node->declare_parameter("bin_exchange", true);
    if (o.bin_exchange) o.bin_capacity = static_cast<int>(node->declare_parameter("bin_capacity", 6));
    if (o.bin_exchange && (o.bin_capacity < 2 || o.bin_capacity > 6)) throw std::runtime_error("bin_capacity must be 2..6");
    const bool headless = node->declare_parameter("headless", false);
    const double run_seconds = node->declare_parameter("run_seconds", 0.0);
    if (o.belt_speed < 0 || o.belt_speed > 0.3 || o.spawn_period < 0.5) throw std::runtime_error("belt_speed must be 0..0.3 m/s and spawn_period_s at least 0.5");
    Cell cell(o);
    bool paused = false;

    const auto clock = node->create_publisher<rosgraph_msgs::msg::Clock>("clock", 10);
    const auto joints = node->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    const auto status = node->create_publisher<std_msgs::msg::String>("conveyor/status", 10);
    using Trigger = std_srvs::srv::Trigger;
    auto belt = [&](bool on) {
      return [&cell, on](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) { cell.run(on); r->success = true; r->message = on ? "belt running" : "belt stopped"; };
    };
    const auto start = node->create_service<Trigger>("conveyor/start", belt(true));
    const auto stop = node->create_service<Trigger>("conveyor/stop", belt(false));
    const auto params = node->add_on_set_parameters_callback([&](const std::vector<rclcpp::Parameter> &ps) {
      rcl_interfaces::msg::SetParametersResult r;
      r.successful = true;
      for (const auto &p : ps) {
        const bool speed = p.get_name() == "belt_speed", period = p.get_name() == "spawn_period_s";
        if (speed && (p.as_double() < 0 || p.as_double() > 0.3)) { r.successful = false; r.reason = "belt_speed must be 0..0.3 m/s"; return r; }
        if (period && p.as_double() < 0.5) { r.successful = false; r.reason = "spawn_period_s must be at least 0.5"; return r; }
      }
      for (const auto &p : ps) {
        if (p.get_name() == "belt_speed") cell.beltSpeed(p.as_double());
        if (p.get_name() == "spawn_period_s") cell.spawnPeriod(p.as_double());
      }
      return r;
    });
    sensor_msgs::msg::JointState js;
    std::vector<int> qa, va;
    const mjModel *m = cell.model();
    for (int j = 0; j < m->njnt; ++j)
      if (m->jnt_type[j] == mjJNT_HINGE) { js.name.push_back(mj_id2name(m, mjOBJ_JOINT, j)); qa.push_back(m->jnt_qposadr[j]); va.push_back(m->jnt_dofadr[j]); }
    js.position.resize(qa.size()); js.velocity.resize(qa.size());

    std::unique_ptr<Window> window;
    if (!headless) window = std::make_unique<Window>(cell, [&] { paused = !paused; });
    using Clock = std::chrono::steady_clock;
    const auto begin = Clock::now();
    auto previous = begin, rate_at = begin;
    double debt = 0, rate_sim = 0, factor = 1, next_status = 0, next_joints = 0;
    while (rclcpp::ok() && (!window || window->open()) && (run_seconds <= 0 || cell.time() < run_seconds)) {
      rclcpp::spin_some(node);
      const auto now = Clock::now();
      // Simulate what the wall clock has advanced; after a hiccup catch up by at most 0.1 s.
      if (!paused) debt = std::min(0.1, debt + std::chrono::duration<double>(now - previous).count());
      previous = now;
      while (debt >= m->opt.timestep) {
        cell.step();
        debt -= m->opt.timestep;
        if (cell.time() >= next_joints) {
          next_joints = cell.time() + 0.02;
          rosgraph_msgs::msg::Clock c;
          c.clock = rclcpp::Time(static_cast<int64_t>(cell.time() * 1e9));
          clock->publish(c);
          js.header.stamp = c.clock;
          for (size_t i = 0; i < qa.size(); ++i) { js.position[i] = cell.data()->qpos[qa[i]]; js.velocity[i] = cell.data()->qvel[va[i]]; }
          joints->publish(js);
        }
        if (cell.time() >= next_status) {
          next_status = cell.time() + 0.1;
          std_msgs::msg::String s;
          s.data = cell.statusJson();
          status->publish(s);
        }
      }
      const double wall = std::chrono::duration<double>(now - rate_at).count();
      if (wall > 1) { factor = (cell.time() - rate_sim) / wall; rate_sim = cell.time(); rate_at = now; }
      if (window) window->draw(factor, paused);
      else std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const std::string summary = cell.summaryJson(std::chrono::duration<double>(Clock::now() - begin).count());
    std::fputs(summary.c_str(), stdout);
    if (!o.record.empty()) std::ofstream(o.record + "/summary.json") << summary;
  } catch (const std::exception &e) {
    std::fprintf(stderr, "sorting_node: %s\n", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
