#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <mujoco/mujoco.h>
#include <GLFW/glfw3.h>
#include <png.h>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include "arm_layout.hpp"
#include "simulation_control.hpp"
#include "signal_recorder.hpp"
#include "assembly_control.hpp"
#include "conveyor_control.hpp"

class Viewer : public rclcpp::Node {
 public:
  Viewer() : Node("dual_arm_mujoco") {
    const auto scene = declare_parameter<std::string>("scene_path",
      ament_index_cpp::get_package_share_directory("dual_arm_mujoco") + "/models/scene.xml");
    paused_ = declare_parameter("paused", true);
    headless_ = declare_parameter("headless", false);
    tile_window_ = declare_parameter("tile_window", false);
    require_nvidia_ = declare_parameter("require_nvidia", true);
    steps_ = declare_parameter("steps", 5000);
    quit_after_ = declare_parameter("quit_after_seconds", 0.0);
    snapshot_path_ = declare_parameter<std::string>("snapshot_path", "");
    if (steps_ < 1 || quit_after_ < 0) throw std::runtime_error("steps must be positive; quit_after_seconds must be nonnegative");
    char error[2048]{};
    model_.reset(mj_loadXML(scene.c_str(), nullptr, error, sizeof(error)));
    if (!model_) throw std::runtime_error(std::string("Cannot load scene: ") + error);
    data_.reset(mj_makeData(model_.get()));
    if (!data_) throw std::runtime_error("mj_makeData failed");
    joints_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    clock_ = create_publisher<rosgraph_msgs::msg::Clock>("clock", 10);
    reset();
    if (declare_parameter("control_enabled", false))
      control_ = std::make_unique<SimulationControl>(*this, model_.get(), data_.get());
    if (declare_parameter("assembly_enabled", false)) {
      if (!control_) throw std::runtime_error("Assembly requires control_enabled");
      assembly_ = std::make_unique<AssemblyControl>(*this, model_.get(), data_.get(), [this](int side) { return control_->side_busy(side); });
    }
    const auto recording = declare_parameter<std::string>("record_directory", "");
    if (!recording.empty()) {
      recorder_ = std::make_unique<SignalRecorder>(recording, model_.get());
      phase_sub_ = create_subscription<std_msgs::msg::String>("control_phase", 10,
        [this](std_msgs::msg::String::ConstSharedPtr msg) { recorder_->phase(msg->data); });
      stop_recording_ = create_service<std_srvs::srv::Trigger>("stop_recording",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          if ((control_ && control_->busy()) || (assembly_ && assembly_->active())) { response->message = "A control action is still active"; return; }
          mj_forward(model_.get(), data_.get());
          recorder_->phase("complete"); recorder_->write(data_.get(), control_.get()); recorder_->finish();
          response->success = true; response->message = "Recording flushed and closed";
        });
    }
    // Cells with a "belt_slide" joint get the endless belt and item feeder.
    if (mj_name2id(model_.get(), mjOBJ_JOINT, "belt_slide") >= 0)
      conveyor_ = std::make_unique<ConveyorControl>(*this, model_.get(), data_.get());
    RCLCPP_INFO_STREAM(get_logger(), "MuJoCo " << mj_versionString() << " | nq=" << model_->nq
      << " nv=" << model_->nv << " actuators=" << model_->nu << " | " << title());
  }

  ~Viewer() override {
    if (conveyor_) conveyor_->finish();
    if (window_) {
      mjr_freeContext(&context_);
      mjv_freeScene(&scene_);
      glfwDestroyWindow(window_);
    }
    if (glfw_initialized_) glfwTerminate();
  }

  void run() {
    if (headless_) {
      report();
      const auto started = std::chrono::steady_clock::now();
      auto next_step = started;
      for (int i = 0; (control_ || i < steps_) && rclcpp::ok(); ++i) {
        if (!control_ || !paused_) step();
        if (i % 10 == 0) { publish(); rclcpp::spin_some(shared_from_this()); }
        if (control_) {
          next_step += std::chrono::microseconds(2000);
          if (next_step < std::chrono::steady_clock::now()) next_step = std::chrono::steady_clock::now();
          std::this_thread::sleep_until(next_step);
          if (quit_after_ > 0 && std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count() >= quit_after_) break;
        }
      }
      publish();
      report();
      return;
    }
    open_window();
    report();
    const auto start = std::chrono::steady_clock::now();
    auto next_frame = start;
    bool snapshot_saved = false;
    while (rclcpp::ok() && !glfwWindowShouldClose(window_)) {
      glfwPollEvents();
      rclcpp::spin_some(shared_from_this());
      // Carry fractional steps between frames to preserve a 60 Hz simulation budget.
      if (!paused_) {
        step_budget_ += 1.0 / 60.0;
        while (step_budget_ >= model_->opt.timestep) {
          step();
          step_budget_ -= model_->opt.timestep;
        }
      }
      publish();
      mjrRect viewport{0, 0, 0, 0};
      glfwGetFramebufferSize(window_, &viewport.width, &viewport.height);
      if (viewport.width > 0 && viewport.height > 0) {
        mjv_updateScene(model_.get(), data_.get(), &option_, nullptr, &camera_, mjCAT_ALL, &scene_);
        mjr_render(viewport, &scene_, &context_);
        const std::string status = std::string(paused_ ? "PAUSED" : "RUNNING") +
          " | " + title() + " | MuJoCo OpenGL";
        mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, status.c_str(), nullptr, &context_);
        mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, viewport,
          "Space: pause/run   R: reset   Esc: close\nMouse: rotate | Right drag: move | Wheel: zoom", nullptr, &context_);
        if (!snapshot_saved && !snapshot_path_.empty()) {
          save_snapshot(viewport);
          snapshot_saved = true;
        }
        glfwSwapBuffers(window_);
      }
      if (quit_after_ > 0 && std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() >= quit_after_) break;
      next_frame += std::chrono::microseconds(16667);
      if (next_frame < std::chrono::steady_clock::now()) next_frame = std::chrono::steady_clock::now();
      std::this_thread::sleep_until(next_frame);
    }
    report();
  }

 private:
  void reset() {
    if (recorder_) return;  // A recorded experiment cannot rewind its simulation clock.
    if (control_ && control_->busy()) return;
    mj_resetData(model_.get(), data_.get());
    step_budget_ = 0;
    const std::array<double, 6> home{{0.0, -2.0, 2.6, -2.17079632679, -1.57079632679, 0.0}};
    const auto &names = arm_joint_suffixes();
    for (const std::string &arm : arm_prefixes(model_.get())) {
      const std::string prefix = arm + "_";
      for (size_t i = 0; i < names.size(); ++i) {
        const auto actuator_name = prefix + names[i];
        const auto joint_name = actuator_name + "_joint";
        const int joint = mj_name2id(model_.get(), mjOBJ_JOINT, joint_name.c_str());
        const int actuator = mj_name2id(model_.get(), mjOBJ_ACTUATOR, actuator_name.c_str());
        if (joint < 0 || actuator < 0) throw std::runtime_error("Missing joint/actuator: " + joint_name);
        data_->qpos[model_->jnt_qposadr[joint]] = home[i];
        data_->ctrl[actuator] = home[i];
      }
    }
    mj_forward(model_.get(), data_.get());
    if (conveyor_) conveyor_->reset();
  }

  void step() {
    if (control_) control_->update();
    if (assembly_) assembly_->update();
    if (conveyor_) conveyor_->update();
    if (recorder_ && recorder_->active()) {
      if(control_ && control_->uses_smc()) {
        // SMC has already refreshed position/velocity dynamics at this state.
        mj_fwdActuation(model_.get(),data_.get());
        mj_fwdAcceleration(model_.get(),data_.get());
        mj_fwdConstraint(model_.get(),data_.get());
      } else mj_forward(model_.get(), data_.get());
      recorder_->write(data_.get(), control_.get());
    }
    const double before = data_->time;
    mj_step(model_.get(), data_.get());
    if (control_) {
      control_->monitor();
      if (control_->faulted()) { paused_ = true; throw std::runtime_error("Control collision monitor stopped simulation"); }
    }
    if (data_->time <= before) throw std::runtime_error("MuJoCo reset time: unstable simulation");
    for (int i = 0; i < model_->nq; ++i)
      if (!std::isfinite(data_->qpos[i])) throw std::runtime_error("Non-finite simulation state");
    for (int i : {mjWARN_BADQPOS, mjWARN_BADQVEL, mjWARN_BADQACC, mjWARN_BADCTRL})
      if (data_->warning[i].number) throw std::runtime_error("MuJoCo reported an unstable state/control");
  }

  void publish() {
    const auto stamp = rclcpp::Time(static_cast<int64_t>(data_->time * 1e9));
    rosgraph_msgs::msg::Clock clock;
    clock.clock = stamp;
    clock_->publish(clock);
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = stamp;
    for (int j = 0; j < model_->njnt; ++j) {
      if (model_->jnt_type[j] != mjJNT_HINGE && model_->jnt_type[j] != mjJNT_SLIDE) continue;
      const char *name = mj_id2name(model_.get(), mjOBJ_JOINT, j);
      if (!name) continue;
      msg.name.emplace_back(name);
      msg.position.push_back(data_->qpos[model_->jnt_qposadr[j]]);
      msg.velocity.push_back(data_->qvel[model_->jnt_dofadr[j]]);
      msg.effort.push_back(data_->qfrc_actuator[model_->jnt_dofadr[j]]);
    }
    joints_->publish(msg);
    if (control_) control_->publish();
    if (assembly_) assembly_->publish();
    if (conveyor_) conveyor_->publish();
  }

  void report() {
    mj_forward(model_.get(), data_.get());
    int penetrations = 0;
    double deepest = 0;
    for (int i = 0; i < data_->ncon; ++i) {
      if (data_->contact[i].dist < -0.001) ++penetrations;
      deepest = std::min(deepest, data_->contact[i].dist);
    }
    RCLCPP_INFO(get_logger(), "Scene state: t=%.3f s contacts=%d penetrations>1mm=%d deepest=%.6f m",
      data_->time, data_->ncon, penetrations, deepest);
    // Include every arm and its gripper; ignore non-colliding visual meshes.
    const auto arms = arm_prefixes(model_.get());
    std::vector<std::vector<int>> geoms(arms.size());
    for (int g = 0; g < model_->ngeom; ++g) {
      if (!model_->geom_contype[g] && !model_->geom_conaffinity[g]) continue;
      const int arm = arm_of(arms, mj_id2name(model_.get(), mjOBJ_BODY, model_->geom_bodyid[g]));
      if (arm >= 0) geoms[arm].push_back(g);
    }
    for (size_t i = 0; i < arms.size(); ++i)
      if (geoms[i].empty()) throw std::runtime_error("Cannot find collision geometry for arm " + arms[i]);
    double clearance = 10.0;
    for (size_t i = 0; i < arms.size(); ++i)
      for (size_t k = i + 1; k < arms.size(); ++k) {
        double pair = 10.0;
        for (int a : geoms[i])
          for (int b : geoms[k])
            pair = std::min(pair, mj_geomDistance(model_.get(), data_.get(), a, b, 10.0, nullptr));
        clearance = std::min(clearance, pair);
        RCLCPP_INFO(get_logger(), "Minimum %s/%s collision-geometry clearance: %.4f m (current pose)", arms[i].c_str(), arms[k].c_str(), pair);
      }
    for (const auto &arm : arms) {
      const std::string name = arm + "_gripper_pinch";
      const int site = mj_name2id(model_.get(), mjOBJ_SITE, name.c_str());
      if (site < 0) throw std::runtime_error("Missing gripper site: " + name);
      const auto *p = data_->site_xpos + 3 * site;
      RCLCPP_INFO(get_logger(), "%s: [%.3f, %.3f, %.3f] m", name.c_str(), p[0], p[1], p[2]);
    }
    if (headless_ && penetrations > 0) throw std::runtime_error("Scene validation failed: penetration exceeds 1 mm");
    if (headless_ && clearance <= 0) throw std::runtime_error("Scene validation failed: arms are touching or intersecting");
  }

  void open_window() {
    glfwSetErrorCallback([](int, const char *error) { std::cerr << "GLFW: " << error << '\n'; });
    if (!glfwInit()) throw std::runtime_error("GLFW initialization failed; check DISPLAY or use headless:=true");
    glfw_initialized_ = true;
    const auto *mode = glfwGetVideoMode(glfwGetPrimaryMonitor());
    const int width = tile_window_ && mode ? mode->width/2-16 : 1440;
    const int height = tile_window_ && mode ? std::min(1000, mode->height-100) : 1000;
    window_ = glfwCreateWindow(width, height, ("ROS 2 | " + title() + " | MuJoCo").c_str(), nullptr, nullptr);
    if (!window_) throw std::runtime_error("Cannot create OpenGL window");
    if (tile_window_) glfwSetWindowPos(window_, 0, 40);
    glfwMakeContextCurrent(window_);
    glfwSwapInterval(1);
    const auto *renderer = reinterpret_cast<const char *>(glGetString(GL_RENDERER));
    const auto *vendor = reinterpret_cast<const char *>(glGetString(GL_VENDOR));
    RCLCPP_INFO(get_logger(), "OpenGL vendor: %s | renderer: %s", vendor ? vendor : "unknown", renderer ? renderer : "unknown");
    if (require_nvidia_ && (!vendor || !std::strstr(vendor, "NVIDIA")))
      throw std::runtime_error("NVIDIA renderer required. Use scripts/dual_arm/preview.sh or set NVIDIA PRIME variables.");
    mjv_defaultCamera(&camera_);
    mjv_defaultOption(&option_);
    mjv_defaultScene(&scene_);
    mjr_defaultContext(&context_);
    // Collision meshes are hidden; the original detailed visual meshes are shown.
    option_.geomgroup[3] = 0;
    camera_.lookat[0] = 0; camera_.lookat[1] = 0; camera_.lookat[2] = 1.0;
    camera_.distance = 4.5;
    camera_.azimuth = model_->vis.global.azimuth;
    camera_.elevation = model_->vis.global.elevation;
    mjv_makeScene(model_.get(), &scene_, 4000);
    mjr_makeContext(model_.get(), &context_, mjFONTSCALE_150);
    glfwSetWindowUserPointer(window_, this);
    glfwSetKeyCallback(window_, [](GLFWwindow *w, int key, int, int action, int) {
      if (action != GLFW_PRESS) return;
      auto *self = static_cast<Viewer *>(glfwGetWindowUserPointer(w));
      if (key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(w, 1);
      if (key == GLFW_KEY_SPACE) self->paused_ = !self->paused_;
      if (key == GLFW_KEY_R) self->reset();
    });
    glfwSetCursorPosCallback(window_, [](GLFWwindow *w, double x, double y) {
      auto *self = static_cast<Viewer *>(glfwGetWindowUserPointer(w));
      const double dx = x - self->mouse_x_, dy = y - self->mouse_y_;
      self->mouse_x_ = x; self->mouse_y_ = y;
      const bool left = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
      const bool right = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
      const bool middle = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
      if (!left && !right && !middle) return;
      int width, height; glfwGetWindowSize(w, &width, &height);
      if (height <= 0) return;
      const bool shift = glfwGetKey(w, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || glfwGetKey(w, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
      const int action = right ? (shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V) :
        (left ? (shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V) : mjMOUSE_ZOOM);
      mjv_moveCamera(self->model_.get(), action, dx / height, dy / height, &self->camera_);
    });
    glfwSetScrollCallback(window_, [](GLFWwindow *w, double, double offset) {
      auto *self = static_cast<Viewer *>(glfwGetWindowUserPointer(w));
      mjv_moveCamera(self->model_.get(), mjMOUSE_ZOOM, 0, -0.05 * offset, &self->camera_);
    });
  }

  std::string title() const {
    const size_t n = arm_prefixes(model_.get()).size();
    return (n == 2 ? std::string("Dual") : std::to_string(n) + "x") + " UR10e + Robotiq 2F-85";
  }

  void save_snapshot(mjrRect viewport) {
    std::vector<unsigned char> pixels(3 * viewport.width * viewport.height);
    mjr_readPixels(pixels.data(), nullptr, viewport, &context_);
    const size_t stride = 3 * viewport.width;
    std::vector<unsigned char> flipped(pixels.size());
    for (int y = 0; y < viewport.height; ++y)
      std::copy_n(pixels.data() + (viewport.height - 1 - y) * stride, stride, flipped.data() + y * stride);
    png_image image{};
    image.version = PNG_IMAGE_VERSION;
    image.width = viewport.width; image.height = viewport.height; image.format = PNG_FORMAT_RGB;
    if (!png_image_write_to_file(&image, snapshot_path_.c_str(), 0, flipped.data(), 0, nullptr))
      throw std::runtime_error(std::string("Cannot save snapshot: ") + image.message);
    RCLCPP_INFO(get_logger(), "Snapshot saved: %s", snapshot_path_.c_str());
  }

  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  GLFWwindow *window_ = nullptr;
  mjvCamera camera_{};
  mjvOption option_{};
  mjvScene scene_{};
  mjrContext context_{};
  bool paused_ = true, headless_ = false, tile_window_ = false, require_nvidia_ = true, glfw_initialized_ = false;
  int steps_ = 5000;
  double quit_after_ = 0, mouse_x_ = 0, mouse_y_ = 0, step_budget_ = 0;
  std::string snapshot_path_;
  std::unique_ptr<SimulationControl> control_;
  std::unique_ptr<AssemblyControl> assembly_;
  std::unique_ptr<ConveyorControl> conveyor_;
  std::unique_ptr<SignalRecorder> recorder_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr phase_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_recording_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try { std::make_shared<Viewer>()->run(); }
  catch (const std::exception &e) { std::cerr << "MuJoCo viewer: " << e.what() << '\n'; result = 1; }
  rclcpp::shutdown();
  return result;
}
