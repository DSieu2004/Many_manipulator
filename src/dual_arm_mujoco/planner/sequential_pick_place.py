#!/usr/bin/env python3
"""cuRoboV2 planner and sequential task coordinator; physics stays in C++."""

import json
from pathlib import Path
import sys
import time
import traceback

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState as RosJointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint
import torch

import curobo
from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
from curobo.scene import Scene
from curobo.types import GoalToolPose, JointState, Pose

from scene_model import SceneModel, HOME, arm_names, active_waypoints
from evaluation import write_evaluation


class SequentialPickPlace(Node):
    def __init__(self):
        super().__init__("sequential_pick_place")
        share = Path(get_package_share_directory("dual_arm_mujoco"))
        self.report_path = Path(self.declare_parameter("report_path", "/tmp/dual_arm_pick_place_report.json").value)
        scene = Path(self.declare_parameter("scene_path", str(share / "models/scene.xml")).value)
        self.selected_arm = self.declare_parameter("arm", "both").value
        self.task_limit = self.declare_parameter("task_limit", 0).value
        task_path = self.declare_parameter("task_path", str(share / "models/pick_place_tasks.json")).value
        self.scene = SceneModel(scene, self.report_path.parent / "generated_robot")
        self.tasks = [t for t in self.scene.tasks(task_path) if self.selected_arm in ("both", t[0])]
        if self.task_limit > 0:
            self.tasks = self.tasks[:self.task_limit]
        self.run_started = time.monotonic()
        self.active_box = None
        self.feedback_rows = []
        self.joints = {}
        self.objects = {}
        self.status = None
        self.planner = None
        self.side = None
        self.held_object = None
        self.goal_quaternion = None
        self.report = {"success": False, "planner": "cuRoboV2", "curobo_version": curobo.__version__,
                       "requested_arm": self.selected_arm, "started_at_unix": time.time(),
                       "phases": [], "events": [], "objects": {},
                       "tasks": [{"arm": a, "object": b, "destination": p} for a, b, p in self.tasks],
                       "physics_grasp": "contact_and_friction; no weld or teleport"}
        self.save_report()
        self.create_subscription(RosJointState, "joint_states", self.on_joints, 10)
        self.create_subscription(String, "simulation_status", lambda msg: setattr(self, "status", msg.data), 10)
        self.object_subscriptions = [
            self.create_subscription(PoseStamped, name + "/pose", lambda msg, key=name: self.on_object(key, msg), 10)
            for name in self.scene.object_names]
        self.arm_clients = {side: ActionClient(self, FollowJointTrajectory, side + "_arm_controller/follow_joint_trajectory")
                            for side in ("left", "right")}
        self.grip_clients = {side: ActionClient(self, GripperCommand, side + "_gripper_controller/gripper_cmd")
                             for side in ("left", "right")}

    def on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    def on_object(self, name, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.objects[name] = [p.x, p.y, p.z, q.w, q.x, q.y, q.z]

    def elapsed(self):
        return time.monotonic() - self.run_started

    def on_feedback(self, message, context):
        feedback = message.feedback
        side, box, phase = context
        order = [feedback.joint_names.index(name) for name in arm_names(side)]
        actual = [feedback.actual.positions[i] for i in order]
        self.scene.set_joints(dict(zip(arm_names(side), actual)))
        tcp, _ = self.scene.tcp(side)
        row = {"arm": side, "object": box, "phase": phase,
               "sim_time_s": feedback.header.stamp.sec + feedback.header.stamp.nanosec * 1e-9,
               "wall_time_s": self.elapsed(),
               "trajectory_time_s": feedback.actual.time_from_start.sec + feedback.actual.time_from_start.nanosec * 1e-9,
               "tcp_x_m": float(tcp[0]), "tcp_y_m": float(tcp[1]), "tcp_z_m": float(tcp[2])}
        for j, i in enumerate(order, 1):
            row[f"desired_q{j}_rad"] = feedback.desired.positions[i]
            row[f"actual_q{j}_rad"] = feedback.actual.positions[i]
            row[f"velocity_q{j}_rad_s"] = feedback.actual.velocities[i]
            row[f"torque_q{j}_Nm"] = feedback.actual.effort[i]
        self.feedback_rows.append(row)

    def finish_evaluation(self):
        self.report["run_wall_seconds"] = self.elapsed()
        self.report["final_objects"] = self.objects.copy()
        for name, obj in self.report["objects"].items():
            if name in self.objects:
                final = np.asarray(self.objects[name][:3])
                obj.update(final=final.tolist(), xy_error_m=float(np.linalg.norm(final[:2] - np.asarray(obj["destination"][:2]))))
        write_evaluation(self.report, self.feedback_rows, self.report_path.parent)
        self.save_report()

    def pump(self, duration=0.1):
        until = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.status and self.status.startswith("fault:"):
                raise RuntimeError(self.status)

    def wait_future(self, future, timeout):
        until = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < until:
            self.pump(0.02)
        if not future.done():
            raise TimeoutError("ROS action timed out")
        return future.result()

    def save_report(self):
        self.report_path.parent.mkdir(parents=True, exist_ok=True)
        self.report_path.write_text(json.dumps(self.report, indent=2) + "\n")

    def synchronize_scene(self):
        self.pump()
        self.scene.set_joints(self.joints)
        for name, pose in self.objects.items():
            self.scene.set_object(name, pose)

    def start(self):
        if not torch.cuda.is_available():
            raise RuntimeError("cuRobo requires CUDA; no CPU fallback is used")
        self.report["gpu"] = torch.cuda.get_device_name(0)
        self.report["torch"] = torch.__version__
        self.get_logger().info(f"cuRobo {curobo.__version__}, GPU: {self.report['gpu']}")
        until = time.monotonic() + 30
        required = arm_names("left") + arm_names("right")
        while (not all(n in self.joints for n in required) or
               any(n not in self.objects for n in self.scene.object_names) or self.status is None):
            self.pump()
            if time.monotonic() > until:
                raise TimeoutError("Simulator state not received within 30 seconds")
        for client in list(self.arm_clients.values()) + list(self.grip_clients.values()):
            if not client.wait_for_server(timeout_sec=10):
                raise RuntimeError("Simulator action server unavailable")
        for side, cube, destination in self.tasks:
            self.run_task(side, cube, destination)
        # Recheck every placed object after all subsequent robot motions.
        self.synchronize_scene()
        for _, cube, destination in self.tasks:
            final = np.asarray(self.objects[cube][:3])
            error = float(np.linalg.norm(final[:2] - np.asarray(destination[:2])))
            self.report["objects"][cube].update(final=final.tolist(), xy_error_m=error)
            if error > 0.025 or abs(final[2] - 0.83) > 0.02:
                self.report["objects"][cube]["success"] = False
                raise RuntimeError(f"Previously placed object moved outside tolerance: {cube}")
        self.report["success"] = True
        self.report["final_objects"] = self.objects.copy()
        self.save_report()
        self.get_logger().info(f"SEQUENTIAL PICK AND PLACE SUCCEEDED. Report: {self.report_path}")

    def initialize_planner(self, side):
        if self.planner is not None:
            self.planner.destroy()
            self.planner = None
            torch.cuda.empty_cache()
        self.side = side
        self.synchronize_scene()
        config = MotionPlannerCfg.create(
            robot=self.scene.robot_config(side, self.joints),
            scene_model=self.scene.world_config(self.objects),
            collision_cache={"cuboid": 32}, num_ik_seeds=24, num_trajopt_seeds=4,
            position_tolerance=0.002, orientation_tolerance=0.02,
            use_cuda_graph=False, optimizer_collision_activation_distance=0.005,
        )
        self.planner = MotionPlanner(config)
        self.scene.set_joints(dict(zip(arm_names("left") + arm_names("right"), HOME * 2)))
        _, self.goal_quaternion = self.scene.tcp(side)
        self.synchronize_scene()
        self.verify_fk()

    def current_state(self):
        return JointState.from_position(
            torch.tensor([[self.joints[n] for n in self.planner.joint_names]], device="cuda", dtype=torch.float32),
            joint_names=self.planner.joint_names)

    def verify_fk(self):
        state = self.current_state()
        result = self.planner.compute_kinematics(state)
        pose = result.tool_poses.get_link_pose(f"{self.side}_tcp")
        self.scene.set_joints(self.joints)
        expected_position, expected_quat = self.scene.tcp(self.side)
        error = np.linalg.norm(pose.position.detach().cpu().numpy().reshape(3) - expected_position)
        quaternion = pose.quaternion.detach().cpu().numpy().reshape(4)
        dot = abs(float(np.dot(quaternion, expected_quat)))
        self.get_logger().info(f"{self.side}: cuRobo/MuJoCo TCP agreement {error * 1000:.4f} mm, quaternion dot={dot:.8f}")
        if error > 1e-4 or dot < 0.99999:
            raise RuntimeError("cuRobo/MuJoCo kinematic models disagree")
        self.report.setdefault("fk_checks", {})[self.side] = {"position_error_m": float(error), "quaternion_dot": dot}

    def gripper(self, opening):
        started = self.elapsed()
        goal = GripperCommand.Goal()
        goal.command.position = opening
        goal.command.max_effort = 0.0  # Use the fixed upstream actuator force limits.
        handle = self.wait_future(self.grip_clients[self.side].send_goal_async(goal), 10)
        if not handle.accepted:
            raise RuntimeError("Gripper goal rejected")
        result = self.wait_future(handle.get_result_async(), 15)
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError("Gripper action failed")
        self.pump(0.3)
        self.report["events"].append({"arm": self.side, "object": self.active_box, "kind": "gripper",
                                      "phase": "open" if opening > 0 else "close", "start_s": started, "end_s": self.elapsed()})

    def move(self, phase, xyz=None, home=False, exclude=None, carrying=False):
        self.synchronize_scene()
        self.planner.update_world(Scene.create(self.scene.world_config(self.objects, exclude)))
        # A conservative payload sphere is enabled during the elevated transfer.
        # Final approach/departure is checked against the actual cube in MuJoCo.
        if carrying and phase == "transfer":
            # v0.8.0's planner.attachment_manager property points at a missing wrapper
            # attribute; SolverCore owns the actual manager (no upstream edits needed).
            self.planner.trajopt_solver.core.attachment_manager.update(
                torch.tensor([[0, 0, 0, 0.055]], device="cuda", dtype=torch.float32),
                self.current_state(), link_name=f"{self.side}_tcp")
        else:
            self.planner.trajopt_solver.core.attachment_manager.detach(link_name=f"{self.side}_tcp")
        self.get_logger().info(f"{self.side}: planning {phase}")
        start = self.current_state()
        phase_started = self.elapsed()
        begin = time.monotonic()
        if home:
            target = JointState.from_position(
                torch.tensor([[HOME[arm_names(self.side).index(n)] for n in self.planner.joint_names]],
                             device="cuda", dtype=torch.float32), joint_names=self.planner.joint_names)
            result = self.planner.plan_cspace(target, start, max_attempts=5)
        else:
            pose = Pose(position=torch.tensor([xyz], device="cuda", dtype=torch.float32),
                        quaternion=torch.tensor([self.goal_quaternion], device="cuda", dtype=torch.float32))
            goal = GoalToolPose.from_poses({f"{self.side}_tcp": pose})
            result = self.planner.plan_pose(goal, start, max_attempts=5)
        elapsed = time.monotonic() - begin
        self.report["events"].append({"arm": self.side, "object": self.active_box, "kind": "planning",
                                      "phase": phase, "start_s": phase_started, "end_s": self.elapsed()})
        if result is None or not bool(result.success.any().item()):
            raise RuntimeError(f"cuRobo failed to plan {self.side}/{phase}")
        positions = active_waypoints(result.get_interpolated_plan(), self.planner.joint_names)
        positions = np.vstack([start.position.detach().cpu().numpy().reshape(1, 6), positions])
        dt = float(self.planner.trajopt_solver.config.interpolation_dt)
        speed = float(np.max(np.abs(np.diff(positions, axis=0))) / dt)
        dt *= max(1.0, speed / 0.55)  # Conservative demo speed; preserves the geometric path.
        check = self.scene.validate_path(self.side, self.planner.joint_names, positions,
                                         self.joints, self.objects, target=exclude, carrying=carrying)
        self.get_logger().info(f"{self.side}: {phase} planned in {elapsed:.2f}s, {len(positions)} points, checked {check['samples']} samples")
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(self.planner.joint_names)
        for i, point in enumerate(positions):
            msg = JointTrajectoryPoint()
            msg.positions = point.astype(float).tolist()
            nanoseconds = int(round(i * dt * 1e9))
            msg.time_from_start = Duration(sec=nanoseconds // 1_000_000_000, nanosec=nanoseconds % 1_000_000_000)
            goal.trajectory.points.append(msg)
        execution_started = self.elapsed()
        context = (self.side, self.active_box, phase)
        handle = self.wait_future(self.arm_clients[self.side].send_goal_async(
            goal, feedback_callback=lambda message, ctx=context: self.on_feedback(message, ctx)), 10)
        if not handle.accepted:
            raise RuntimeError(f"Trajectory rejected: {self.side}/{phase}")
        response = self.wait_future(handle.get_result_async(), len(positions) * dt + 20)
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
            raise RuntimeError(f"Trajectory execution failed: {response.result.error_string}")
        execution_ended = self.elapsed()
        self.report["events"].append({"arm": self.side, "object": self.active_box, "kind": "motion",
                                      "phase": phase, "start_s": execution_started, "end_s": execution_ended})
        self.synchronize_scene()
        final = np.array([self.joints[n] for n in self.planner.joint_names])
        error = float(np.max(np.abs(final - positions[-1])))
        self.report["phases"].append({"arm": self.side, "object": self.active_box, "phase": phase, "planning_seconds": elapsed,
                                      "execution_wall_seconds": execution_ended - execution_started,
                                      "trajectory_seconds": (len(positions) - 1) * dt, "points": len(positions),
                                      "max_final_joint_error_rad": error, **check})
        self.save_report()

    def run_task(self, side, cube, destination):
        started = self.elapsed()
        self.active_box = cube
        self.report["objects"][cube] = {"arm": side, "destination": destination, "success": False,
                                        "start_wall_s": started}
        self.get_logger().info(f"Starting {side}: {cube} -> {destination}")
        setup_started = time.monotonic()
        self.initialize_planner(side)
        self.report["objects"][cube]["planner_setup_seconds"] = time.monotonic() - setup_started
        self.gripper(0.085)
        self.synchronize_scene()
        pickup = np.array(self.objects[cube][:3])
        self.report["objects"][cube]["initial"] = pickup.tolist()
        pregrasp = pickup + [0, 0, 0.18]
        self.move("pregrasp", pregrasp.tolist())
        self.move("descend", (pickup + [0, 0, 0.003]).tolist(), exclude=cube)
        self.gripper(0.0)
        self.move("lift", (pickup + [0, 0, 0.20]).tolist(), exclude=cube, carrying=True)
        self.pump(0.3)
        lifted = self.objects[cube][:3]
        if lifted[2] < pickup[2] + 0.10:
            raise RuntimeError(f"Physical grasp failed: {cube} was not lifted (z={lifted[2]:.3f})")
        self.report["objects"][cube]["lifted"] = list(lifted)
        transfer = np.array(destination) + [0, 0, 0.20]
        self.move("transfer", transfer.tolist(), exclude=cube, carrying=True)
        self.move("place", (np.array(destination) + [0, 0, 0.004]).tolist(), exclude=cube, carrying=True)
        self.gripper(0.085)
        self.move("retreat", transfer.tolist(), exclude=cube)
        self.move("home", home=True)
        self.pump(0.7)
        final = np.asarray(self.objects[cube][:3])
        error = float(np.linalg.norm(final[:2] - np.asarray(destination[:2])))
        self.report["objects"][cube].update(final=final.tolist(), xy_error_m=error)
        if error > 0.025 or abs(final[2] - 0.83) > 0.02:
            raise RuntimeError(f"Placement check failed for {cube}: position={final}, xy_error={error:.4f}")
        self.report["objects"][cube].update(success=True, end_wall_s=self.elapsed(), cycle_wall_seconds=self.elapsed() - started)
        self.save_report()
        self.get_logger().info(f"{side}: {cube} placed, XY error {error * 1000:.1f} mm; returning control to coordinator")


def main():
    rclpy.init()
    node = None
    code = 0
    try:
        node = SequentialPickPlace()
        node.start()
    except Exception as exc:
        traceback.print_exc()
        code = 1
        if node:
            node.report["error"] = str(exc)
            node.save_report()
    finally:
        if node:
            try:
                node.finish_evaluation()
            except Exception as exc:
                traceback.print_exc()
                node.report["evaluation_error"] = str(exc)
                node.save_report()
                code = 1
            if node.planner is not None:
                node.planner.destroy()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
