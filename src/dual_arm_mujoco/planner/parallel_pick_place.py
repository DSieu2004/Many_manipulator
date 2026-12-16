#!/usr/bin/env python3
"""Coupled cuRobo 12-DOF planning, synchronized execution, continuous C++ recording."""
import json
from pathlib import Path
import sys
import time
import traceback

import numpy as np
import rclpy
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from std_msgs.msg import String
from std_srvs.srv import Trigger
import torch
from trajectory_msgs.msg import JointTrajectoryPoint

from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
from curobo.scene import Scene
from curobo.types import JointState, Pose, GoalToolPose
from sequential_pick_place import SequentialPickPlace
from scene_model import HOME, active_waypoints, arm_names
from plot_control_signals import plot_recording


class ParallelPickPlace(SequentialPickPlace):
    def __init__(self):
        super().__init__()
        self.motion_speed_scale = float(self.declare_parameter("motion_speed_scale", 1.0).value)
        self.use_cuda_graph = self.declare_parameter("use_cuda_graph", False).value
        self.gripper_settle_s = 0.3
        if not 0.5 <= self.motion_speed_scale <= 2.0:
            raise ValueError("motion_speed_scale must be in [0.5, 2.0]")
        count = self.declare_parameter("pair_limit", 0).value
        if len(self.tasks) % 2 or any(self.tasks[i][0] != "left" or self.tasks[i + 1][0] != "right"
                                     for i in range(0, len(self.tasks), 2)):
            raise ValueError("Parallel tasks must be ordered in left/right pairs")
        self.pairs = [self.tasks[i:i + 2] for i in range(0, len(self.tasks), 2)]
        if count > 0:
            self.pairs = self.pairs[:count]
        self.output = self.report_path.parent
        self.output.mkdir(parents=True, exist_ok=True)
        (self.output / "plans").mkdir(exist_ok=True)
        self.report.update(mode="coupled_parallel_12_dof", phases=[], events=[], pairs=[], objects={},
                           tasks=[{"arm": a, "object": b, "destination": p} for pair in self.pairs for a, b, p in pair])
        self.phase_publisher = self.create_publisher(String, "control_phase", 10)
        self.dual_client = ActionClient(self, FollowJointTrajectory, "dual_arm_controller/follow_joint_trajectory")
        self.stop_client = self.create_client(Trigger, "stop_recording")
        self.pair_index = 0

    def phase(self, text):
        label = f"pair{self.pair_index}/{text}"
        self.phase_publisher.publish(String(data=label))
        self.get_logger().info(label)
        self.pump(0.03)

    def start(self):
        if not torch.cuda.is_available():
            raise RuntimeError("CUDA GPU is required")
        self.report.update(gpu=torch.cuda.get_device_name(0), torch=torch.__version__)
        until = time.monotonic() + 30
        while (not all(n in self.joints for n in self.scene.arm_joint_names)
               or any(n not in self.objects for n in self.scene.object_names) or self.status is None):
            self.pump()
            if time.monotonic() > until:
                raise TimeoutError("Simulator state unavailable")
        for client in [self.dual_client] + list(self.grip_clients.values()):
            if not client.wait_for_server(timeout_sec=10):
                raise RuntimeError("Parallel action server unavailable")
        self.phase("initializing_12_dof_planner")
        self.synchronize_scene()
        self.planner = MotionPlanner(MotionPlannerCfg.create(
            robot=self.scene.dual_robot_config(self.joints), scene_model=self.scene.world_config(self.objects),
            collision_cache={"cuboid": 32}, num_ik_seeds=32, num_trajopt_seeds=4,
            position_tolerance=0.002, orientation_tolerance=0.02, use_cuda_graph=self.use_cuda_graph,
            optimizer_collision_activation_distance=0.005))
        if set(self.planner.joint_names) != set(self.scene.arm_joint_names) or len(self.planner.tool_frames) != 2:
            raise RuntimeError("Planner must control all 12 joints and both TCPs")
        self.report["controlled_joint_names"] = list(self.planner.joint_names)
        self.report["tool_frames"] = list(self.planner.tool_frames)
        self.goal_quaternions = {}
        for side in ("left", "right"):
            self.side = side
            self.verify_fk()
            self.scene.set_joints(dict(zip(self.scene.arm_joint_names, HOME * 2)))
            _, self.goal_quaternions[side] = self.scene.tcp(side)
            self.synchronize_scene()
        self.run_schedule()
        self.synchronize_scene()
        for name, obj in self.report["objects"].items():
            self.check_placement(name, obj["destination"])
        self.report["success"] = True
        self.phase("complete")
        self.save_report()
        self.get_logger().info("PARALLEL PICK AND PLACE SUCCEEDED")

    def run_schedule(self):
        for index,pair in enumerate(self.pairs,1):
            self.pair_index=index
            self.run_pair(pair)

    def command_grippers(self, opening):
        self.phase("open_grippers" if opening else "close_grippers")
        started = self.elapsed()
        requests = {}
        for side in ("left", "right"):
            goal = GripperCommand.Goal()
            goal.command.position = opening
            requests[side] = self.grip_clients[side].send_goal_async(goal)
        handles = {side: self.wait_future(future, 10) for side, future in requests.items()}
        if not all(h.accepted for h in handles.values()):
            for h in handles.values():
                if h.accepted:
                    h.cancel_goal_async()
            raise RuntimeError("A parallel gripper command was rejected")
        responses = {side: h.get_result_async() for side, h in handles.items()}
        for side, future in responses.items():
            if self.wait_future(future, 15).status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError(f"{side} gripper command failed")
        self.pump(self.gripper_settle_s)
        self.report["events"].append({"pair": self.pair_index, "phase": "gripper", "opening_m": opening,
                                      "wall_start_s": started, "wall_end_s": self.elapsed()})

    def move_dual(self, name, goals=None, targets=None, carrying=False, home=False):
        targets = targets or {}
        self.phase("planning_" + name)
        self.synchronize_scene()
        world = {n: p for n, p in self.objects.items() if n not in targets.values()}
        self.planner.update_world(Scene.create(self.scene.world_config(world)))
        manager = self.planner.trajopt_solver.core.attachment_manager
        for side in ("left", "right"):
            if carrying and name in ("transfer_clearance", "transfer"):
                manager.update(torch.tensor([[0, 0, 0, 0.055]], device="cuda", dtype=torch.float32),
                               self.current_state(), link_name=side + "_tcp")
            else:
                manager.detach(link_name=side + "_tcp")
        start = self.current_state()
        begin = time.monotonic()
        if home:
            mapping = dict(zip(self.scene.arm_joint_names, HOME * 2))
            target = JointState.from_position(torch.tensor([[mapping[n] for n in self.planner.joint_names]],
                                                           device="cuda", dtype=torch.float32),
                                             joint_names=self.planner.joint_names)
            result = self.planner.plan_cspace(target, start, max_attempts=5)
        else:
            poses = {side + "_tcp": Pose(position=torch.as_tensor(np.asarray(goals[side]).reshape(1, 3), device="cuda", dtype=torch.float32),
                                         quaternion=torch.tensor([self.goal_quaternions[side]], device="cuda", dtype=torch.float32))
                     for side in ("left", "right")}
            target = GoalToolPose.from_poses(poses, ordered_tool_frames=self.planner.tool_frames)
            result = self.planner.plan_pose(target, start, max_attempts=5)
        planning_time = time.monotonic() - begin
        if result is None or not bool(result.success.any().item()):
            raise RuntimeError(f"12-DOF planning failed for pair {self.pair_index}/{name}")
        positions = active_waypoints(result.get_interpolated_plan(), self.planner.joint_names)
        positions = np.vstack([start.position.detach().cpu().numpy().reshape(1, 12), positions])
        dt = float(self.planner.trajopt_solver.config.interpolation_dt) / self.motion_speed_scale
        dt *= max(1.0, float(np.max(np.abs(np.diff(positions, axis=0)))) / dt / (0.55*self.motion_speed_scale))
        if len(positions) > 2:
            acceleration = float(np.max(np.abs(np.diff(positions, n=2, axis=0)))) / dt**2
            dt *= max(1.0, np.sqrt(acceleration / 4.0))
        self.phase("checking_" + name)
        validation = self.scene.validate_dual_path(self.planner.joint_names, positions, self.joints,
                                                  self.objects, targets=targets, carrying=carrying)
        plan_name = f"pair{self.pair_index:02d}_{name}.npz"
        np.savez_compressed(self.output / "plans" / plan_name, time_s=np.arange(len(positions)) * dt,
                            q_ref_rad=positions, joint_names=np.array(self.planner.joint_names))
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(self.planner.joint_names)
        for i, q in enumerate(positions):
            point = JointTrajectoryPoint()
            point.positions = q.astype(float).tolist()
            nanoseconds = int(round(i * dt * 1e9))
            point.time_from_start = Duration(sec=nanoseconds // 1_000_000_000, nanosec=nanoseconds % 1_000_000_000)
            goal.trajectory.points.append(point)
        self.phase("executing_" + name)
        executed = self.elapsed()
        handle = self.wait_future(self.dual_client.send_goal_async(goal), 10)
        if not handle.accepted:
            raise RuntimeError("Synchronized trajectory rejected")
        response = self.wait_future(handle.get_result_async(), len(positions) * dt + 30)
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
            raise RuntimeError("Synchronized trajectory execution failed: " + response.result.error_string)
        self.report["phases"].append({"pair": self.pair_index, "phase": name, "planning_wall_s": planning_time,
                                      "execution_wall_start_s": executed, "execution_wall_end_s": self.elapsed(),
                                      "trajectory_sim_seconds": (len(positions) - 1) * dt, "waypoints": len(positions),
                                      "plan": "plans/" + plan_name, **validation})
        self.save_report()

    def check_placement(self, name, destination):
        point = np.asarray(self.objects[name][:3])
        error = float(np.linalg.norm(point[:2] - np.asarray(destination[:2])))
        self.report["objects"][name].update(final=point.tolist(), xy_error_m=error)
        if error > 0.025 or abs(point[2] - 0.83) > 0.02:
            raise RuntimeError(f"Placement check failed: {name} at {point}")

    def run_pair(self, pair):
        self.synchronize_scene()
        targets = {side: box for side, box, _ in pair}
        destinations = {side: np.array(p) for side, _, p in pair}
        pickups = {side: np.array(self.objects[box][:3]) for side, box, _ in pair}
        for side, box, destination in pair:
            self.report["objects"][box] = {"arm": side, "pair": self.pair_index, "initial": pickups[side].tolist(),
                                           "destination": destination, "success": False}
        self.command_grippers(0.085)
        self.move_dual("pregrasp", {s: p + [0, 0, 0.18] for s, p in pickups.items()})
        self.move_dual("descend", {s: p + [0, 0, 0.003] for s, p in pickups.items()}, targets=targets)
        self.command_grippers(0.0)
        self.move_dual("lift", {s: p + [0, 0, 0.20] for s, p in pickups.items()}, targets=targets, carrying=True)
        self.pump(0.3)
        for side, box, _ in pair:
            lifted = self.objects[box][:3]
            self.report["objects"][box]["lifted"] = list(lifted)
            if lifted[2] < pickups[side][2] + 0.10:
                raise RuntimeError(f"Physical parallel grasp failed: {box}")
        transfer = {s: p + [0, 0, 0.20] for s, p in destinations.items()}
        # Both arms remain simultaneous, using separated lateral lanes to avoid
        # the colliding shortcut through the center of the shared workspace.
        clearance = {"left": np.array([-0.45, 0.0, 1.25]), "right": np.array([0.45, 0.0, 1.25])}
        self.move_dual("transfer_clearance", clearance, targets=targets, carrying=True)
        self.move_dual("transfer", transfer, targets=targets, carrying=True)
        self.move_dual("place", {s: p + [0, 0, 0.004] for s, p in destinations.items()}, targets=targets, carrying=True)
        self.command_grippers(0.085)
        self.move_dual("retreat", transfer, targets=targets)
        self.move_dual("home", home=True)
        self.pump(0.5)
        for _, box, destination in pair:
            self.check_placement(box, destination)
            self.report["objects"][box]["success"] = True
        self.save_report()
        self.get_logger().info(f"Pair {self.pair_index} completed; both boxes placed")

    def finish_recording(self):
        self.report["run_wall_seconds"] = self.elapsed()
        self.report["final_objects"] = self.objects.copy()
        if self.stop_client.wait_for_service(timeout_sec=3):
            response = self.wait_future(self.stop_client.call_async(Trigger.Request()), 15)
            if not response.success:
                raise RuntimeError("Could not stop recorder: " + response.message)
        else:
            raise RuntimeError("Recorder finalization service unavailable")
        self.save_report()
        summary = plot_recording(self.output)
        self.report["recording_summary"] = summary
        if self.report["success"] and summary["both_arms_moving_seconds"] <= 0.5:
            self.report["success"] = False
            raise RuntimeError("No sustained parallel physical motion was observed")
        self.save_report()


def main():
    rclpy.init()
    node = None
    code = 0
    try:
        node = ParallelPickPlace()
        node.start()
    except Exception as exc:
        traceback.print_exc(); code = 1
        if node:
            node.report["error"] = str(exc); node.save_report()
    finally:
        if node:
            try:
                node.finish_recording()
            except Exception as exc:
                traceback.print_exc(); code = 1
                node.report["recording_error"] = str(exc); node.save_report()
            if node.planner is not None:
                node.planner.destroy()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
