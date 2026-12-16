"""Opt-in integration test of synchronized control and native 500 Hz recording."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/dual_arm_mujoco/planner"))
from scene_model import arm_names
from plot_control_signals import load_recording


@unittest.skipUnless(os.environ.get("RUN_ROS_INTEGRATION") == "1", "Set RUN_ROS_INTEGRATION=1 in an isolated ROS domain")
class ParallelBridgeTests(unittest.TestCase):
    def test_both_arms_share_clock_and_every_physics_sample_is_saved(self):
        with tempfile.TemporaryDirectory() as directory:
            sim = subprocess.Popen([str(ROOT / "install/dual_arm_mujoco/lib/dual_arm_mujoco/mujoco_viewer"),
                                    "--ros-args", "-p", "headless:=true", "-p", "paused:=false", "-p", "control_enabled:=true",
                                    "-p", "parallel_control:=true", "-p", f"record_directory:={directory}",
                                    "-p", "quit_after_seconds:=30.0"], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
            node = None
            rclpy.init()
            try:
                node = Node("test_parallel_bridge")
                state = {}
                sub = node.create_subscription(JointState, "joint_states", lambda msg: state.update(zip(msg.name, msg.position)), 10)
                dual = ActionClient(node, FollowJointTrajectory, "dual_arm_controller/follow_joint_trajectory")
                grips = [ActionClient(node, GripperCommand, s + "_gripper_controller/gripper_cmd") for s in ("left", "right")]
                stop = node.create_client(Trigger, "stop_recording")

                def wait(future):
                    rclpy.spin_until_future_complete(node, future, timeout_sec=10)
                    self.assertTrue(future.done())
                    return future.result()

                self.assertTrue(dual.wait_for_server(timeout_sec=10))
                until = time.monotonic() + 10
                while not state and time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=0.05)
                self.assertTrue(state)
                names = arm_names("left") + arm_names("right")
                initial = [state[n] for n in names]
                target = initial.copy(); target[0] += 0.04; target[6] -= 0.04
                goal = FollowJointTrajectory.Goal()
                goal.trajectory.joint_names = names
                goal.trajectory.points = [JointTrajectoryPoint(positions=initial),
                                          JointTrajectoryPoint(positions=target, time_from_start=Duration(sec=1))]
                feedback = []
                handle = wait(dual.send_goal_async(goal, feedback_callback=lambda msg: feedback.append(msg.feedback)))
                self.assertTrue(handle.accepted)
                opening = GripperCommand.Goal(); opening.command.position = 0.085
                self.assertFalse(wait(grips[0].send_goal_async(opening)).accepted)
                self.assertEqual(wait(handle.get_result_async()).status, GoalStatus.STATUS_SUCCEEDED)
                self.assertTrue(feedback)
                self.assertEqual(len(feedback[-1].actual.positions), 12)
                futures = [client.send_goal_async(opening) for client in grips]
                handles = [wait(future) for future in futures]
                self.assertTrue(all(h.accepted for h in handles))
                results = [h.get_result_async() for h in handles]
                self.assertTrue(all(wait(f).status == GoalStatus.STATUS_SUCCEEDED for f in results))
                self.assertTrue(stop.wait_for_service(timeout_sec=5))
                self.assertTrue(wait(stop.call_async(Trigger.Request())).success)
                manifest, columns, _ = load_recording(directory)
                self.assertEqual(manifest["status"], "complete")
                self.assertAlmostEqual(manifest["timestep_s"], 0.002)
                both = ((columns["left_motion_active"] > 0.5) & (columns["right_motion_active"] > 0.5) &
                        (np.abs(columns["left_j1_dq_rad_s"]) > 0.005) & (np.abs(columns["right_j1_dq_rad_s"]) > 0.005))
                self.assertGreater(np.count_nonzero(both), 100)
                np.testing.assert_allclose(columns["left_j1_tau_cmd_Nm"],
                                           columns["left_j1_tau_pd_Nm"] + columns["left_j1_tau_ff_Nm"], atol=1e-5)
            finally:
                if node:
                    node.destroy_node()
                rclpy.shutdown()
                if sim.poll() is None:
                    sim.send_signal(signal.SIGINT); sim.wait(timeout=10)


if __name__ == "__main__":
    unittest.main()
