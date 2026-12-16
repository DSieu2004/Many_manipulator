"""Opt-in integration test against the actual C++ action servers."""

import os
from pathlib import Path
import signal
import subprocess
import time
import unittest

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


@unittest.skipUnless(os.environ.get("RUN_ROS_INTEGRATION") == "1", "Set RUN_ROS_INTEGRATION=1 and use a separate ROS_DOMAIN_ID")
class ActionBridgeTests(unittest.TestCase):
    def test_rejection_sequential_reservation_and_cancel(self):
        root = Path(__file__).resolve().parents[1]
        simulator = subprocess.Popen([
            str(root / "install/dual_arm_mujoco/lib/dual_arm_mujoco/mujoco_viewer"), "--ros-args",
            "-p", "headless:=true", "-p", "control_enabled:=true", "-p", "paused:=false",
            "-p", "quit_after_seconds:=30.0"], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)

        def stop():
            if simulator.poll() is None:
                simulator.send_signal(signal.SIGINT)
                simulator.wait(timeout=10)

        self.addCleanup(stop)
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = Node("test_action_bridge")
        self.addCleanup(node.destroy_node)
        state = {}
        subscription = node.create_subscription(JointState, "joint_states", lambda msg: state.update(zip(msg.name, msg.position)), 10)
        arm = ActionClient(node, FollowJointTrajectory, "left_arm_controller/follow_joint_trajectory")
        other_gripper = ActionClient(node, GripperCommand, "right_gripper_controller/gripper_cmd")

        def wait(future):
            rclpy.spin_until_future_complete(node, future, timeout_sec=10)
            self.assertTrue(future.done())
            return future.result()

        self.assertTrue(arm.wait_for_server(timeout_sec=10))
        self.assertTrue(other_gripper.wait_for_server(timeout_sec=10))
        until = time.monotonic() + 10
        while not state and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
        self.assertTrue(state)
        invalid = wait(arm.send_goal_async(FollowJointTrajectory.Goal()))
        self.assertFalse(invalid.accepted)
        names = ["left_" + s + "_joint" for s in ("shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3")]
        start = [state[n] for n in names]
        target = start.copy()
        target[0] += 0.02
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names
        goal.trajectory.points = [JointTrajectoryPoint(positions=start, time_from_start=Duration()),
                                  JointTrajectoryPoint(positions=target, time_from_start=Duration(sec=2))]
        feedback = []
        running = wait(arm.send_goal_async(goal, feedback_callback=lambda msg: feedback.append(msg.feedback)))
        self.assertTrue(running.accepted)
        until = time.monotonic() + 2
        while not feedback and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        self.assertTrue(feedback, "Controller must report measured tracking data")
        self.assertEqual(len(feedback[-1].desired.positions), 6)
        self.assertEqual(len(feedback[-1].actual.positions), 6)
        self.assertEqual(len(feedback[-1].actual.velocities), 6)
        self.assertEqual(len(feedback[-1].actual.effort), 6)
        opening = GripperCommand.Goal()
        opening.command.position = 0.085
        rejected = wait(other_gripper.send_goal_async(opening))
        self.assertFalse(rejected.accepted, "Other arm/gripper must be locked during a trajectory")
        result_future = running.get_result_async()
        cancel = wait(running.cancel_goal_async())
        self.assertTrue(cancel.goals_canceling)
        canceled = wait(result_future)
        self.assertEqual(canceled.status, GoalStatus.STATUS_CANCELED)
        accepted = wait(other_gripper.send_goal_async(opening))
        self.assertTrue(accepted.accepted, "Cancel must release the sequential reservation")
        self.assertEqual(wait(accepted.get_result_async()).status, GoalStatus.STATUS_SUCCEEDED)


if __name__ == "__main__":
    unittest.main()
