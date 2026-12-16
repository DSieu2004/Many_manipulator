"""A feeder gripper must remain usable while the installer executes a trajectory."""
import os,signal,subprocess,tempfile,time,unittest
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory,GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/dual_arm_mujoco/planner'))
from scene_model import arm_names

@unittest.skipUnless(os.environ.get('RUN_ROS_INTEGRATION')=='1','Requires isolated ROS domain')
class CooperativeBridge(unittest.TestCase):
    def test_feeder_gripper_does_not_wait_for_installer(self):
        executable=ROOT/'install/dual_arm_mujoco/lib/dual_arm_mujoco/mujoco_viewer'
        sim=subprocess.Popen([str(executable),'--ros-args','-p','headless:=true','-p','paused:=false',
            '-p','control_enabled:=true','-p','parallel_control:=true','-p','joint_controller:=smc',
            '-p','quit_after_seconds:=20.0'],stdout=subprocess.DEVNULL,stderr=subprocess.STDOUT)
        rclpy.init();node=Node('test_independent_cooperation');state={}
        node.create_subscription(JointState,'joint_states',lambda m:state.update(zip(m.name,m.position)),10)
        def wait(f):
            rclpy.spin_until_future_complete(node,f,timeout_sec=8)
            self.assertTrue(f.done());return f.result()
        try:
            arm=ActionClient(node,FollowJointTrajectory,'right_arm_controller/follow_joint_trajectory')
            left=ActionClient(node,GripperCommand,'left_gripper_controller/gripper_cmd')
            right=ActionClient(node,GripperCommand,'right_gripper_controller/gripper_cmd')
            self.assertTrue(arm.wait_for_server(timeout_sec=8))
            until=time.monotonic()+5
            while not state and time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.05)
            names=arm_names('right');q=[state[n] for n in names];end=q.copy();end[0]-=.02
            goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=names
            goal.trajectory.points=[JointTrajectoryPoint(positions=q),JointTrajectoryPoint(positions=end,time_from_start=Duration(sec=3))]
            handle=wait(arm.send_goal_async(goal));self.assertTrue(handle.accepted)
            result=handle.get_result_async();opening=GripperCommand.Goal();opening.command.position=.085
            self.assertFalse(wait(right.send_goal_async(opening)).accepted)
            feeder=wait(left.send_goal_async(opening));self.assertTrue(feeder.accepted)
            self.assertEqual(wait(feeder.get_result_async()).status,GoalStatus.STATUS_SUCCEEDED)
            self.assertFalse(result.done(),'Feeder should complete while installer is still moving')
            self.assertEqual(wait(result).status,GoalStatus.STATUS_SUCCEEDED)
        finally:
            node.destroy_node();rclpy.shutdown();sim.send_signal(signal.SIGINT);sim.wait(timeout=5)

if __name__=='__main__':unittest.main()
