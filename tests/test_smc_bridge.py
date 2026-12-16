"""Opt-in end-to-end torque SMC action and recording regression."""
import csv,json,os,signal,subprocess,tempfile,time,unittest
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

ROOT=Path(__file__).resolve().parents[1]

@unittest.skipUnless(os.environ.get('RUN_ROS_INTEGRATION')=='1','Set RUN_ROS_INTEGRATION=1 in an isolated ROS domain')
class SmcBridge(unittest.TestCase):
    def test_smc_controls_both_arms_and_records_angles_separately_from_torque(self):
        with tempfile.TemporaryDirectory() as directory:
            sim=subprocess.Popen([str(ROOT/'install/dual_arm_mujoco/lib/dual_arm_mujoco/mujoco_viewer'),
                '--ros-args','-p','headless:=true','-p','paused:=false','-p','control_enabled:=true',
                '-p','parallel_control:=true','-p','joint_controller:=smc','-p',f'record_directory:={directory}',
                '-p','quit_after_seconds:=20.0'],stdout=subprocess.DEVNULL,stderr=subprocess.STDOUT)
            rclpy.init();node=Node('test_smc_bridge')
            try:
                state={};node.create_subscription(JointState,'joint_states',lambda m:state.update(zip(m.name,m.position)),10)
                client=ActionClient(node,FollowJointTrajectory,'dual_arm_controller/follow_joint_trajectory')
                self.assertTrue(client.wait_for_server(timeout_sec=10))
                deadline=time.monotonic()+5
                while len(state)<12 and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05)
                names=[s+'_'+j+'_joint' for s in ('left','right') for j in ('shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3')]
                initial=[state[n] for n in names];target=initial.copy();target[0]+=.06;target[6]-=.06
                goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=names
                goal.trajectory.points=[JointTrajectoryPoint(positions=initial),JointTrajectoryPoint(positions=target,time_from_start=Duration(sec=1))]
                future=client.send_goal_async(goal);rclpy.spin_until_future_complete(node,future,timeout_sec=5)
                handle=future.result();self.assertTrue(handle.accepted)
                result=handle.get_result_async();rclpy.spin_until_future_complete(node,result,timeout_sec=8)
                self.assertEqual(result.result().result.error_code,0)
                stop=node.create_client(Trigger,'stop_recording');self.assertTrue(stop.wait_for_service(timeout_sec=2))
                future=stop.call_async(Trigger.Request());rclpy.spin_until_future_complete(node,future,timeout_sec=5)
                self.assertTrue(future.result().success)
                p=Path(directory);meta=json.loads((p/'recording.json').read_text())
                self.assertEqual(meta['controller'],'smc');self.assertEqual(meta['arm_ctrl_unit'],'Nm')
                with (p/'control_signals.csv').open() as f:header=next(csv.reader(f))
                names=['time_s','left_j1_q_ref_rad','left_j1_q_rad','left_j1_smc_s_rad_s',
                    'left_j1_smc_error_rad','left_j1_smc_velocity_error_rad_s','left_j1_smc_tau_equivalent_Nm',
                    'left_j1_smc_tau_linear_Nm','left_j1_smc_tau_switch_Nm','left_j1_smc_tau_requested_Nm',
                    'left_j1_tau_cmd_Nm','controller_smc_enabled']
                a=np.loadtxt(p/'control_signals.csv',delimiter=',',skiprows=1,usecols=[header.index(n) for n in names])
                np.testing.assert_allclose(np.diff(a[:,0]),.002,atol=1e-7,rtol=0)
                np.testing.assert_allclose(a[:,3],a[:,5]+16*a[:,4],atol=1e-8)
                np.testing.assert_allclose(a[:,9],a[:,6]+a[:,7]+a[:,8],atol=1e-6)
                self.assertTrue(np.all(a[:,11]==1));self.assertLess(abs(a[-1,2]-target[0]),.001)
                self.assertLess(np.max(abs(a[:,1])),.2)
                self.assertTrue(np.isfinite(a).all())
            finally:
                node.destroy_node();rclpy.shutdown();sim.send_signal(signal.SIGINT);sim.wait(timeout=5)

if __name__=='__main__':unittest.main()
