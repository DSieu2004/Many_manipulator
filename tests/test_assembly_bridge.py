"""Reject thread operations until physical fastener alignment/grasp is present."""
import os
from pathlib import Path
import signal
import subprocess
import unittest
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

ROOT=Path(__file__).resolve().parents[1]

@unittest.skipUnless(os.environ.get('RUN_ROS_INTEGRATION')=='1','Set RUN_ROS_INTEGRATION=1 in an isolated ROS domain')
class AssemblyBridge(unittest.TestCase):
    def test_unaligned_threads_cannot_engage_or_spin(self):
        model=ROOT/'install/dual_arm_mujoco/share/dual_arm_mujoco/models/assembly_scene.xml'
        sim=subprocess.Popen([str(ROOT/'install/dual_arm_mujoco/lib/dual_arm_mujoco/mujoco_viewer'),
            '--ros-args','-p','headless:=true','-p','paused:=false','-p','control_enabled:=true',
            '-p','parallel_control:=true','-p','assembly_enabled:=true','-p',f'scene_path:={model}',
            '-p','quit_after_seconds:=20.0'],stdout=subprocess.DEVNULL,stderr=subprocess.STDOUT)
        node=None;rclpy.init()
        try:
            node=Node('test_assembly_guards')
            for name,reason in [('engage','within 5 mm'),('start','Engage two fasteners first'),
                                ('left/engage','within 5 mm'),('right/engage','within 5 mm'),
                                ('left/start','Engage installer fastener first'),
                                ('right/start','Engage installer fastener first')]:
                client=node.create_client(Trigger,'assembly/'+name)
                self.assertTrue(client.wait_for_service(timeout_sec=10))
                future=client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node,future,timeout_sec=5)
                self.assertTrue(future.done())
                self.assertFalse(future.result().success)
                self.assertIn(reason,future.result().message)
                node.destroy_client(client)
        finally:
            if node:node.destroy_node()
            if rclpy.ok():rclpy.shutdown()
            sim.send_signal(signal.SIGINT);sim.wait(timeout=5)

if __name__=='__main__':unittest.main()
