"""Conveyor cell: scene geometry, and (integration) the belt carries items into the reject bin."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/dual_arm_mujoco/planner'))
from scene_model import SceneModel  # noqa: E402

SCENE = ROOT / 'install/dual_arm_mujoco/share/dual_arm_mujoco/models/conveyor_scene.xml'


class ConveyorScene(unittest.TestCase):
    def test_belt_is_free_of_the_frame_and_items_rest_on_the_shelf(self):
        scene = SceneModel(SCENE, tempfile.mkdtemp())
        self.assertEqual(scene.arms, ['a', 'b', 'c', 'd'])
        self.assertEqual(len(scene.object_names), 24)
        self.assertIn('belt', scene.static_bodies())
        m, d = scene.model, scene.data
        mj.mj_forward(m, d)
        belt = m.body('belt').id
        for c in d.contact[:d.ncon]:
            self.assertNotIn(belt, (m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]))
        # Moving the belt by one period never makes it touch the static frame.
        d.qpos[m.jnt_qposadr[m.joint('belt_slide').id]] = m.numeric('belt_period_m').data[0]
        mj.mj_forward(m, d)
        for c in d.contact[:d.ncon]:
            self.assertNotIn(belt, (m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]))
        for name in scene.object_names:
            self.assertLess(d.xpos[m.body(name).id][0], -2.0)   # all items start on the stock shelf


@unittest.skipUnless(os.environ.get('RUN_ROS_INTEGRATION') == '1', 'Set RUN_ROS_INTEGRATION=1 in an isolated ROS domain')
class ConveyorBridge(unittest.TestCase):
    def test_belt_feeds_items_at_belt_speed_into_the_reject_bin(self):
        with tempfile.TemporaryDirectory() as out:
            subprocess.run([str(ROOT / 'install/dual_arm_mujoco/lib/dual_arm_mujoco/mujoco_viewer'), '--ros-args',
                            '-p', f'scene_path:={SCENE}', '-p', 'headless:=true', '-p', 'paused:=false',
                            '-p', 'steps:=20000', '-p', 'belt_speed:=0.2', '-p', 'spawn_period_s:=2.0',
                            '-p', f'record_directory:={out}'], check=True, timeout=300,
                           stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
            events = [json.loads(line) for line in open(Path(out) / 'conveyor_events.jsonl')]
            kinds = [e['event'] for e in events]
            self.assertGreaterEqual(kinds.count('spawn'), 15)
            self.assertGreaterEqual(kinds.count('rejected'), 3)
            self.assertEqual(kinds.count('dropped'), 0)
            data = np.genfromtxt(Path(out) / 'conveyor_items.csv', delimiter=',', names=True)
            names = [n[:-2] for n in data.dtype.names if n.endswith('_x')]
            v = np.concatenate([data[n + '_vx'][(data[n + '_state'] == 1) & (data[n + '_z'] > 0.80) & (data[n + '_z'] < 0.84)
                                                & (data[n + '_x'] > -1.3) & (data[n + '_x'] < 1.5)] for n in names])
            self.assertGreater(len(v), 100)
            self.assertLess(np.max(np.abs(v - 0.2)), 0.005)


if __name__ == '__main__':
    unittest.main()
