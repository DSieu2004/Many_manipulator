"""Focused geometry regressions, run with the workspace venv after building."""

from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/dual_arm_mujoco/planner"))
from scene_model import SceneModel, HOME, arm_names


class SceneModelTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.scene = SceneModel(ROOT / "install/dual_arm_mujoco/share/dual_arm_mujoco/models/scene.xml", self.temp.name)
        self.joints = dict(zip(arm_names("left") + arm_names("right"), HOME * 2))

    def test_export_preserves_twelve_joints_and_two_tools(self):
        root = ET.parse(self.scene.urdf_path).getroot()
        movable = [j.attrib["name"] for j in root.findall("joint") if j.attrib["type"] == "revolute"]
        self.assertEqual(set(movable), set(self.joints))
        links = {link.attrib["name"] for link in root.findall("link")}
        self.assertTrue({"left_tcp", "right_tcp"}.issubset(links))

    def test_task_operating_window_keeps_home_and_excludes_wrist_wraps(self):
        root = ET.parse(self.scene.urdf_path).getroot()
        for j in root.findall("joint"):
            if j.attrib["type"] != "revolute":
                continue
            value = self.joints[j.attrib["name"]]
            limits = j.find("limit").attrib
            self.assertLess(float(limits["lower"]), value)
            self.assertGreater(float(limits["upper"]), value)
            if "wrist_2" in j.attrib["name"]:
                self.assertLess(float(limits["upper"]), 0)

    def test_inactive_arm_is_locked_and_cross_arm_checks_remain(self):
        config = self.scene.robot_config("left", self.joints)["robot_cfg"]["kinematics"]
        self.assertEqual(set(config["lock_joints"]), set(arm_names("right")))
        for name, ignored in config["self_collision_ignore"].items():
            self.assertTrue(all(other.split("_")[0] == name.split("_")[0] for other in ignored))

    def test_parallel_model_has_no_locked_arm_and_both_tools(self):
        config = self.scene.dual_robot_config(self.joints)["robot_cfg"]["kinematics"]
        self.assertIsNone(config["lock_joints"])
        self.assertEqual(config["tool_frames"], ["left_tcp", "right_tcp"])
        self.assertEqual(len(config["cspace"]["joint_names"]), 12)
        for name, ignored in config["self_collision_ignore"].items():
            self.assertTrue(all(other.split("_")[0] == name.split("_")[0] for other in ignored))

    def test_synchronized_validation_checks_both_arms_and_payloads(self):
        positions = np.array([HOME * 2, HOME * 2])
        result = self.scene.validate_dual_path(self.scene.arm_joint_names, positions, self.joints, {})
        self.assertGreater(result["min_sampled_arm_clearance_m"], 0)
        objects = {"red_cube": [0, 0, 0.83, 1, 0, 0, 0], "blue_cube": [0, 0, 0.83, 1, 0, 0, 0]}
        with self.assertRaisesRegex(RuntimeError, "Synchronized path collision"):
            self.scene.validate_dual_path(self.scene.arm_joint_names, positions, self.joints, objects,
                                         targets={"left": "red_cube", "right": "blue_cube"}, carrying=True)

    def test_contact_target_is_not_carried_until_physically_picked(self):
        from unittest.mock import patch
        import mujoco as mj
        self.scene.set_joints(self.joints)
        objects={n:self.scene.data.xpos[self.scene.model.body(n).id].tolist()+[1,0,0,0]
                 for n in ('red_cube','blue_cube')}
        positions=np.array([HOME*2,HOME*2]);positions[-1,0]+=.02;positions[-1,6]-=.02
        samples=[];original_collision=mj.mj_collision
        def observe(m,d):
            samples.append({n:d.xpos[m.body(n).id].copy() for n in objects})
            original_collision(m,d)
        with patch.object(mj,'mj_collision',side_effect=observe):
            self.scene.validate_dual_path(self.scene.arm_joint_names,positions,self.joints,objects,
                targets={'left':'red_cube','right':'blue_cube'},carrying=True,
                carried_targets={'right':'blue_cube'})
        self.assertTrue(samples)
        for sample in samples:np.testing.assert_allclose(sample['red_cube'],objects['red_cube'][:3])
        self.assertGreater(np.linalg.norm(samples[-1]['blue_cube']-samples[0]['blue_cube']),.001)

    def test_exact_collision_check_rejects_overlapping_robots(self):
        m = self.scene.model
        m.body_pos[m.body("right_mount").id] = m.body_pos[m.body("left_mount").id]
        with self.assertRaisesRegex(RuntimeError, "MuJoCo path collision"):
            self.scene.validate_path("left", arm_names("left"), np.array([HOME, HOME]), self.joints, {})

    def test_current_home_pose_has_no_robot_collision(self):
        result = self.scene.validate_path("left", arm_names("left"), np.array([HOME, HOME]), self.joints, {})
        self.assertGreaterEqual(result["samples"], 2)

    def test_capsule_cover_uses_segment_length_instead_of_bounding_box(self):
        spheres = self.scene.spheres["left_shoulder_link"]
        # The shoulder capsule's segment spans z=-0.07..0.03 in its body frame.
        # Covering its entire AABB as a box incorrectly intersects the base plate.
        self.assertGreaterEqual(min(s["center"][2] for s in spheres), -0.0700001)
        self.assertLessEqual(max(s["radius"] for s in spheres), 0.09)

    def test_payload_collision_with_other_object_is_rejected(self):
        objects = {"red_cube": [-0.22, -0.25, 0.83, 1, 0, 0, 0],
                   "blue_cube": [-0.22, -0.25, 0.83, 1, 0, 0, 0]}
        with self.assertRaisesRegex(RuntimeError, "Payload path collision"):
            self.scene.validate_path("left", arm_names("left"), np.array([HOME, HOME]),
                                     self.joints, objects, target="red_cube", carrying=True)

    def test_six_boxes_move_from_rear_to_front_in_alternating_order(self):
        tasks = self.scene.tasks(ROOT / "src/dual_arm_mujoco/models/pick_place_tasks.json")
        self.assertEqual(len(tasks), 6)
        self.assertEqual([t[0] for t in tasks], ["left", "right"] * 3)
        self.assertEqual({t[1] for t in tasks}, set(self.scene.object_names))
        for side, box, goal in tasks:
            initial = self.scene.data.xpos[self.scene.model.body(box).id]
            self.assertGreater(initial[1], 0)
            self.assertLess(goal[1], 0)
        left = self.scene.model.body_pos[self.scene.model.body("left_mount").id]
        right = self.scene.model.body_pos[self.scene.model.body("right_mount").id]
        self.assertAlmostEqual(np.linalg.norm(right - left), 1.4)
        self.assertGreater(self.scene.inter_arm_clearance(), 0.1)


if __name__ == "__main__":
    unittest.main()
