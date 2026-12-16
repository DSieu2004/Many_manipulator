"""Check cuRobo's full-state output is mapped onto the six controlled joints."""

from pathlib import Path
import sys
import unittest

import numpy as np
import torch
from curobo.types import JointState

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/dual_arm_mujoco/planner"))
from scene_model import active_waypoints, arm_names


class TrajectoryMappingTests(unittest.TestCase):
    def test_locked_joints_do_not_become_extra_waypoints(self):
        names = arm_names("left") + arm_names("right")
        positions = torch.arange(36, dtype=torch.float32).reshape(1, 3, 12)
        full = JointState.from_position(positions, joint_names=names)
        left = active_waypoints(full, arm_names("left"))
        right = active_waypoints(full, arm_names("right"))
        self.assertEqual(left.shape, (3, 6))
        np.testing.assert_array_equal(left, positions.numpy()[0, :, :6])
        np.testing.assert_array_equal(right, positions.numpy()[0, :, 6:])


if __name__ == "__main__":
    unittest.main()
