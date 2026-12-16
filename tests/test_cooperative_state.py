"""Handoff ownership and physical producer/consumer ordering regressions."""
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/dual_arm_mujoco/planner'))
from cooperative_state import HandoffBuffer

class HandoffTests(unittest.TestCase):
    def test_installer_cannot_take_empty_slot(self):
        with self.assertRaisesRegex(RuntimeError,'No handed-off'):HandoffBuffer().acquire('right')

    def test_feeder_must_leave_before_installer_enters(self):
        b=HandoffBuffer();b.acquire('left');b.placed('bolt1')
        with self.assertRaisesRegex(RuntimeError,'occupied'):b.acquire('right')
        b.release('left');b.acquire('right')
        with self.assertRaisesRegex(RuntimeError,'delivered'):b.picked('bolt2')
        b.picked('bolt1')
        with self.assertRaisesRegex(RuntimeError,'occupied'):b.acquire('left')
        b.release('right');b.acquire('left');b.placed('bolt2');b.release('left')
        self.assertEqual(b.object,'bolt2')

    def test_full_slot_cannot_be_overwritten_or_released_by_wrong_arm(self):
        b=HandoffBuffer();b.acquire('left')
        with self.assertRaisesRegex(RuntimeError,'Wrong'):b.release('right')
        b.placed('bolt1');b.release('left')
        with self.assertRaisesRegex(RuntimeError,'full'):b.acquire('left')

if __name__=='__main__':unittest.main()
