"""Verify continuous controller time and positions at planned segment joins."""
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/dual_arm_mujoco/planner'))
from motion_segments import join_segments

class SegmentTests(unittest.TestCase):
    def test_join_has_no_dwell_or_duplicate_timestamp(self):
        t,q=join_segments([(np.array([0.,1.]),np.array([[0.,1.],[1.,2.]])),
                           (np.array([0.,.5,1.]),np.array([[1.,2.],[2.,3.],[3.,4.]]))])
        np.testing.assert_array_equal(t,[0,1,1.5,2])
        np.testing.assert_array_equal(q,[[0,1],[1,2],[2,3],[3,4]])
    def test_reject_disconnected_or_nonmonotonic_segments(self):
        with self.assertRaises(ValueError):
            join_segments([([0,1],[[0],[1]]),([0,1],[[2],[3]])])
        with self.assertRaises(ValueError):join_segments([([0,0],[[0],[1]])])

if __name__=='__main__':unittest.main()
