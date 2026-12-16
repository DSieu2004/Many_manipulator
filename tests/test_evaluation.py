"""Metric formula regressions; fixture data are only for unit testing."""

from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/dual_arm_mujoco/planner"))
from evaluation import compute_metrics


class EvaluationTests(unittest.TestCase):
    def test_timing_error_units_and_work_integral(self):
        report = {"run_wall_seconds": 60, "tasks": [{"arm": "left", "object": "box"}],
                  "objects": {"box": {"success": True, "arm": "left", "cycle_wall_seconds": 12,
                                      "planner_setup_seconds": 1, "xy_error_m": 0.002,
                                      "initial": [0, 0.6, 0.83], "lifted": [0, 0.6, 1.03],
                                      "final": [0, -0.5, 0.83]}},
                  "phases": [{"object": "box", "planning_seconds": 2, "execution_wall_seconds": 4,
                              "min_sampled_arm_clearance_m": 0.1}],
                  "events": [{"object": "box", "kind": "gripper", "start_s": 0, "end_s": 3}]}
        rows = []
        for phase, times in [("lift", [0, 1]), ("place", [10, 11])]:
            for t in times:
                row = {"arm": "left", "object": "box", "phase": phase, "sim_time_s": t}
                for joint in range(1, 7):
                    row.update({f"desired_q{joint}_rad": 0.1, f"actual_q{joint}_rad": 0,
                                f"torque_q{joint}_Nm": 2, f"velocity_q{joint}_rad_s": 0.5})
                rows.append(row)
        result = compute_metrics(report, rows)
        job = result["jobs"][0]
        self.assertEqual(job["placement_xy_error_mm"], 2)
        self.assertAlmostEqual(job["lift_height_cm"], 20)
        self.assertEqual(job["other_wall_s"], 2)
        self.assertAlmostEqual(job["tracking_rmse_deg"], np.rad2deg(0.1))
        # 6 W for one second in each phase; do not integrate over the idle gap.
        self.assertEqual(job["sampled_abs_mechanical_work_J"], 12)
        self.assertEqual(result["throughput_boxes_per_minute"], 1)
        self.assertIsNone(result["arms"]["right"]["observed_success_rate"])

    def test_unattempted_tasks_remain_unknown_not_successful(self):
        result = compute_metrics({"tasks": [{"arm": "left", "object": "box"}]}, [])
        self.assertEqual(result["completed"], 0)
        self.assertFalse(result["jobs"][0]["attempted"])
        self.assertIsNone(result["jobs"][0]["placement_xy_error_mm"])
        self.assertIsNone(result["jobs"][0]["tracking_rmse_deg"])


if __name__ == "__main__":
    unittest.main()
