"""Legacy sequential CSV metric export; aggregate plots have been retired."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np



def tracking(rows):
    if not rows:
        return None, None, None
    errors = np.array([[r[f"desired_q{j}_rad"] - r[f"actual_q{j}_rad"] for j in range(1, 7)] for r in rows])
    return (np.rad2deg(np.sqrt(np.mean(errors ** 2, axis=0))).tolist(),
            float(np.rad2deg(np.sqrt(np.mean(errors ** 2)))), float(np.rad2deg(np.max(np.abs(errors)))))


def compute_metrics(report, rows):
    jobs = []
    counters = {"left": 0, "right": 0}
    for task in report.get("tasks", []):
        side, name = task["arm"], task["object"]
        counters[side] += 1
        obj = report.get("objects", {}).get(name, {})
        phases = [p for p in report.get("phases", []) if p.get("object") == name]
        events = [e for e in report.get("events", []) if e["object"] == name]
        samples = [r for r in rows if r["object"] == name]
        _, rmse, peak_error = tracking(samples)
        cycle = obj.get("cycle_wall_seconds")
        if cycle is None and "start_wall_s" in obj:
            cycle = max(0.0, report.get("run_wall_seconds", 0) - obj["start_wall_s"])
        setup = obj.get("planner_setup_seconds", 0.0)
        planning_events = [e for e in events if e["kind"] == "planning"]
        planning = (sum(e["end_s"] - e["start_s"] for e in planning_events) if planning_events
                    else sum(p["planning_seconds"] for p in phases))
        motion = sum(p.get("execution_wall_seconds", 0) for p in phases)
        gripper = sum(e["end_s"] - e["start_s"] for e in events if e["kind"] == "gripper")
        gaps = [p["min_sampled_arm_clearance_m"] for p in phases if "min_sampled_arm_clearance_m" in p]
        work = 0.0
        for phase in {r["phase"] for r in samples}:
            segment = [r for r in samples if r["phase"] == phase]
            if len(segment) < 2:
                continue
            times = np.array([r["sim_time_s"] for r in segment])
            power = np.array([sum(abs(r[f"torque_q{j}_Nm"] * r[f"velocity_q{j}_rad_s"]) for j in range(1, 7)) for r in segment])
            work += float(np.trapz(power, times))
        jobs.append({"label": ("L" if side == "left" else "R") + str(counters[side]),
                     "object": name, "arm": side, "attempted": bool(obj), "success": bool(obj.get("success", False)),
                     "cycle_wall_s": cycle, "setup_wall_s": setup, "planning_wall_s": planning,
                     "motion_wall_s": motion, "gripper_wall_s": gripper,
                     "other_wall_s": max(0.0, (cycle or 0) - setup - planning - motion - gripper),
                     "placement_xy_error_mm": obj["xy_error_m"] * 1000 if "xy_error_m" in obj else None,
                     "placement_z_error_mm": abs(obj["final"][2] - 0.83) * 1000 if "final" in obj else None,
                     "lift_height_cm": (obj["lifted"][2] - obj["initial"][2]) * 100 if "lifted" in obj else None,
                     "tracking_rmse_deg": rmse, "max_tracking_error_deg": peak_error,
                     "min_sampled_arm_clearance_cm": min(gaps) * 100 if gaps else None,
                     "sampled_abs_mechanical_work_J": work if samples else None,
                     "feedback_samples": len(samples)})
    arm_metrics = {}
    for side in ("left", "right"):
        selected = [j for j in jobs if j["arm"] == side]
        samples = [r for r in rows if r["arm"] == side]
        per_joint, rmse, peak = tracking(samples)
        attempted = sum(j["attempted"] for j in selected)
        succeeded = sum(j["success"] for j in selected)
        arm_metrics[side] = {"planned": len(selected), "attempted": attempted, "succeeded": succeeded,
                             "observed_success_rate": succeeded / attempted if attempted else None,
                             "joint_tracking_rmse_deg": per_joint, "tracking_rmse_deg": rmse,
                             "max_tracking_error_deg": peak}
    elapsed = report.get("run_wall_seconds", 0.0)
    completed = sum(j["success"] for j in jobs)
    return {"jobs": jobs, "arms": arm_metrics, "completed": completed, "planned": len(jobs),
            "run_wall_seconds": elapsed, "throughput_boxes_per_minute": completed * 60 / elapsed if elapsed > 0 else 0.0,
            "notes": ["One measured simulation run; not a statistical reliability benchmark.",
                      "Wall timings include planner setup/planning; trajectory timestamps use simulation time.",
                      "Clearance is sampled from validated planned paths, not a continuous or runtime safety certificate.",
                      "Mechanical work integrates sum(abs(torque * velocity)) during arm actions only; not electrical energy."]}








def write_evaluation(report, rows, output_dir):
    directory = Path(output_dir)
    directory.mkdir(parents=True, exist_ok=True)
    metrics = compute_metrics(report, rows)
    report["evaluation"] = metrics
    with (directory / "task_metrics.csv").open("w", newline="") as stream:
        if metrics["jobs"]:
            writer = csv.DictWriter(stream, fieldnames=list(metrics["jobs"][0]))
            writer.writeheader(); writer.writerows(metrics["jobs"])
    with (directory / "joint_feedback.csv").open("w", newline="") as stream:
        if rows:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader(); writer.writerows(rows)
    # Legacy aggregate plots were explicitly retired. Keep the saved measurements.
    (directory / "evaluation_summary.json").write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Recompute legacy CSV metrics from a saved report and joint_feedback.csv")
    parser.add_argument("report", type=Path)
    args = parser.parse_args()
    saved_report = json.loads(args.report.read_text())
    feedback = []
    path = args.report.parent / "joint_feedback.csv"
    if path.exists() and path.stat().st_size:
        with path.open() as stream:
            feedback = [{k: v if k in ("arm", "object", "phase") else float(v) for k, v in row.items()}
                        for row in csv.DictReader(stream)]
    write_evaluation(saved_report, feedback, args.report.parent)
    args.report.write_text(json.dumps(saved_report, indent=2) + "\n")
