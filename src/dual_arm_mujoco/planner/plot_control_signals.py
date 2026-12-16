"""Plot saved full-duration control signals; never fabricate or interpolate measurements."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_recording(directory):
    directory = Path(directory)
    manifest = json.loads((directory / "recording.json").read_text())
    path = directory / "control_signals.csv"
    with path.open() as stream:
        names = next(csv.reader(stream))
    indices = [i for i, name in enumerate(names) if name != "phase"]
    data = np.loadtxt(path, delimiter=",", skiprows=1, usecols=indices, ndmin=2)
    columns = dict(zip([names[i] for i in indices], data.T))
    if len(data) != manifest["rows"] or not np.isfinite(data).all():
        raise ValueError("Recording row count or finite-value check failed")
    dt = manifest["timestep_s"]
    differences = np.diff(columns["time_s"])
    if len(differences) and not np.allclose(differences, dt, rtol=0, atol=1e-7):
        raise ValueError("Recording has a missing or duplicated physics sample")
    with (directory / "raw_state.csv").open() as stream:
        raw_rows = sum(1 for _ in stream) - 1
    if raw_rows != len(data):
        raise ValueError("Raw-state and control-signal files are not aligned")
    intervals = []
    with path.open() as stream:
        next(stream)
        for line in stream:
            t, _, phase, _ = line.split(",", 3)
            t = float(t)
            if not intervals or intervals[-1]["phase"] != phase:
                if intervals:
                    intervals[-1]["end_s"] = t
                intervals.append({"phase": phase, "start_s": t, "end_s": t})
            else:
                intervals[-1]["end_s"] = t
    (directory / "phase_intervals.json").write_text(json.dumps(intervals, indent=2) + "\n")
    return manifest, columns, intervals


def shade_waits(axes, intervals):
    for ax in np.asarray(axes).reshape(-1):
        for interval in intervals:
            name = interval["phase"]
            if any(text in name for text in ("planning_", "checking_", "initializing")):
                ax.axvspan(interval["start_s"], interval["end_s"], color="#94a3b8", alpha=0.12, linewidth=0)
        ax.grid(True, alpha=0.22)
        ax.set_xlabel("Simulation time (s)")


def save(fig, directory, name):
    fig.savefig(directory / (name + ".png"), dpi=160, bbox_inches="tight")
    fig.savefig(directory / (name + ".pdf"), bbox_inches="tight")
    plt.close(fig)


def plot_recording(directory, output_directory=None):
    source_directory = Path(directory)
    manifest, c, intervals = load_recording(source_directory)
    directory = Path(output_directory) if output_directory is not None else source_directory
    directory.mkdir(parents=True, exist_ok=True)
    t = c["time_s"]
    smc = manifest.get('controller') == 'smc'
    if len(t) < 2:
        raise ValueError("Not enough physics samples to plot")
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9,
                         "axes.spines.top": False, "axes.spines.right": False,
                         "figure.facecolor": "white", "axes.facecolor": "white", "savefig.facecolor": "white", "path.simplify": True, "path.simplify_threshold": 0.1})
    for side in ("left", "right"):
        fig, axes = plt.subplots(6, 2, figsize=(17, 17), sharex=True)
        fig.suptitle(f"{side.capitalize()} arm — control signals over the complete task", fontsize=16, weight="bold")
        for j in range(1, 7):
            stem = f"{side}_j{j}_"
            q, tau = axes[j - 1]
            q.plot(t, c[stem + "q_ref_rad"], color="#1565c0", linewidth=1.1, linestyle="--", label="Setpoint")
            q.plot(t, c[stem + "q_rad"], color="#d32f2f", linewidth=0.8, label="Actual")
            q.set_ylabel(f"J{j} position (rad)")
            q.ticklabel_format(axis="y", style="plain", useOffset=False)
            lower = min(float(np.min(c[stem + "q_ref_rad"])), float(np.min(c[stem + "q_rad"])))
            upper = max(float(np.max(c[stem + "q_ref_rad"])), float(np.max(c[stem + "q_rad"])))
            if upper - lower < 0.1:
                center = 0.5 * (lower + upper)
                q.set_ylim(center - 0.05, center + 0.05)
            if smc:
                tau.plot(t,c[stem+'smc_tau_requested_Nm'],color='#1565c0',linestyle='--',linewidth=.9,label='Requested torque')
                tau.plot(t,c[stem+'smc_tau_equivalent_Nm'],color='#757575',linewidth=.6,label='Model/equivalent')
            else:
                tau.plot(t, c[stem + "tau_pd_Nm"], color="#757575", linewidth=0.8, label="PD actuator")
                tau.plot(t, c[stem + "tau_ff_Nm"], color="#2e7d32", linewidth=0.8, label="Gravity/Coriolis FF")
            tau.plot(t, c[stem + "tau_cmd_Nm"], color="#d32f2f", linewidth=0.8, label="Total actuator + FF")
            tau.set_ylabel(f"J{j} torque (N m)")
        axes[0, 0].legend(loc="best", fontsize=8)
        axes[0, 1].legend(loc="best", fontsize=8)
        shade_waits(axes, intervals)
        fig.text(0.5, 0.012, f"Original C++ recording: {1 / manifest['timestep_s']:.0f} Hz, {manifest['rows']:,} rows. "
                 "Grey regions include planning/checking/initialization; holding signals are recorded too.", ha="center")
        fig.subplots_adjust(top=0.95, bottom=0.055, hspace=0.23, wspace=0.18)
        save(fig, directory, side + "_control_signals")

    fig, axes = plt.subplots(6, 2, figsize=(17, 16), sharex=True)
    fig.suptitle("Both arms — tracking errors and measured joint velocities", fontsize=16, weight="bold")
    for j in range(1, 7):
        for side, color in (("left", "#d32f2f"), ("right", "#d32f2f")):
            stem = f"{side}_j{j}_"
            style = "--" if side == "right" else "-"
            axes[j - 1, 0].plot(t, c[stem + "q_ref_rad"] - c[stem + "q_rad"], color=color, linewidth=0.8, linestyle=style, label=side)
            axes[j - 1, 1].plot(t, c[stem + "dq_rad_s"], color=color, linewidth=0.8, linestyle=style, label=side)
        axes[j - 1, 0].set_ylabel(f"J{j} error (rad)")
        axes[j - 1, 1].set_ylabel(f"J{j} velocity (rad/s)")
    axes[0, 0].legend(); axes[0, 1].legend()
    shade_waits(axes, intervals)
    fig.subplots_adjust(top=0.95, bottom=0.05, hspace=0.25, wspace=0.18)
    save(fig, directory, "tracking_and_velocity")

    fig, axes = plt.subplots(4, 1, figsize=(16, 11), sharex=True)
    fig.suptitle("Gripper commands and observed parallel arm motion — full duration", fontsize=16, weight="bold")
    speed = {}
    for side, color in (("left", "#d32f2f"), ("right", "#d32f2f")):
        style = "--" if side == "right" else "-"
        axes[0].plot(t, c[side + "_gripper_ctrl_0_255"], color="#1565c0", linewidth=1, linestyle=style, label=side)
        axes[1].plot(t, c[side + "_gripper_driver_q_rad"], color=color, linewidth=1, linestyle=style, label=side)
        speed[side] = np.sqrt(sum(c[f"{side}_j{j}_dq_rad_s"] ** 2 for j in range(1, 7)))
        axes[2].plot(t, speed[side], color=color, linewidth=1, linestyle=style, label=side)
    active = (c["left_motion_active"] > 0.5) & (c["right_motion_active"] > 0.5)
    moving = active & (speed["left"] > 0.01) & (speed["right"] > 0.01)
    axes[3].step(t, active.astype(int), where="post", label="Both arm actions active", color="#7955aa", linewidth=1)
    axes[3].step(t, moving.astype(int), where="post", label="Both velocity norms > 0.01 rad/s", color="#399765", linestyle="--", linewidth=1)
    axes[0].set_ylabel("Gripper ctrl (0..255)")
    axes[1].set_ylabel("Driver angle (rad)")
    axes[2].set_ylabel("Joint velocity norm (rad/s)")
    axes[3].set_ylabel("State (0/1)")
    for ax in axes:
        ax.legend(loc="upper right", fontsize=8)
    shade_waits(axes, intervals)
    fig.subplots_adjust(top=0.93, bottom=0.065, hspace=0.25)
    save(fig, directory, "gripper_and_parallel_motion")
    summary = {"rows": len(t), "sample_rate_hz": 1 / manifest["timestep_s"],
               "first_time_s": float(t[0]), "last_time_s": float(t[-1]),
               "duration_sim_s": float(t[-1] - t[0]), "recording_status": manifest["status"],
               "missing_physics_samples": 0,
               "both_arms_action_seconds": float(np.sum(active[:-1] * np.diff(t))),
               "both_arms_moving_seconds": float(np.sum(moving[:-1] * np.diff(t))),
               "controller":manifest.get('controller','pd'),
               "notes": ["All plots use saved 500 Hz physics samples, including holds and gripper phases.",
                         ("SMC arm ctrl is commanded torque in Nm; angle references are recorded separately." if smc else
                          "ctrl is a position reference in radians for arm actuators, not a torque input."),
                         ("SMC total torque is direct motor torque; no separate arm bias injection or native PD." if smc else
                          "Total arm torque is actuator PD generalized torque plus applied gravity/Coriolis feedforward."),
                         "Gripper actuator-force units follow the upstream tendon model; aperture is only an estimate."]}
    (directory / "signal_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    if "aux_left_spindle_joint_position" in c:
        plot_assembly(directory, c)
    return summary

def plot_assembly(directory, data):
    t=data['time_s']
    fig,axes=plt.subplots(4,2,figsize=(16,12),sharex=True)
    for c,side in enumerate(('left','right')):
        prefix='aux_'+side+'_spindle_joint_'
        axes[0,c].plot(t,data[prefix+'reference']/(2*np.pi),'--',color='#1565c0',label='Setpoint')
        axes[0,c].plot(t,data[prefix+'position']/(2*np.pi),color='#d32f2f',label='Actual')
        axes[0,c].set_title(side+' spindle');axes[0,c].set_ylabel('Turns');axes[0,c].legend()
        axes[1,c].plot(t,data[prefix+'actuator_force'],color='#d32f2f');axes[1,c].set_ylabel('Spindle torque [Nm]')
        for i in range(1,4):
            p=f'aux_bolt_{side}_{i}_'
            axes[2,c].plot(t,1000*data[p+'depth_position'],color='#d32f2f',linestyle=('-', '--', ':')[i-1],label=f'bolt {i}')
            residual=data[p+'depth_position']-.004*data[p+'rotation_position']/(2*np.pi)
            axes[3,c].plot(t,1000*residual,color='#d32f2f',linestyle=('-', '--', ':')[i-1],label=f'bolt {i}')
        axes[2,c].axhline(20,color='#1565c0',linestyle='--',linewidth=.8)
        axes[2,c].set_title('Fixture '+side+' column (bolt IDs)')
        axes[2,c].set_ylabel('Insertion depth [mm]');axes[2,c].legend()
        axes[3,c].set_ylabel('Helix constraint error [mm]');axes[3,c].set_xlabel('Simulation time [s]')
    for ax in axes.flat:ax.grid(alpha=.25)
    fig.suptitle('Bolt assembly — full 500 Hz data; reduced helical thread model')
    fig.tight_layout()
    for ext in ('png','pdf'):fig.savefig(directory/('assembly_signals.'+ext),dpi=150)
    plt.close(fig)



if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Plot saved control_signals.csv and validate its 500 Hz time axis")
    parser.add_argument("directory", type=Path)
    parser.add_argument("--output", type=Path, help="Save plots in this folder while reading data from directory")
    args = parser.parse_args()
    print(json.dumps(plot_recording(args.directory, args.output), indent=2))
