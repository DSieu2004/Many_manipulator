#!/usr/bin/env python3
"""Figures, tables and numbers of the paper, from results/quad_arm_conveyor/four_arm_sorting.

    .venv/bin/python papers/quad_arm_conveyor/prepare_summary_figures.py
The results themselves are produced by src/four_arm_sorting/scripts/paper_runs.py.
"""
import csv
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
FIG = HERE / "figures"
RES = ROOT / "results/quad_arm_conveyor/four_arm_sorting"
INK, MUTED, GRID = "#191919", "#555555", "#e6e6e6"
BLUE, RED, NAVY = "#257de0", "#d62728", "#0b2a4f"      # paper palette: red and blue, gray for guides
ONE, TWO = 3.45, 7.12      # IEEE column and page width, inches
BASE = (0.15, 1.5)         # belt speed, feed interval of the baseline
SPEEDS = {0.10: ("#9cc6f5", "o"), 0.15: ("#257de0", "s"), 0.20: ("#17559c", "^"), 0.25: ("#0b2a4f", "D")}

plt.rcParams.update({
    "font.family": ["Liberation Sans", "DejaVu Sans"], "font.size": 8, "axes.labelsize": 8, "xtick.labelsize": 7.5,
    "ytick.labelsize": 7.5, "legend.fontsize": 7.5, "axes.titlesize": 8, "axes.titlelocation": "left",
    "axes.edgecolor": MUTED, "axes.labelcolor": INK, "xtick.color": INK, "ytick.color": INK, "text.color": INK,
    "axes.linewidth": .7, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "axes.axisbelow": True,
    "grid.color": GRID, "grid.linewidth": .6, "legend.frameon": False, "lines.linewidth": 1.3, "pdf.fonttype": 42,
})


def save(fig, name):
    fig.savefig(FIG / f"{name}.pdf")     # exact figure size, so 8 pt stays 8 pt in print
    plt.close(fig)


def spread(values):
    v = np.asarray(values, float)
    return v.mean(), v.mean() - v.min(), v.max() - v.mean()


def lost(run):
    return 100 * (run["rejected"] + run["dropped"]) / run["spawned"]


JOINTS = ("Shoulder pan", "Shoulder lift", "Elbow", "Wrist 1", "Wrist 2", "Wrist 3")


def joint_signals():
    """Time series of one arm under a 5-kg load and pushes: {law: {column: array}}, first 10 s."""
    rows = [r for r in csv.DictReader(open(RES / "controller_signals.csv")) if float(r["time_s"]) <= 10]
    out = {}
    for law in ("4", "3"):
        g = [r for r in rows if r["controller"] == law]
        out[law] = {k: np.array([float(r[k]) for r in g]) for k in g[0] if k != "case"}
    return out


def six_joints(name, unit, draw):
    fig, axs = plt.subplots(2, 3, figsize=(TWO, 2.65), sharex=True)
    for i, ax in enumerate(axs.flat):
        draw(ax, i + 1)
        ax.set_title(f"({'abcdef'[i]}) {JOINTS[i]}")
        ax.set_xlim(0, 10)
    for ax in axs[1]:
        ax.set_xlabel("Time (s)")
    for ax in axs[:, 0]:
        ax.set_ylabel(unit)
    fig.legend(*axs.flat[0].get_legend_handles_labels(), ncol=2, loc="upper center")
    fig.subplots_adjust(left=.07, right=.99, top=.83, bottom=.155, wspace=.25, hspace=.4)
    save(fig, name)


def joint_tracking(sig):
    st = sig["3"]

    def draw(ax, i):
        ax.plot(st["time_s"], np.degrees(st[f"q{i}"]), color=BLUE, lw=2, label="Measured (super-twisting)")
        ax.plot(st["time_s"], np.degrees(st[f"qd{i}"]), color=RED, lw=.9, ls=(0, (3, 2)), label="Reference")

    six_joints("joint_tracking", "Angle (deg)", draw)


def joint_errors(sig):
    def draw(ax, i):
        for law, label, color in (("4", "Boundary layer, gains 3", RED), ("3", "Super-twisting", BLUE)):
            d = sig[law]
            ax.plot(d["time_s"], 1e3 * (d[f"q{i}"] - d[f"qd{i}"]), color=color, lw=1, label=label)

    six_joints("joint_errors", "Error (mrad)", draw)


def inside(sig, joint=2, lam=20.0):
    """Sliding variable, integral state, torque and phase plane of one joint (lam: its Lambda)."""
    old, st, i = sig["4"], sig["3"], joint
    fig, axs = plt.subplots(2, 2, figsize=(TWO, 3.0))
    (a, b), (c, d) = axs
    a.plot(st["time_s"], st[f"s{i}"], color=BLUE, lw=1)
    a.set_title("(a) Sliding variable $s$"); a.set_ylabel("$s$ (rad/s)")
    b.plot(st["time_s"], st[f"z{i}"], color=BLUE, lw=1.2)
    b.set_title("(b) Integral state $z$"); b.set_ylabel("$z$ (rad/s$^2$)")
    for g, label, color in ((old, "Boundary layer, gains 3", RED), (st, "Super-twisting", BLUE)):
        c.plot(g["time_s"], g[f"tau{i}"], color=color, lw=1, label=label)
    c.set_title("(c) Joint torque"); c.set_ylabel(r"$\tau$ (N$\cdot$m)")
    for ax in (a, b, c):
        ax.set_xlim(0, 10); ax.set_xlabel("Time (s)")
    e = 1e3 * (st[f"q{i}"] - st[f"qd{i}"])
    d.plot(e, 1e3 * st[f"de{i}"], color=BLUE, lw=.9)
    reach = 1.1 * np.abs(e).max()
    d.plot([-reach, reach], [lam * reach, -lam * reach], color=RED, lw=1, ls=(0, (4, 2)), label="$s=0$")
    d.set_title("(d) Phase plane"); d.set_xlabel("$e$ (mrad)"); d.set_ylabel(r"$\dot e$ (mrad/s)")
    d.legend(loc="upper right")
    c.legend(loc="best")
    fig.subplots_adjust(left=.075, right=.99, top=.92, bottom=.135, wspace=.22, hspace=.75)
    save(fig, "controller_inside")


def separation():
    """Distance between the arms and deviation from the committed motion, around the closest approach of the push study."""
    rows = list(csv.DictReader(open(RES / "burst_response.csv")))
    col = lambda c: np.array([float(r[c]) for r in rows])
    events = json.loads((RES / "burst_events.json").read_text())
    study = json.loads((RES / "cascade_study.json").read_text())
    t = col("time_s")
    t0 = t[np.argmin(col("real_separation_m"))]
    t = t - t0
    stops = [e["time"] - t0 for e in events if e["event"] == "stopped"]
    fig, (a, b, c) = plt.subplots(1, 3, figsize=(TWO, 2.2), gridspec_kw={"width_ratios": [1.25, 1.25, .8]})
    a.plot(t, 100 * col("planned_separation_m"), color=BLUE, lw=2.4, label="Committed motions")
    a.plot(t, 100 * col("real_separation_m"), color=RED, lw=1.0, label="Real arms")
    a.axhline(4, color=MUTED, lw=1, ls=(0, (4, 2)))
    a.text(2.9, 4.4, "margin", fontsize=7.5, color=MUTED, ha="right", va="bottom")
    a.set_ylabel("Distance between arms (cm)"); a.set_title("(a) Closest approach"); a.set_ylim(0, 16)
    b.plot(t, 1e3 * col("link_deviation_m"), color=RED)
    b.axhline(40, color=MUTED, lw=1, ls=(0, (4, 2)))
    b.text(-2.9, 41.5, "margin", fontsize=7.5, color=MUTED, ha="left", va="bottom")
    b.set_ylabel("Link deviation (mm)"); b.set_title("(b) Largest of the four arms"); b.set_ylim(0, 47)
    for ax in (a, b):
        ax.set_xlabel("Time from closest approach (s)"); ax.set_xlim(-3, 3)
        for x in stops: ax.axvline(x, color=MUTED, lw=.6, alpha=.6)
    for k, (cm, color) in enumerate(((.02, BLUE), (.04, RED))):
        v = 100 * np.array(sorted(r["actual_arm_distance_in_stop_m"] for r in study if r["cascade_m"] == cm))
        c.scatter(np.full(len(v), k) + np.linspace(-.18, .18, len(v)), v, s=9, color=color, zorder=3)
    c.axhline(4, color=MUTED, lw=1, ls=(0, (4, 2)))
    c.set_xticks([0, 1]); c.set_xticklabels(["2 cm", "4 cm"]); c.set_xlim(-.6, 1.6); c.set_ylim(0, None)
    c.set_xlabel("Stop spreads to"); c.set_ylabel("Real distance in a stop (cm)"); c.set_title("(c) 16 runs each")
    fig.legend(*a.get_legend_handles_labels(), loc="lower left", ncol=2, bbox_to_anchor=(.06, -.01), handlelength=1.6, columnspacing=1.5)
    fig.subplots_adjust(left=.065, right=.995, top=.91, bottom=.3, wspace=.42)
    save(fig, "separation")


def deviation():
    """Share of the time the largest link deviation is above a given value."""
    rows = list(csv.DictReader(open(RES / "deviation_distribution.csv")))
    col = lambda c: np.array([float(r[c]) for r in rows])
    x = col("deviation_mm")
    fig, a = plt.subplots(figsize=(ONE, 2.05))
    for key, color, label in (("share_above_steady", BLUE, "Steady operation"), ("share_above_pushed", RED, "With pushes")):
        y = col(key)
        keep = y > 0
        a.plot(x[keep], 100 * y[keep], color=color, label=label)
    a.axvline(40, color=MUTED, lw=1, ls=(0, (4, 2)))
    a.text(37, 1.4e-3, "margin", fontsize=7.5, color=MUTED, ha="right", va="bottom", rotation=90)
    a.set_xscale("log"); a.set_yscale("log"); a.set_xlim(.05, 100); a.set_ylim(5e-3, 130)
    a.set_xlabel("Largest link deviation from the committed motion (mm)"); a.set_ylabel("Time above (%)")
    a.legend(loc="upper right", borderaxespad=.2, handlelength=1.4)
    fig.subplots_adjust(left=.15, right=.98, top=.97, bottom=.2)
    save(fig, "deviation")


def main():
    runs = json.loads((RES / "sorting_runs.json").read_text())
    single = json.loads((RES / "single_process_run.json").read_text())
    data = json.loads((RES / "timeline.json").read_text())

    def select(mode, arms, speed, period):
        out = [r for r in runs if (r["reservation"], r["arms"], r["belt_speed_m_s"], r["spawn_period_s"]) == (mode, arms, speed, period)]
        if len(out) != 3 or any(r["sim_s"] < 599.9 for r in out):
            raise ValueError(f"expected three complete runs for {mode} {arms} {speed} {period}")
        return out

    separation(); deviation()
    sig = joint_signals()
    joint_tracking(sig); joint_errors(sig); inside(sig)

    def pm(values, digits=1):
        return f"{np.mean(values):.{digits}f}"

    rows = []
    for speed in SPEEDS:
        for n, period in enumerate((1.5, 1.3, 1.2, 1.1)):
            g = select("time", "abcd", speed, period)
            cell = f"\\multirow{{4}}{{*}}{{{speed:.2f}}}" if n == 0 else ""
            rows.append(f"{cell} & {period:.1f} & {sum(r['spawned'] for r in g)} & {sum(r['sorted_right'] for r in g)} & "
                        f"{sum(r['rejected'] for r in g)} & {sum(r['left_in_cell'] for r in g)} & "
                        f"{pm([r['items_per_min'] for r in g])} & {pm([lost(r) for r in g])} & "
                        f"{100 * np.mean([r['fraction_0_to_4_arms_moving'][4] for r in g]):.0f} \\\\")
        rows.append("\\midrule" if speed != 0.25 else "\\bottomrule")
    (HERE / "sorting_rows.tex").write_text("\n".join(rows) + "\n")

    rows = []
    for arms, period in (("a", 1.1), ("ac", 1.1), ("abc", 1.1), ("abcd", 1.1), ("abcd", 1.2), ("abcd", 1.3), ("abcd", 1.5)):
        t, s = select("time", arms, .15, period), select("swept", arms, .15, period)
        rows.append(f"{len(arms)} & {period:.1f} & {pm([r['items_per_min'] for r in t])} & {pm([r['items_per_min'] for r in s])} & "
                    f"{pm([lost(r) for r in t])} & {pm([lost(r) for r in s])} & "
                    f"{np.mean([r['plan_ms_mean'] for r in t]):.0f} & {np.mean([r['plan_ms_mean'] for r in s]):.0f} \\\\")
    (HERE / "reservation_rows.tex").write_text("\n".join(rows + ["\\bottomrule"]) + "\n")

    law = {"old SMC (16/12/8)": "Boundary layer, gains 1", "old SMC (20/20/8)": "Boundary layer, gains 2",
           "boundary SMC with new gains": "Boundary layer, gains 3",
           "new without integral": "Super-twisting, $z=0$", "new super-twisting": "Super-twisting"}
    case = {"no load": "None", "2 kg unknown": "2-kg load", "5 kg unknown": "5-kg load", "push 60 N": "60-N push", "5 kg + push 60 N": "Load and push"}
    ctl = {(r["case"], r["controller"]): r for r in csv.DictReader(open(RES / "controller_comparison.csv"))}
    rows = []
    for c in case:
        for n, l in enumerate(law):
            r = ctl[c, l]
            rows.append(f"{case[c] if n == 0 else ''} & {law[l]} & {float(r['tcp_mean_mm']):.2f} & {float(r['tcp_peak_mm']):.1f} & "
                        f"{float(r['torque_step_rms_pct']):.2f} \\\\")
        rows.append("\\addlinespace[1pt]")
    (HERE / "controller_rows.tex").write_text("\n".join(rows[:-1] + ["\\bottomrule"]) + "\n")

    names = {"steady": "None", "pushed arms": "Three pushes", "failed grasps": "Two failed grasps",
             "one arm out of service": "Arm C out of service", "belt stops and restarts": "Belt stop and restart"}
    rows = []
    for line in (RES / "fault_test.txt").read_text().splitlines():
        m = re.match(r"(ok|FAIL)\s+(.*?)\s+sorted (\d+) wrong (\d+) rejected (\d+) missed \d+ stops (\d+)", line)
        if m:
            if m[1] != "ok":
                raise ValueError(f"fault test failed: {line}")
            rows.append(f"{names[m[2]]} & {m[3]} & {m[5]} & {m[4]} & {m[6]} & 0 \\\\")    # "ok" requires zero contacts
    (HERE / "fault_rows.tex").write_text("\n".join(rows + ["\\bottomrule"]) + "\n")

    base = select("time", "abcd", *BASE)
    ours = [r for r in runs if r["reservation"] == "time" and r["arms"] == "abcd"]
    best = max(((v, p) for v in SPEEDS for p in (1.5, 1.3, 1.2, 1.1)), key=lambda k: np.mean([r["items_per_min"] for r in select("time", "abcd", *k)]))
    top = select("time", "abcd", *best)
    sep = np.asarray(data["separation"])[:, 1]
    one = json.loads((RES / "single_process_run.json").read_text())
    devrows = list(csv.DictReader(open(RES / "deviation_distribution.csv")))
    dev_at = lambda mm, key: next(float(r[key]) for r in devrows if float(r["deviation_mm"]) >= mm - 1e-6)
    casc = json.loads((RES / "cascade_study.json").read_text())
    casc2 = [r for r in casc if r["cascade_m"] == .02]
    casc4 = [r for r in casc if r["cascade_m"] == .04]
    macros = {
        "RunsAll": len(runs), "RunsSweep": len(ours), "Spawned": f"{sum(r['spawned'] for r in base):,}", "Right": f"{sum(r['sorted_right'] for r in base):,}",
        "Left": sum(r["left_in_cell"] for r in base), "Rejected": sum(r["rejected"] for r in base), "Rate": pm([r["items_per_min"] for r in base]),
        "FourMoving": pm([100 * r["fraction_0_to_4_arms_moving"][4] for r in base]),
        "ThreeMoving": pm([100 * sum(r["fraction_0_to_4_arms_moving"][3:]) for r in base]),
        "Cycle": pm([sum(sum(r["busy_fraction"]) * r["sim_s"] for r in base) / sum(r["picks"] for r in base)]),
        "AllRight": f"{sum(r['sorted_right'] for r in ours):,}", "AllWrong": sum(r["sorted_wrong"] for r in runs), "AllDropped": sum(r["dropped"] for r in runs),
        "AllContacts": sum(r["robot_contact_steps"] for r in runs), "FalseStops": sum(r["contact_stops"] for r in runs), "AllStops": sum(r["contact_stops"] for r in ours), "StopRuns": sum(r["contact_stops"] > 0 for r in ours),
        "MinSep": f"{100 * min(r['min_arm_clearance_m'] for r in ours):.1f}",
        "CascRuns": len(casc2), "CascBelow": sum(r["min_clearance_in_stop_m"] < .03995 for r in casc2),
        "CascMin": f"{100 * min(r['min_clearance_in_stop_m'] for r in casc2):.1f}",
        "CascRateTwo": pm([r["items_per_min"] for r in casc2]), "CascRateFour": pm([r["items_per_min"] for r in casc4]),
        "ActMin": f"{100 * one['actual_arm_distance_min_m']:.1f}", "DevFreeMax": f"{1e3 * one['link_deviation_free_max_m']:.1f}", "DevFreeRms": f"{1e3 * one['link_deviation_free_rms_m']:.1f}",
        "CascActMin": f"{100 * min(r['actual_arm_distance_in_stop_m'] for r in casc4):.1f}", "CascActBelow": sum(r["actual_arm_distance_in_stop_m"] < .03995 for r in casc4),
        "CascDevStop": f"{1e3 * max(r['link_deviation_stop_max_m'] for r in casc4):.0f}",
        "DevOneMm": f"{100 * dev_at(1.0, 'share_above_steady'):.0f}", "DevTenMm": f"{100 * dev_at(10.0, 'share_above_pushed'):.1f}",
        "DevSteadyEnd": f"{min(float(r['deviation_mm']) for r in devrows if float(r['share_above_steady']) == 0):.0f}",
        "CascContacts": sum(r["robot_contact_steps"] for r in casc2 + casc4),
        "BestRate": pm([r["items_per_min"] for r in top]), "BestLost": pm([lost(r) for r in top]), "BestSpeed": f"{best[0]:.2f}", "BestFeed": f"{best[1]:.1f}",
        "MidRate": pm([r["items_per_min"] for r in select("time", "abcd", .15, 1.3)]), "MidLost": pm([lost(r) for r in select("time", "abcd", .15, 1.3)]),
        "PlanMean": f"{single['plan_ms_mean']:.1f}", "PlanMax": f"{single['plan_ms_max']:.0f}", "DecisionMax": f"{single['decision_ms_max']:.0f}",
        "WindowClose": f"{100 * np.mean(sep < .10):.0f}",
    }
    for mode, tag in (("time", "Time"), ("swept", "Swept")):
        for arms, word in (("a", "One"), ("ac", "Two"), ("abc", "Three"), ("abcd", "Four")):
            macros[f"{tag}{word}"] = pm([r["items_per_min"] for r in select(mode, arms, .15, 1.1)])
        macros[f"{tag}LostFour"] = pm([lost(r) for r in select(mode, "abcd", .15, 1.1)])
    macros["Scaling"] = f"{float(macros['TimeFour']) / float(macros['TimeOne']):.2f}"
    # What the sorting runs themselves show about grasping and tracking.
    macros.update({
        "Picks": f"{sum(r['picks'] for r in runs):,}", "Missed": sum(r["missed"] for r in runs), "Aborted": sum(r["aborted"] for r in runs),
        "RunTrackRms": f"{1e3 * np.mean([r['tracking_rms_rad'] for r in runs]):.2f}",
        "RunTrackPeak": f"{1e3 * max(r['tracking_peak_rad'] for r in runs):.0f}",
        "RunTorque": f"{100 * max(r['peak_torque_ratio'] for r in runs):.0f}",
    })
    assert sum(r["saturated_updates"] for r in runs) == 0    # the text says no torque was ever clipped
    assert all(re.fullmatch("[A-Za-z]+", k) for k in macros)
    (HERE / "sorting_metrics.tex").write_text("% Generated by prepare_summary_figures.py\n" + "".join(f"\\newcommand{{\\{k}}}{{{v}}}\n" for k, v in macros.items()))
    print(json.dumps(macros, indent=1))


if __name__ == "__main__":
    main()
