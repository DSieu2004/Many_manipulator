#!/usr/bin/env python3
"""Figures and macro values for the conveyor-cell paper, from results/quad_arm_conveyor and the recorded run.

    MUJOCO_GL=egl .venv/bin/python papers/quad_arm_conveyor/prepare_figures.py reports/conveyor/<run>
"""
import csv
import json
import shutil
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import mujoco as mj  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
FIG = HERE / 'figures'
RES = ROOT / 'results/quad_arm_conveyor'
ARMS = 'abcd'
COLOR = {'a': '#257de0', 'b': '#f47230', 'c': '#00b894', 'd': '#f2a600'}   # categorical slots 1-4
INK, INK2, GRID = '#191919', '#666666', '#e6e6e6'
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 8, 'axes.edgecolor': INK2, 'axes.labelcolor': INK,
                     'xtick.color': INK2, 'ytick.color': INK2, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': .6, 'legend.frameon': False,
                     'lines.linewidth': 1.4, 'savefig.bbox': 'tight', 'savefig.pad_inches': .02})


def load_run(run):
    with open(run / 'control_signals.csv') as s:
        r = csv.reader(s); header = next(r)
        want = ['time_s'] + [f'{a}_j{j}_{f}' for a in ARMS for j in range(1, 7) for f in ('q_rad', 'q_ref_rad', 'dq_rad_s')]
        idx = [header.index(w) for w in want]
        rows = np.array([[float(row[i]) for i in idx] for row in r])
    return {w: rows[:, i] for i, w in enumerate(want)}


TEXT = {
    'vi': {'shared': 'vùng chung\n4 tay', 'arm': 'Tay', 'belt_x': 'Vị trí dọc băng tải x (m)',
           'legs': {'to_belt': 'Home → băng', 'to_bins': 'Băng → thùng', 'to_home': 'Thùng → home'},
           'short': {'to_belt': '→ băng', 'to_bins': '→ thùng', 'to_home': '→ home'},
           'coupled': 'Đồng thời (24 DOF)', 'sequential': 'Tuần tự (A→B→C→D)', 'motion_s': 'Thời gian chuyển động (s)',
           'time': 'Thời gian từ lúc bắt đầu chuyển động (s)', 'mid_home': 'giữa chặng thùng → home'},
    'en': {'shared': 'shared by\nall 4 arms', 'arm': 'Arm', 'belt_x': 'Position along the belt x (m)',
           'legs': {'to_belt': 'Home → belt', 'to_bins': 'Belt → bins', 'to_home': 'Bins → home'},
           'short': {'to_belt': '→ belt', 'to_bins': '→ bins', 'to_home': '→ home'},
           'coupled': 'Simultaneous (24 DOF)', 'sequential': 'Sequential (A→B→C→D)', 'motion_s': 'Motion time (s)',
           'time': 'Time since motion start (s)', 'mid_home': 'mid-way bins → home'},
}


def main(run, lang='vi'):
    T = TEXT[lang]; SUF = '' if lang == 'vi' else '_' + lang
    FIG.mkdir(exist_ok=True)
    reach = json.loads((RES / 'reach_map.json').read_text())
    planning = json.loads((RES / 'planning.json').read_text())
    execution = json.loads((RES / 'execution_summary.json').read_text())
    layout = json.loads((ROOT / 'src/dual_arm_mujoco/models/conveyor_layout.json').read_text())
    shutil.copy(RES / f'layout{SUF}.png', FIG / f'layout{SUF}.png')

    # ---- Reach intervals along the belt
    fig, ax = plt.subplots(figsize=(3.45, 1.9))
    belt = layout['belt']['x_range']
    shared = [max(reach['full_width_interval_x_m'][a]['grasp'][0] for a in ARMS),
              min(reach['full_width_interval_x_m'][a]['grasp'][1] for a in ARMS)]
    ax.axvspan(*shared, color='#efefef', zorder=0, lw=0)
    ax.text(sum(shared) / 2, 4.55, T['shared'], ha='center', va='center', fontsize=7, color=INK2)
    for k, a in enumerate(ARMS):
        lo, hi = reach['full_width_interval_x_m'][a]['grasp']
        y = 3 - k
        ax.plot([lo, hi], [y, y], color=COLOR[a], lw=5, solid_capstyle='round')
        ax.plot(layout['arms'][a]['base_xyz'][0], y, 'o', ms=6, mfc='white', mec=COLOR[a], mew=1.6)
        ax.text(belt[0] - 0.08, y, f"{T['arm']} {a.upper()}", ha='right', va='center', color=INK, fontsize=8)
    ax.axvline(belt[0], color=INK2, lw=.8, ls='--'); ax.axvline(belt[1], color=INK2, lw=.8, ls='--')
    ax.set_xlim(belt[0] - 0.55, belt[1] + 0.1); ax.set_ylim(-0.6, 5.1)
    ax.set_yticks([]); ax.set_xlabel(T['belt_x'])
    ax.grid(axis='y', visible=False); ax.spines['left'].set_visible(False)
    fig.savefig(FIG / f'reach{SUF}.pdf'); plt.close(fig)

    # ---- Coupled vs sequential per leg
    legs = ['to_belt', 'to_bins', 'to_home']
    names, short = T['legs'], T['short']
    coupled = [planning['coupled'][l]['motion_s'] for l in legs]
    seq = {a: [planning['sequential_baseline'][f'{l}/{a}'] for l in legs] for a in ARMS}
    fig, ax = plt.subplots(figsize=(3.45, 2.0))
    x = np.arange(len(legs)); w = 0.34
    ax.bar(x - w / 2 - 0.01, coupled, w, color='#257de0', zorder=3)
    bottom = np.zeros(len(legs))
    for a in ARMS:
        ax.bar(x + w / 2 + 0.01, seq[a], w, bottom=bottom, color='#b9b9b9' if a in 'ac' else '#8f8f8f',
               edgecolor='white', linewidth=1, zorder=3)
        bottom += seq[a]
    from matplotlib.patches import Patch
    handles = [Patch(color='#257de0', label=T['coupled']), Patch(color='#a5a5a5', label=T['sequential'])]
    for i in range(len(legs)):
        ax.text(x[i] - w / 2, coupled[i] + 0.3, f'{coupled[i]:.1f}', ha='center', fontsize=7, color=INK)
        ax.text(x[i] + w / 2, bottom[i] + 0.3, f'{bottom[i]:.1f}', ha='center', fontsize=7, color=INK)
    ax.set_xticks(x, [names[l] for l in legs]); ax.set_ylabel(T['motion_s'])
    ax.grid(axis='x', visible=False); ax.legend(handles=handles, loc='upper left', fontsize=7, ncol=2)
    ax.set_ylim(0, max(bottom) * 1.35)
    fig.savefig(FIG / f'parallel_vs_sequential{SUF}.pdf'); plt.close(fig)

    # ---- Execution: joint-speed norm and tracking error per arm
    d = load_run(run)
    t = d['time_s']
    speed = {a: np.sqrt(sum(d[f'{a}_j{j}_dq_rad_s'] ** 2 for j in range(1, 7))) for a in ARMS}
    err = {a: np.sqrt(sum((d[f'{a}_j{j}_q_rad'] - d[f'{a}_j{j}_q_ref_rad']) ** 2 for j in range(1, 7))) for a in ARMS}
    start = t[np.argmax(np.vstack([speed[a] > 0.01 for a in ARMS]).any(axis=0))]
    rt = t - start
    keep = (rt > -0.5) & (rt < 14.0)
    fig, axs = plt.subplots(2, 1, figsize=(3.45, 3.1), sharex=True)
    for a in ARMS:
        ls = '-' if a in 'ab' else (0, (3, 2))
        axs[0].plot(rt[keep], speed[a][keep], color=COLOR[a], ls=ls, label=f"{T['arm']} {a.upper()}")
        axs[1].plot(rt[keep], 1e6 * err[a][keep], color=COLOR[a], ls=ls)
    bounds, t0 = [], 0.0
    for l in legs:
        t0 += planning['coupled'][l]['motion_s']; bounds.append(t0); t0 += 0.3
    for ax in axs:
        for b in bounds[:-1]:
            ax.axvline(b + 0.15, color=INK2, lw=.7, ls=':')
    for i, l in enumerate(legs):
        mid = (0 if i == 0 else bounds[i - 1] + 0.3) + planning['coupled'][l]['motion_s'] / 2
        axs[0].text(mid, axs[0].get_ylim()[1] * 1.02, short[l], ha='center', va='bottom', fontsize=7, color=INK2)
    axs[0].set_ylabel('‖q̇‖ (rad/s)'); axs[1].set_ylabel('‖q − q_ref‖ (µrad)')
    axs[1].set_xlabel(T['time'])
    axs[0].legend(ncol=4, loc='upper center', bbox_to_anchor=(0.5, -0.03), fontsize=7, handlelength=1.2,
                  columnspacing=0.8)
    fig.subplots_adjust(hspace=0.45)
    fig.savefig(FIG / f'execution{SUF}.pdf'); plt.close(fig)

    # ---- Snapshots from the recorded state at the end of each leg
    rec = json.loads((run / 'recording.json').read_text())
    m = mj.MjModel.from_xml_path(str(ROOT / 'install/dual_arm_mujoco/share/dual_arm_mujoco/models/conveyor_scene.xml'))
    dd = mj.MjData(m)
    with open(run / 'raw_state.csv') as s:
        r = csv.reader(s); header = next(r)
        qcols = [i for i, h in enumerate(header) if h.startswith('qpos_')]
        raw = np.array([[float(row[0])] + [float(row[i]) for i in qcols] for row in r])
    shots = [('t = 0 s (home)', -0.2)] + [(f'{names[l]} (t = {b:.1f} s)', b) for l, b in zip(legs[:2], bounds[:2])] + \
            [(T['mid_home'], bounds[1] + 0.3 + planning['coupled']['to_home']['motion_s'] / 2)]
    W, H = 900, 640
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    rend = mj.Renderer(m, H, W)
    cam = mj.MjvCamera(); cam.lookat[:] = [0, 0, 0.85]; cam.distance = 3.4; cam.azimuth = 90; cam.elevation = -55
    opt = mj.MjvOption(); opt.geomgroup[3] = 0
    fig, axs = plt.subplots(1, 4, figsize=(7.1, 1.6))
    for ax, (label, tt) in zip(axs, shots):
        row = raw[np.argmin(np.abs(raw[:, 0] - (start + tt)))]
        dd.qpos[:] = row[1:1 + m.nq]; mj.mj_forward(m, dd)
        rend.update_scene(dd, cam, opt); ax.imshow(rend.render()); ax.set_title(label, fontsize=7, color=INK)
        ax.axis('off')
    fig.subplots_adjust(wspace=0.03)
    fig.savefig(FIG / f'snapshots{SUF}.png', dpi=220); plt.close(fig)

    # ---- Macros
    single = [r for a in ARMS for r in planning['single_arm'][a]]
    macros = {
        'SingleOk': f"{sum(r['success'] for r in single)}/{len(single)}",
        'SinglePlanMedian': f"{np.median([r['planning_wall_s'] for r in single]):.2f}",
        'SinglePlanMax': f"{np.max([r['planning_wall_s'] for r in single]):.2f}",
        'CoupledPlanMean': f"{np.mean([planning['coupled'][l]['planning_wall_s'] for l in legs]):.2f}",
        'CoupledTotal': f"{planning['totals']['coupled_motion_s']:.1f}",
        'SequentialTotal': f"{planning['totals']['sequential_motion_s']:.1f}",
        'Speedup': f"{planning['totals']['speedup']:.2f}",
        'MinClearance': f"{min(planning['coupled'][l]['min_validated_clearance_m'] for l in legs) * 100:.1f}",
        'Samples': f"{execution['samples']}", 'SimDuration': f"{execution['sim_duration_s']:.2f}",
        'RTF': f"{execution['real_time_factor']:.3f}", 'AllFour': f"{execution['time_all_four_moving_s']:.2f}",
        'AnyMoving': f"{execution['time_any_moving_s']:.2f}",
        'RmseAll': f"{execution['rmse_all_24_rad'] * 1e6:.1f}",
        'MaxErr': f"{max(execution['max_abs_error_rad'].values()) * 1e6:.1f}",
        'MaxTorque': f"{max(max(v) for v in execution['max_abs_torque_nm'].values()):.1f}",
        'SharedLo': f"{shared[0]:+.2f}", 'SharedHi': f"{shared[1]:+.2f}",
    }
    for leg in legs:
        p = planning['coupled'][leg]
        tag = {'to_belt': 'Belt', 'to_bins': 'Bins', 'to_home': 'Home'}[leg]
        macros[f'Plan{tag}'] = f"{p['planning_wall_s']:.2f}"; macros[f'Motion{tag}'] = f"{p['motion_s']:.2f}"
        macros[f'Clear{tag}'] = f"{p['min_validated_clearance_m'] * 100:.1f}"
        macros[f'Seq{tag}'] = f"{sum(planning['sequential_baseline'][f'{leg}/{a}'] for a in ARMS):.2f}"
    (HERE / 'metrics.tex').write_text(''.join(f'\\newcommand{{\\{k}}}{{{v}}}\n' for k, v in macros.items()))
    print(json.dumps(macros, indent=1))


if __name__ == '__main__':
    for language in ('vi', 'en'):
        main(Path(sys.argv[1]).resolve(), language)
