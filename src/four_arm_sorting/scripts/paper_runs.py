#!/usr/bin/env python3
"""Run every experiment of the paper and store compact results in results/quad_arm_conveyor/four_arm_sorting.

  paper_runs.py [--jobs N]       78 sorting runs of 600 s (over an hour), then everything below
  paper_runs.py --collect        reuse the finished sorting runs in reports/four_arm_sorting/paper
Figures and tables are made from the stored results by papers/quad_arm_conveyor/prepare_summary_figures.py.
"""
import argparse
import csv
import json

import numpy as np
import pathlib
import random
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

ROOT = pathlib.Path(__file__).resolve().parents[3]
RAW = ROOT / 'reports/four_arm_sorting/paper'
OUT = ROOT / 'results/quad_arm_conveyor/four_arm_sorting'
SCENE = ROOT / 'install/dual_arm_mujoco/share/dual_arm_mujoco/models/conveyor_scene.xml'
BUILD = ROOT / 'build/four_arm_sorting'
CREWS = ('a', 'ac', 'abc', 'abcd')       # arms in service; the others stand still beside the belt


def jobs():
    """(reservation, arms, belt speed, feed interval, seed)"""
    for seed in (1, 2, 3):
        for speed in (.15, .10, .20, .25):
            for period in (1.5, 1.3, 1.2, 1.1):
                yield 'time', 'abcd', speed, period, seed
        for arms in CREWS[:3]:
            yield 'time', arms, .15, 1.1, seed
    for seed in (1, 2, 3):
        for period in (1.5, 1.3, 1.2, 1.1):
            yield 'swept', 'abcd', .15, period, seed
        for arms in CREWS[:3]:
            yield 'swept', arms, .15, 1.1, seed


def name(job):
    return '{}_{}_v{:.2f}_p{:.1f}_s{}.json'.format(*job)


def bench(*args):
    subprocess.run([BUILD / 'sorting_bench', '--scene', SCENE, *map(str, args)], check=True, stdout=subprocess.DEVNULL)


def sort(job):
    mode, arms, speed, period, seed = job
    out = [x for a in 'abcd' if a not in arms for x in ('--fault', f'0:stuck:{a}')]
    bench('--reservation', mode, '--belt-speed', speed, '--spawn-period', period, '--seed', seed, '--seconds', 600,
          *out, '--summary', RAW / name(job))


def output(program, *args):
    return subprocess.run([BUILD / program, SCENE, *args], check=True, capture_output=True, text=True).stdout


def recorded(folder, columns, start, end, every):
    with open(folder / 'signals.csv') as f:
        rows = csv.DictReader(f)
        return [[round(float(r[c]), 4) for c in columns] for i, r in enumerate(rows)
                if start <= float(r['time_s']) <= end and i % every == 0]


def pushes(pattern):
    """Four bursts per run; each burst pushes three different arms within 1.2 s."""
    r = random.Random(500 + pattern)
    events = []
    for b in range(4):
        t0 = 15 + 25 * b + r.uniform(0, 8)
        for a in r.sample('abcd', 3):
            events.append((t0 + r.uniform(0, 1.2), a, r.choice([-1, 1]) * r.choice([300, 400])))
    return [x for t, a, v in sorted(events) for x in ('--fault', f'{t:.2f}:push:{a}:{v}')]


def cascade_study():
    """16 push patterns of 120 s, with the protective stop spreading to arms within 2 cm or 4 cm of the stopped one."""
    folder = RAW / 'cascade'
    folder.mkdir(exist_ok=True)
    jobs = [(p, c) for p in range(16) for c in (0.02, 0.04)]

    def one(job):
        p, c = job
        out = folder / f'c{c}_p{p}.json'
        if not out.exists():
            bench('--belt-speed', .15, '--spawn-period', 1.0, '--seed', p + 1, '--seconds', 120, '--cascade', c, *pushes(p), '--summary', out)
        return {'cascade_m': c, 'pattern': p, **json.loads(out.read_text())}
    with ThreadPoolExecutor(8) as pool:
        rows = list(pool.map(one, jobs))
    keep = ('cascade_m', 'pattern', 'stops', 'contact_stops', 'min_clearance_in_stop_m', 'robot_contact_steps', 'sorted_right', 'sorted_wrong', 'rejected', 'dropped', 'items_per_min',
            'link_deviation_free_max_m', 'link_deviation_free_rms_m', 'link_deviation_stop_max_m', 'actual_arm_distance_min_m', 'actual_arm_distance_in_stop_m')
    (OUT / 'cascade_study.json').write_text(json.dumps([{k: r[k] for k in keep} for r in rows], indent=1) + '\n')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--jobs', type=int, default=8)
    p.add_argument('--collect', action='store_true')
    a = p.parse_args()
    RAW.mkdir(parents=True, exist_ok=True)
    OUT.mkdir(parents=True, exist_ok=True)
    if not a.collect:
        with ThreadPoolExecutor(a.jobs) as pool:
            list(pool.map(sort, jobs()))
    runs = []
    for job in jobs():
        if not (RAW / name(job)).exists():
            sys.exit(f'missing run {name(job)}')
        runs.append({'reservation': job[0], 'arms': job[1], **json.loads((RAW / name(job)).read_text())})
    (OUT / 'sorting_runs.json').write_text(json.dumps(runs, indent=1) + '\n')
    cascade_study()

    (OUT / 'library_test.txt').write_text(output('test_core'))
    (OUT / 'fault_test.txt').write_text(output('test_cell'))
    (OUT / 'controller_comparison.csv').write_text(output('controller_bench', str(RAW / 'controller_trace.csv'), str(RAW / 'controller_signals.csv')))
    # joint signals of the hardest case, for super-twisting (3) and the boundary-layer law with the same gains (4)
    with open(RAW / 'controller_signals.csv') as f, open(OUT / 'controller_signals.csv', 'w') as g:
        keep = [r for r in csv.reader(f) if r[0] == 'case' or (r[0] == '5 kg + push 60 N' and r[1] in ('3', '4'))]
        csv.writer(g, lineterminator='\n').writerows(keep)
    with open(RAW / 'controller_trace.csv') as f, open(OUT / 'controller_trace.csv', 'w') as g:
        keep = [r for r in csv.reader(f) if r[0] in ('case', '5 kg unknown', 'push 60 N')]
        csv.writer(g, lineterminator='\n').writerows(keep)


    # The closest approach of the real arms in the push study (4 cm spreading): distances and deviation around it.
    study = json.loads((OUT / 'cascade_study.json').read_text())
    worst = min((r for r in study if r['cascade_m'] == 0.04), key=lambda r: r['actual_arm_distance_in_stop_m'])['pattern']
    bench('--belt-speed', .15, '--spawn-period', 1.0, '--seed', worst + 1, '--seconds', 120, '--cascade', 0.04, *pushes(worst), '--record', RAW / 'burst')
    with open(RAW / 'burst/signals.csv') as f:
        rows = [(float(r['time_s']), float(r['min_separation_m']), float(r['real_separation_m']), float(r['link_deviation_m'])) for r in csv.DictReader(f)]
    t0 = min(rows, key=lambda r: r[2])[0]
    with open(OUT / 'burst_response.csv', 'w') as g:
        w = csv.writer(g, lineterminator='\n')
        w.writerow(['time_s', 'planned_separation_m', 'real_separation_m', 'link_deviation_m'])
        w.writerows([[round(x, 5) for x in r] for r in rows if t0 - 3 <= r[0] <= t0 + 3])
    events = [e for e in map(json.loads, open(RAW / 'burst/events.jsonl')) if e['event'] in ('fault', 'contact', 'stopped', 'recovered') and t0 - 3 <= e['time'] <= t0 + 3]
    (OUT / 'burst_events.json').write_text(json.dumps(events, indent=1) + '\n')

    # How far the real arms are from their committed motions: share of the time above each deviation, in steady operation and with pushes.
    bench('--belt-speed', .15, '--spawn-period', 1.0, '--seed', worst + 1, '--seconds', 120, '--cascade', 0.04, '--record', RAW / 'steady')
    def deviations(folder):
        with open(folder / 'signals.csv') as f:
            return np.array([float(r['link_deviation_m']) for r in csv.DictReader(f) if float(r['time_s']) > 5])
    steady, pushed = deviations(RAW / 'steady'), deviations(RAW / 'burst')
    with open(OUT / 'deviation_distribution.csv', 'w') as g:
        w = csv.writer(g, lineterminator='\n')
        w.writerow(['deviation_mm', 'share_above_steady', 'share_above_pushed'])
        for x in np.logspace(-2, 2, 81):
            w.writerow([round(x, 5), float(np.mean(1e3 * steady > x)), float(np.mean(1e3 * pushed > x))])

    # Who does what and how far apart the arms are, in steady operation.
    bench('--belt-speed', .15, '--spawn-period', 1.5, '--seed', 1, '--seconds', 160, '--record', RAW / 'timeline')
    events = [json.loads(line) for line in open(RAW / 'timeline/events.jsonl')]
    window = (100, 130)
    separation = recorded(RAW / 'timeline', ['time_s', 'min_separation_m'], *window, 5)
    picks = [e for e in events if e['event'] == 'picked' and e['release'] > window[0] - 5 and e['start'] < window[1]]
    (OUT / 'timeline.json').write_text(json.dumps({'window_s': window, 'picks': picks, 'separation': separation}) + '\n')

    # A push on the forearm of arm B, and the response of the observer and of all arms.
    bench('--belt-speed', .15, '--spawn-period', 1.5, '--seconds', 30, '--fault', '25:push:b:300', '--record', RAW / 'push')
    columns = ['time_s'] + [f'b_ext{i}' for i in range(1, 7)] + [f'{k}_dq{i}' for k in 'abcd' for i in range(1, 7)]
    with open(OUT / 'push_response.csv', 'w') as g:
        w = csv.writer(g, lineterminator='\n')
        w.writerow(columns)
        w.writerows(recorded(RAW / 'push', columns, 24.5, 28.5, 1))
    events = [e for e in map(json.loads, open(RAW / 'push/events.jsonl')) if e['event'] in ('fault', 'contact', 'stopped', 'recovered')]
    (OUT / 'push_events.json').write_text(json.dumps(events, indent=1) + '\n')

    # Planning time of one cell running alone on the CPU.
    bench('--belt-speed', .15, '--spawn-period', 1.5, '--seed', 1, '--seconds', 600, '--summary', OUT / 'single_process_run.json')


if __name__ == '__main__':
    main()
