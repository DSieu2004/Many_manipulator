#!/usr/bin/env python3
"""Feasibility study of the four-arm conveyor sorting cell (no sorting logic yet).

    reach    : static IK reach map of every arm along the belt (MuJoCo DLS IK + collision check)
    plan     : cuRobo single-arm planning to belt/bin targets, and one coupled 24-DOF
               "all four arms move at once" route home -> belt hover -> bins -> home
    execute  : send the coupled route to group_controller of a running simulator (SMC, 500 Hz)
    evaluate : tracking / clearance metrics from the recorded CSV

Results go to results/quad_arm_conveyor/.
"""
import argparse
import csv
import json
import sys
import tempfile
import time
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/dual_arm_mujoco/planner'))
from scene_model import HOME, SceneModel, active_waypoints, arm_names, rotation  # noqa: E402

SCENE = ROOT / 'install/dual_arm_mujoco/share/dual_arm_mujoco/models/conveyor_scene.xml'
LAYOUT = json.loads((ROOT / 'src/dual_arm_mujoco/models/conveyor_layout.json').read_text())
OUT = ROOT / 'results/quad_arm_conveyor'
ARMS = 'abcd'
ITEM_Z = LAYOUT['belt']['top_z'] + 0.03          # item centre on the belt
HOVER_Z = ITEM_Z + 0.12
# Coupled demo: four simultaneous belt hovers, then each arm to one of its bins.
DEMO_HOVER = {'a': (-0.85, 0.10), 'b': (0.55, 0.10), 'c': (-0.55, -0.10), 'd': (0.85, -0.10)}
DEMO_BIN = {'a': 'back_red', 'b': 'back_yellow', 'c': 'front_red', 'd': 'front_yellow'}
VMAX, SPEED = 0.55, 1.0                           # same time scaling as the assembly planner


def home_joints(scene):
    return dict(zip(scene.arm_joint_names, HOME * len(scene.arms)))


# ---------------------------------------------------------------- reach map
def reach(args):
    m = mj.MjModel.from_xml_path(str(SCENE))
    d = mj.MjData(m)
    scene = SceneModel(SCENE, tempfile.mkdtemp())
    joints = home_joints(scene)
    item_bodies = {m.body(n).id for n in scene.object_names}
    xs = np.round(np.arange(-1.55, 1.5501, 0.05), 3)
    ys = (-0.15, 0.0, 0.15)
    result = {}
    for arm in ARMS:
        for n, v in joints.items():
            d.qpos[m.jnt_qposadr[m.joint(n).id]] = v
        mj.mj_forward(m, d)
        site = m.site(f'{arm}_gripper_pinch').id
        target_r = Rotation.from_matrix(d.site_xmat[site].reshape(3, 3))
        names = arm_names(arm)
        qadr = np.array([m.jnt_qposadr[m.joint(n).id] for n in names])
        dofs = np.array([m.jnt_dofadr[m.joint(n).id] for n in names])
        low, high = m.jnt_range[[m.joint(n).id for n in names]].T
        home_q = d.qpos[qadr].copy()
        base = np.array(LAYOUT['arms'][arm]['base_xyz'])
        rows = []
        for z_name, z in (('hover', HOVER_Z), ('grasp', ITEM_Z)):
            for y in ys:
                for x in xs:
                    goal = np.array([x, y, z])
                    ok, best = False, None
                    # Seeds: home, and home with the shoulder pan turned towards the target.
                    pan = np.arctan2(goal[1] - base[1], goal[0] - base[0]) - np.arctan2(-base[1], 0.0)
                    for seed_pan in (0.0, pan):
                        d.qpos[qadr] = home_q
                        d.qpos[qadr[0]] += seed_pan
                        for _ in range(300):
                            mj.mj_kinematics(m, d); mj.mj_comPos(m, d)
                            err = np.r_[goal - d.site_xpos[site],
                                        (target_r * Rotation.from_matrix(d.site_xmat[site].reshape(3, 3)).inv()).as_rotvec()]
                            if np.linalg.norm(err[:3]) < 1e-4 and np.linalg.norm(err[3:]) < 1e-3:
                                break
                            jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
                            mj.mj_jacSite(m, d, jp, jr, site)
                            jac = np.vstack([jp[:, dofs], jr[:, dofs]])
                            dq = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(6), err)
                            d.qpos[qadr] = np.clip(d.qpos[qadr] + np.clip(dq, -.1, .1), low, high)
                        else:
                            continue
                        mj.mj_kinematics(m, d); mj.mj_collision(m, d)
                        hit = False
                        for c in d.contact[:d.ncon]:
                            if c.dist > -0.001:
                                continue
                            b = [int(m.geom_bodyid[g]) for g in (c.geom1, c.geom2)]
                            if any(x in item_bodies for x in b):
                                continue                    # the item to be grasped is expected there
                            if any(m.body(x).name.startswith(arm + '_') for x in b):
                                hit = True; break
                        if not hit:
                            ok, best = True, d.qpos[qadr].copy(); break
                    rows.append({'level': z_name, 'x': float(x), 'y': y, 'reachable': ok})
        result[arm] = rows
        for z_name in ('hover', 'grasp'):
            good = [r['x'] for r in rows if r['level'] == z_name and r['y'] == 0.0 and r['reachable']]
            print(arm, z_name, 'belt-centre x range', (min(good), max(good)) if good else None)
    summary = {}
    for arm, rows in result.items():
        summary[arm] = {}
        for z_name in ('hover', 'grasp'):
            # interval in which all three lateral positions are reachable
            full = [x for x in xs if all(r['reachable'] for r in rows
                                         if r['level'] == z_name and r['x'] == x)]
            summary[arm][z_name] = [float(min(full)), float(max(full))] if full else None
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / 'reach_map.json').write_text(json.dumps({'grid_step_m': 0.05, 'lateral_y_m': ys,
        'hover_z_m': HOVER_Z, 'grasp_z_m': ITEM_Z, 'full_width_interval_x_m': summary, 'points': result}, indent=1))
    print(json.dumps(summary, indent=1))


# ---------------------------------------------------------------- cuRobo planning
def make_planner(scene, sides, joints, objects, cuda_graph=False):
    import torch
    from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
    from curobo.types import JointState
    cfg = MotionPlannerCfg.create(robot=scene.group_robot_config(sides, joints), scene_model=scene.world_config(objects),
                                  collision_cache={'cuboid': 64}, num_ik_seeds=32, num_trajopt_seeds=4,
                                  position_tolerance=.002, orientation_tolerance=.02, use_cuda_graph=cuda_graph,
                                  optimizer_collision_activation_distance=.005)
    planner = MotionPlanner(cfg)
    names = list(planner.joint_names)
    state = JointState.from_position(torch.tensor([[joints[n] for n in names]], device='cuda', dtype=torch.float32),
                                     joint_names=names)
    return planner, names, state


def plan_once(planner, names, start_q, goals, quats):
    import torch
    from curobo.types import GoalToolPose, JointState, Pose
    state = JointState.from_position(torch.tensor([list(start_q)], device='cuda', dtype=torch.float32), joint_names=names)
    poses = {s + '_tcp': Pose(position=torch.tensor([list(goals[s])], device='cuda', dtype=torch.float32),
                              quaternion=torch.tensor([quats[s]], device='cuda', dtype=torch.float32)) for s in goals}
    begin = time.monotonic()
    r = planner.plan_pose(GoalToolPose.from_poses(poses, ordered_tool_frames=planner.tool_frames), state, max_attempts=5)
    torch.cuda.synchronize()
    wall = time.monotonic() - begin
    if r is None or not bool(r.success.any().item()):
        return None, wall
    q = np.vstack([np.asarray(start_q), active_waypoints(r.get_interpolated_plan(), names)])
    dt = float(planner.trajopt_solver.config.interpolation_dt) / SPEED
    dt *= max(1., np.max(np.abs(np.diff(q, axis=0))) / dt / (VMAX * SPEED))
    if len(q) > 2:
        dt *= max(1., np.sqrt(np.max(np.abs(np.diff(q, n=2, axis=0))) / dt ** 2 / 4.))
    return (np.arange(len(q)) * dt, q), wall


def plan(args):
    scene = SceneModel(SCENE, tempfile.mkdtemp())
    joints = home_joints(scene)
    scene.set_joints(joints)
    objects = {n: scene.data.xpos[scene.model.body(n).id].tolist() + [1, 0, 0, 0] for n in scene.object_names}
    tcp_home = {s: scene.tcp(s) for s in ARMS}
    quats = {s: tcp_home[s][1] for s in ARMS}
    drop = {k: scene.data.site_xpos[scene.model.site(b['drop_site']).id].tolist() for k, b in LAYOUT['bins'].items()}
    report = {'single_arm': {}, 'coupled': {}, 'sequential_baseline': {}}

    # 1) Single-arm planning from HOME (others locked at HOME): 15 belt targets + 4 bins per arm.
    for arm in ARMS:
        planner, names, _ = make_planner(scene, (arm,), joints, objects)
        start = [joints[n] for n in names]
        bx = LAYOUT['arms'][arm]['base_xyz'][0]
        side = LAYOUT['arms'][arm]['side']
        goals = {f'belt dx{dx:+.2f} y{y:+.2f}': [bx + dx, y, HOVER_Z]
                 for dx in (-0.45, -0.25, 0, 0.25, 0.45) for y in (-0.15, 0, 0.15)}
        goals.update({'bin ' + k: v for k, v in drop.items() if LAYOUT['bins'][k]['side'] == side})
        rows = []
        plan_once(planner, names, start, {arm: list(goals.values())[0]}, quats)   # warm-up (JIT/kernels)
        for label, g in goals.items():
            path, wall = plan_once(planner, names, start, {arm: g}, quats)
            rows.append({'target': label, 'success': path is not None, 'planning_wall_s': wall,
                         'motion_s': float(path[0][-1]) if path else None})
        report['single_arm'][arm] = rows
        ok = [r for r in rows if r['success']]
        print(arm, f'{len(ok)}/{len(rows)}', 'plan median %.3f s' % np.median([r['planning_wall_s'] for r in rows]))
        planner.destroy() if hasattr(planner, 'destroy') else None
        del planner

    # 2) Coupled 24-DOF route: all four arms move in one plan.
    legs = {'to_belt': {s: [*DEMO_HOVER[s], HOVER_Z] for s in ARMS},
            'to_bins': {s: drop[DEMO_BIN[s]] for s in ARMS},
            'to_home': {s: tcp_home[s][0].tolist() for s in ARMS}}
    planner, names, _ = make_planner(scene, ARMS, joints, objects)
    start = np.array([joints[n] for n in names])
    plan_once(planner, names, start, legs['to_belt'], quats)                       # warm-up
    segments, t0 = [], 0.0
    for leg, goals in legs.items():
        path, wall = plan_once(planner, names, start, goals, quats)
        if path is None:
            raise RuntimeError('Coupled 24-DOF planning failed for ' + leg)
        validation = scene.validate_dual_path(names, path[1], joints, objects)
        report['coupled'][leg] = {'planning_wall_s': wall, 'motion_s': float(path[0][-1]), 'waypoints': len(path[1]),
                                  'min_validated_clearance_m': validation['min_sampled_arm_clearance_m']}
        times = path[0] + t0 if not segments else path[0][1:] + t0
        q = path[1] if not segments else path[1][1:]
        segments.append((times, q)); t0 = float(times[-1]) + 0.3          # 0.3 s gripper dwell slot
        start = path[1][-1]
        print('coupled', leg, report['coupled'][leg])
    times = np.concatenate([s[0] for s in segments]); q = np.vstack([s[1] for s in segments])
    np.savez_compressed(OUT / 'coupled_route.npz', time_s=times, q_ref_rad=q, joint_names=np.array(names))
    del planner

    # 3) Sequential baseline: the same legs, but one arm at a time (others locked where they stand).
    current = dict(joints); total = 0.0
    for leg, goals in legs.items():
        for arm in ARMS:
            planner, names, _ = make_planner(scene, (arm,), current, objects)
            start = [current[n] for n in names]
            path, wall = plan_once(planner, names, start, {arm: goals[arm]}, quats)
            if path is None:
                raise RuntimeError(f'Sequential baseline failed: {leg} {arm}')
            current.update(dict(zip(names, path[1][-1])))
            report['sequential_baseline'][f'{leg}/{arm}'] = float(path[0][-1]); total += float(path[0][-1]) + 0.3
            del planner
    coupled_total = float(times[-1]) + 0.3
    report['totals'] = {'coupled_motion_s': coupled_total, 'sequential_motion_s': total,
                        'speedup': total / coupled_total}
    print(report['totals'])
    (OUT / 'planning.json').write_text(json.dumps(report, indent=1))


# ---------------------------------------------------------------- execution in the simulator
def execute(args):
    import rclpy
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from trajectory_msgs.msg import JointTrajectoryPoint
    data = np.load(OUT / 'coupled_route.npz')
    rclpy.init()
    node = rclpy.create_node('conveyor_feasibility')
    client = ActionClient(node, FollowJointTrajectory, 'group_controller/follow_joint_trajectory')
    if not client.wait_for_server(timeout_sec=60):
        raise RuntimeError('group_controller not available')
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = [str(n) for n in data['joint_names']]
    for t, row in zip(data['time_s'], data['q_ref_rad']):
        ns = round(float(t) * 1e9)
        goal.trajectory.points.append(JointTrajectoryPoint(positions=row.tolist(),
                                      time_from_start=Duration(sec=ns // 10**9, nanosec=ns % 10**9)))
    future = client.send_goal_async(goal); rclpy.spin_until_future_complete(node, future)
    handle = future.result()
    if not handle.accepted:
        raise RuntimeError('trajectory rejected')
    result = handle.get_result_async(); rclpy.spin_until_future_complete(node, result, timeout_sec=float(data['time_s'][-1]) + 30)
    r = result.result()
    print('status', r.status, 'error', r.result.error_code, r.result.error_string)
    node.destroy_node(); rclpy.shutdown()
    if r.status != GoalStatus.STATUS_SUCCEEDED or r.result.error_code != 0:
        sys.exit(1)


def evaluate(args):
    run = Path(args.run).resolve()
    with open(run / 'control_signals.csv') as stream:
        reader = csv.reader(stream); header = next(reader); rows = np.array([[float(v) if v not in ('', 'nan') and i != 2 else 0.0
                                                                             for i, v in enumerate(r)] for r in reader])
    col = {n: i for i, n in enumerate(header)}
    t = rows[:, col['time_s']]
    dt = json.loads((run / 'recording.json').read_text())['timestep_s']
    speed = {a: np.sqrt(sum(rows[:, col[f'{a}_j{j}_dq_rad_s']] ** 2 for j in range(1, 7))) for a in ARMS}
    moving = np.vstack([speed[a] > 0.01 for a in ARMS])
    err = {a: np.vstack([rows[:, col[f'{a}_j{j}_q_rad']] - rows[:, col[f'{a}_j{j}_q_ref_rad']] for j in range(1, 7)]) for a in ARMS}
    sat = sum(int(np.count_nonzero(rows[:, i])) for n, i in col.items() if n.endswith('smc_torque_saturated'))
    torque = {a: [float(np.max(np.abs(rows[:, col[f'{a}_j{j}_tau_cmd_Nm']]))) if f'{a}_j{j}_tau_cmd_Nm' in col else None
                  for j in range(1, 7)] for a in ARMS}
    summary = {'run': run.name, 'samples': len(t), 'sampling_hz': 1 / dt, 'sim_duration_s': float(t[-1] - t[0]),
               'missing_samples': int(round((t[-1] - t[0]) / dt)) + 1 - len(t),
               'real_time_factor': float((t[-1] - t[0]) / (rows[-1, col['wall_time_s']] - rows[0, col['wall_time_s']])),
               'time_all_four_moving_s': float(np.count_nonzero(moving.all(axis=0)) * dt),
               'time_any_moving_s': float(np.count_nonzero(moving.any(axis=0)) * dt),
               'rmse_rad': {a: float(np.sqrt(np.mean(err[a] ** 2))) for a in ARMS},
               'max_abs_error_rad': {a: float(np.max(np.abs(err[a]))) for a in ARMS},
               'rmse_all_24_rad': float(np.sqrt(np.mean(np.vstack(list(err.values())) ** 2))),
               'torque_saturation_samples': sat, 'max_abs_torque_nm': torque}
    (OUT / 'execution_summary.json').write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('command', choices=['reach', 'plan', 'execute', 'evaluate'])
    p.add_argument('--run')
    a = p.parse_args()
    {'reach': reach, 'plan': plan, 'execute': execute, 'evaluate': evaluate}[a.command](a)
