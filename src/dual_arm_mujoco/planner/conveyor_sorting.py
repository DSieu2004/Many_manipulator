#!/usr/bin/env python3
"""Four UR10e arms sort items from a running conveyor into colour bins, asynchronously.

Coordination (two locks, always taken in the order zone -> bin row, so no deadlock)
  * Pick zones: A and C (facing each other upstream) share the upstream stretch of belt,
    B and D share the downstream one. A zone lock lets one arm at a time reach over it;
    the arm keeps it until it has carried its item out over its bin row.
  * Bin rows: the two arms on one side (A, B back; C, D front) share a row of four
    bins; a per-side lock lets only one of them work over that row at a time.
  * Waiting poses sit beside the belt (|y| = 0.32 m), outside both zones.
  * Planner: local damped-Jacobian IK generates joint-space waypoint alternatives;
    each path is re-checked in MuJoCo against the live scene before it is sent.

Picking a moving item (one trajectory, computed with Jacobian IK, no planner latency)
  ready -> hover above the predicted interception point -> wait -> descend while
  matching the belt speed -> close gripper while tracking -> lift while tracking ->
  decelerate. The gripper close goal is sent at the right simulated time while the arm
  keeps tracking (simulator parameter concurrent_gripper:=true).
"""
import faulthandler
import json
import math
import signal
import sys
import tempfile
import threading
import time
import traceback
import heapq
from pathlib import Path

import mujoco as mj
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from scipy.spatial.transform import Rotation, Slerp
from sensor_msgs.msg import JointState as JointStateMsg
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

sys.path.insert(0, str(Path(__file__).resolve().parent))
from scene_model import HOME, SceneModel, arm_names, rotation  # noqa: E402

ARMS = ('a', 'b', 'c', 'd')
SIDE = {'a': 'back', 'b': 'back', 'c': 'front', 'd': 'front'}
ARM_X = {'a': (-1.55, 0.35), 'c': (-1.55, 0.35), 'b': (-0.35, 1.55), 'd': (-0.35, 1.55)}
PREFERRED = {'a': {'red', 'blue'}, 'c': {'red', 'blue'}, 'b': {'green', 'yellow'}, 'd': {'green', 'yellow'}}
READY_Y = 0.32
READY_DZ = 0.20          # ready pose height above the item centre line
HOVER_DZ = 0.13          # hover height above the item centre
LIFT_DZ = 0.15
T_HOLD, T_DESCEND, T_CLOSE, T_LIFT, T_STOP = 0.15, 0.6, 0.75, 0.6, 0.35
APPROACH_SPEED = 0.40    # m/s, Cartesian approach from ready to hover
TRANSFER_SPEED = 0.55    # m/s, Cartesian carry to the bin and back
RELEASE_S = 0.35         # gripper opening time before leaving the bin
IK_COMPUTE_BUDGET = 0.45 # s reserved between deciding and sending a pick trajectory
SAMPLE_DT = 0.02
VMAX, AMAX = 1.5, 6.0    # joint limits used for time-scaling planned paths
OPEN, CLOSED = 0.085, 0.0


class TracedLock:
    """Lock that remembers who holds it, so a stuck acquire reports the owner's stack."""

    def __init__(self, logger):
        self._lock, self._owner, self._log = threading.Lock(), None, logger

    def __enter__(self):
        if not self._lock.acquire(timeout=5.0):
            owner = self._owner
            frames = sys._current_frames().get(owner[0]) if owner else None
            stack = ''.join(traceback.format_stack(frames)) if frames else 'owner thread gone'
            self._log().error(f'state lock held >5 s by {owner[1] if owner else None}:\n{stack}')
            self._lock.acquire()
        self._owner = (threading.get_ident(), threading.current_thread().name)
        return self

    def __exit__(self, *exc):
        self._owner = None
        self._lock.release()


def smooth(u):
    u = min(max(u, 0.0), 1.0)
    return u * u * (3 - 2 * u)


def yaw_of(quat_wxyz):
    w, x, y, z = quat_wxyz
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class ConveyorSorting(Node):
    def __init__(self):
        super().__init__('conveyor_sorting')
        self.declare_parameter('scene_path', '')
        self.declare_parameter('report_path', '')
        self.declare_parameter('run_seconds', 180.0)
        self.declare_parameter('min_sorted', 1)
        scene_path = self.get_parameter('scene_path').value
        self.report_path = Path(self.get_parameter('report_path').value or tempfile.mkdtemp() + '/report.json')
        self.run_seconds = float(self.get_parameter('run_seconds').value)
        self.min_sorted = int(self.get_parameter('min_sorted').value)
        if self.run_seconds <= 0 or self.min_sorted < 0:
            raise ValueError('run_seconds must be positive and min_sorted must be nonnegative')
        self.scene = SceneModel(scene_path, self.report_path.parent / 'generated_robot')
        if tuple(self.scene.arms) != ARMS:
            raise RuntimeError(f'Expected arms {ARMS}, scene has {self.scene.arms}')
        m = self.scene.model
        self.item_z = {}
        self.home_joints = dict(zip(self.scene.arm_joint_names, HOME * 4))
        self.scene.set_joints(self.home_joints)
        self.home_rot = {a: rotation(self.scene.tcp(a)[1]) for a in ARMS}
        self.home_quat = {a: self.scene.tcp(a)[1] for a in ARMS}
        self.belt_top = float(m.numeric('belt_top_m').data[0])
        self.item_home = {}
        for name in self.scene.object_names:
            adr = m.jnt_qposadr[m.body_jntadr[m.body(name).id]]
            self.item_home[name] = self.scene.data.qpos[adr:adr + 7].copy()
        self.drop = {}
        for site in range(m.nsite):
            name = m.site(site).name
            if name.startswith('bin_') and name.endswith('_drop'):
                self.drop[name[4:-5]] = self.scene.data.site_xpos[site].copy()
        self.ready = {a: np.array([sum(ARM_X[a]) / 2, READY_Y if SIDE[a] == 'back' else -READY_Y,
                                   self.belt_top + 0.03 + READY_DZ]) for a in ARMS}

        self.lock = TracedLock(self.get_logger)  # joint states, status, claims, report
        self.scene_lock = threading.Lock()
        self.bin_locks = {'back': threading.Lock(), 'front': threading.Lock()}
        self.reservation_lock = threading.Lock()
        self.reservations = []
        self.joints, self.status, self.status_wall = {}, None, 0.0
        self.claims = {}
        self.stop = threading.Event()
        self.failed = None
        self.started_wall = time.monotonic()
        self.report = {'success': False, 'config': {'arm_x_windows': ARM_X, 'preferred_colours': {a: sorted(c) for a,c in PREFERRED.items()}, 'run_seconds': self.run_seconds,
                       'min_sorted': self.min_sorted,
                       'timing_s': {'hold': T_HOLD, 'descend': T_DESCEND, 'close': T_CLOSE, 'lift': T_LIFT, 'stop': T_STOP},
                       'approach_speed_m_s': APPROACH_SPEED},
                       'picks': [], 'transfers': [], 'events': []}

        self.create_subscription(JointStateMsg, 'joint_states', self.on_joints, 20)
        self.create_subscription(String, 'conveyor/status', self.on_status, 20)
        self.phase_pub = self.create_publisher(String, 'control_phase', 10)
        self.arm_clients = {a: ActionClient(self, FollowJointTrajectory, f'{a}_arm_controller/follow_joint_trajectory') for a in ARMS}
        self.grip_clients = {a: ActionClient(self, GripperCommand, f'{a}_gripper_controller/gripper_cmd') for a in ARMS}
        self.stop_client = self.create_client(Trigger, 'stop_recording')
        self.conveyor_stop = self.create_client(Trigger, 'conveyor/stop')

        self.get_logger().info('Local planner: damped Jacobian IK + sampled MuJoCo collision checks')
        # Per-arm MuJoCo data for Jacobian IK (threads never share mjData).
        self.ik_data = {a: mj.MjData(m) for a in ARMS}
        self.ik_index = {}
        for a in ARMS:
            joints = [m.joint(n).id for n in arm_names(a)]
            self.ik_index[a] = (m.site(f'{a}_gripper_pinch').id, np.array([m.jnt_qposadr[j] for j in joints]),
                                np.array([m.jnt_dofadr[j] for j in joints]), m.jnt_range[joints].copy())

    # ------------------------------------------------------------------ ROS state
    def on_joints(self, msg):
        with self.lock:
            self.joints.update(zip(msg.name, msg.position))

    def on_status(self, msg):
        data = json.loads(msg.data)
        with self.lock:
            self.status, self.status_wall = data, time.monotonic()

    def sim_now(self):
        with self.lock:
            if self.status is None:
                return 0.0
            return self.status['time'] + (time.monotonic() - self.status_wall)

    def current(self):
        with self.lock:
            return dict(self.joints)

    def arm_q(self, arm, joints=None):
        joints = joints or self.current()
        return np.array([joints[n] for n in arm_names(arm)])

    def items(self):
        with self.lock:
            s = self.status
            return (s['time'], s['speed'], s['running'], list(s['items'])) if s else (0.0, 0.0, False, [])

    def item(self, name):
        t, v, _, items = self.items()
        for it in items:
            if it['name'] == name:
                return t, v, it
        return t, v, None

    def phase(self, arm, text):
        self.phase_pub.publish(String(data=f'{arm}/{text}'))
        self.get_logger().info(f'{arm}: {text}')

    def wait(self, future, timeout):
        end = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > end or self.failed:
                raise RuntimeError('Aborted: ' + self.failed if self.failed else 'Timed out waiting for ROS response')
            time.sleep(0.002)
        return future.result()

    def wait_sim(self, until):
        while self.sim_now() < until and not self.failed:
            time.sleep(0.002)

    # ------------------------------------------------------------------ motion helpers
    def send(self, arm, times, q, label):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = arm_names(arm)
        for t, row in zip(times, q):
            ns = int(round(float(t) * 1e9))
            goal.trajectory.points.append(JointTrajectoryPoint(positions=[float(v) for v in row],
                                          time_from_start=Duration(sec=ns // 10**9, nanosec=ns % 10**9)))
        handle = self.wait(self.arm_clients[arm].send_goal_async(goal), 10)
        if not handle.accepted:
            raise RuntimeError(f'{arm} {label} trajectory rejected')
        return handle

    def finish(self, arm, handle, duration, label):
        result = self.wait(handle.get_result_async(), duration + 20)
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != 0:
            raise RuntimeError(f'{arm} {label} failed: {result.result.error_string}')

    def grip(self, arm, opening, wait=True):
        goal = GripperCommand.Goal()
        goal.command.position = opening
        handle = self.wait(self.grip_clients[arm].send_goal_async(goal), 10)
        if not handle.accepted:
            raise RuntimeError(f'{arm} gripper goal rejected')
        if wait:
            self.wait(handle.get_result_async(), 10)
        return handle

    def ik_path(self, arm, q0, poses):
        """Joint path through a list of (position, Rotation) TCP poses, warm-started from q0."""
        m, d = self.scene.model, self.ik_data[arm]
        site, qadr, dofs, limits = self.ik_index[arm]
        d.qpos[:] = self.scene.data.qpos
        d.qpos[qadr] = q0
        out = []
        for pos, rot in poses:
            for _ in range(40):
                mj.mj_kinematics(m, d)
                mj.mj_comPos(m, d)
                err = np.r_[pos - d.site_xpos[site], (rot * Rotation.from_matrix(d.site_xmat[site].reshape(3, 3)).inv()).as_rotvec()]
                if np.linalg.norm(err[:3]) < 5e-5 and np.linalg.norm(err[3:]) < 5e-4:
                    break
                jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
                mj.mj_jacSite(m, d, jp, jr, site)
                jac = np.vstack([jp[:, dofs], jr[:, dofs]])
                dq = jac.T @ np.linalg.solve(jac @ jac.T + 1e-5 * np.eye(6), err)
                d.qpos[qadr] = np.clip(d.qpos[qadr] + np.clip(dq, -0.05, 0.05), limits[:, 0], limits[:, 1])
            else:
                raise RuntimeError(f'{arm}: Cartesian IK did not converge at {np.round(pos, 3)}')
            out.append(d.qpos[qadr].copy())
        return np.asarray(out)

    def tcp_of(self, arm, q):
        m, d = self.scene.model, self.ik_data[arm]
        site, qadr, _, _ = self.ik_index[arm]
        d.qpos[qadr] = q
        mj.mj_kinematics(m, d)
        return d.site_xpos[site].copy(), Rotation.from_matrix(d.site_xmat[site].reshape(3, 3).copy())

    def cartesian_move(self, arm, target, rot, label):
        q0 = self.arm_q(arm)
        p0, r0 = self.tcp_of(arm, q0)
        duration = max(0.8, np.linalg.norm(target - p0) / APPROACH_SPEED)
        times = np.arange(0, duration + 1e-9, SAMPLE_DT)
        slerp = Slerp([0, 1], Rotation.concatenate([r0, rot]))
        poses = [(p0 + (target - p0) * smooth(t / duration), slerp(smooth(t / duration))) for t in times]
        q = self.ik_path(arm, q0, poses)
        q[0] = q0
        self.finish(arm, self.send(arm, times, q, label), times[-1], label)

    def transfer(self, arm, target, label, carrying=None, release=None, dropped=None):
        """Carry to the bin / return to the waiting pose along a raised Cartesian arc (Jacobian IK),
        time-stretched to the joint speed limit and checked in MuJoCo against the live scene; falls
        back to cuRobo when the arc is blocked. `release` (a lock) is let go once the arm has
        covered 60 % of the arc, i.e. has left the bin row."""
        q0 = self.arm_q(arm)
        p0, r0 = self.tcp_of(arm, q0)
        slerp = Slerp([0, 1], Rotation.concatenate([r0, self.home_rot[arm]]))
        duration = max(1.0, np.linalg.norm(target - p0) / TRANSFER_SPEED)
        try:
            for _ in range(3):
                times = np.arange(0, duration + 1e-9, SAMPLE_DT)
                poses = []
                for t in times:
                    u = smooth(t / duration)
                    point = p0 + (target - p0) * u
                    point[2] += 0.06 * math.sin(math.pi * u)
                    poses.append((point, slerp(u)))
                q = self.ik_path(arm, q0, poses)
                q[0] = q0
                step = np.max(np.abs(np.diff(q, axis=0)))
                if step > 0.12:
                    raise RuntimeError(f'IK branch jump of {step:.2f} rad')
                speed = step / SAMPLE_DT
                if speed <= VMAX:
                    break
                duration *= speed / VMAX * 1.05
            else:
                raise RuntimeError('arc cannot meet the joint speed limit')
            check = self.check(arm, q, carrying, dropped)
        except RuntimeError as error:
            self.get_logger().warning(f'{arm} {label}: direct arc rejected ({error}); using local waypoint planner')
            result = {'mode': 'local_waypoints', **self.planned_move(arm, target, label, carrying=carrying)}
            if release:
                release.release()
            return result
        sent = self.sim_now()
        handle = self.send(arm, times, q, label)
        if release:
            self.wait_sim(sent + 0.6 * times[-1])
            release.release()
        self.finish(arm, handle, times[-1], label)
        return {'mode': 'arc', 'planning_s': 0.0, 'motion_s': float(times[-1]), 'attempts': 1,
                'min_clearance_m': check['min_sampled_arm_clearance_m']}

    def check(self, arm, q, carrying=None, dropped=None):
        """MuJoCo path check with every item where it is now and all arms in their current pose
        (an item just released into a bin is falling away from the fingers and is left out)."""
        objects = {it['name']: list(it['pos']) + list(it['quat']) for it in self.items()[3] if it['name'] != dropped}
        carried = carrying if carrying in objects else None
        with self.scene_lock:
            for name, pose in self.item_home.items():
                if name not in objects:
                    self.scene.set_object(name, pose)
            return self.scene.validate_path(arm, arm_names(arm), q, self.current(), objects,
                                            target=carried, carrying=carried is not None)

    def reserve_path(self, arm, q, times, carrying=None):
        """Reserve the TCP swept path at absolute simulation times against other arms."""
        poses=[]
        for row,t in zip(q[::max(1,len(q)//100)],times[::max(1,len(times)//100)]):
            p,_=self.tcp_of(arm,row); poses.append((self.sim_now()+float(t),p))
        if len(poses)<2:
            p,_=self.tcp_of(arm,q[-1]); poses.append((self.sim_now()+float(times[-1]),p))
        with self.reservation_lock:
            self.reservations=[r for r in self.reservations if r['end']>=self.sim_now() and r['arm']!=arm]
            for delay in (0.0,0.25,0.5,1.0):
                shifted=[(t+delay,p) for t,p in poses]
                conflict=False
                for r in self.reservations:
                    if any(abs(t-tr)<0.02 and np.linalg.norm(p-pr)<0.18 for t,p in shifted for tr,pr in r['poses']):
                        conflict=True; break
                if not conflict:
                    entry={'arm':arm,'start':shifted[0][0],'end':shifted[-1][0],'poses':shifted}
                    self.reservations.append(entry)
                    return delay
        raise RuntimeError(f'{arm}: no free spatiotemporal reservation')

    def time_scale(self, arm, q):
        dt = SAMPLE_DT
        dt *= max(1.0, np.max(np.abs(np.diff(q, axis=0))) / dt / VMAX)
        if len(q) > 2:
            dt *= max(1.0, math.sqrt(np.max(np.abs(np.diff(q, n=2, axis=0))) / dt ** 2 / AMAX))
        return np.arange(len(q)) * dt

    def planned_move(self, arm, goal_pos, label, carrying=None):
        """Local Jacobian waypoint planner with live MuJoCo validation and deterministic detours."""
        begin = time.monotonic()
        q0 = self.arm_q(arm)
        start_pos, start_rot = self.tcp_of(arm, q0)
        goal = np.asarray(goal_pos, dtype=float)
        # Straight, high-clearance and lateral detours; IK warm-starts along every path.
        midpoints = [None]
        for lift in (0.20, 0.35, 0.50):
            midpoints.append((np.array([start_pos[0], start_pos[1], max(start_pos[2], goal[2]) + lift]),))
        for lateral in (-0.18, 0.18):
            midpoints.append((np.array([start_pos[0], start_pos[1] + lateral, max(start_pos[2], goal[2]) + 0.30]),
                              np.array([goal[0], goal[1] + lateral, max(start_pos[2], goal[2]) + 0.30])))
        failures = []
        for attempt, mids in enumerate(midpoints, 1):
            waypoints = ([goal] if mids is None else [*mids, goal])
            q = q0.copy()
            rows = [q0]
            try:
                for waypoint in waypoints:
                    p, r = self.tcp_of(arm, q)
                    duration = max(0.25, np.linalg.norm(waypoint - p) / TRANSFER_SPEED)
                    count = max(2, int(math.ceil(duration / SAMPLE_DT)))
                    poses = [(p + (waypoint - p) * smooth(i / count), r)
                             for i in range(1, count + 1)]
                    segment = self.ik_path(arm, q, poses)
                    rows.extend(segment)
                    q = segment[-1]
                path = np.asarray(rows)
                check = self.check(arm, path, carrying)
            except RuntimeError as error:
                failures.append(str(error))
                continue
            times = self.time_scale(arm, path)
            delay=self.reserve_path(arm,path,times,carrying)
            if delay:
                self.wait_sim(self.sim_now()+delay)
            handle = self.send(arm, times, path, label)
            self.finish(arm, handle, times[-1], label)
            return {'planning_s': time.monotonic() - begin, 'motion_s': float(times[-1]),
                    'attempts': attempt, 'min_clearance_m': check['min_sampled_arm_clearance_m']}
        raise RuntimeError(f'{arm} {label}: local planner found no collision-free path: {failures[-1] if failures else "IK failed"}')

    # ------------------------------------------------------------------ picking
    def choose(self, arm):
        """Earliest interceptable unclaimed item in this arm's zone: (item, t_descend, x_hover)."""
        t_status, v, running, items = self.items()
        if not running or v <= 0:
            return None
        zs, ze = ARM_X[arm]
        now = self.sim_now()
        ready = self.ready[arm]
        best = None
        with self.lock:
            claimed = set(self.claims)
        for it in items:
            if it['name'] in claimed or it['pos'][2] > self.belt_top + 0.06:
                continue
            age = max(0.0, now - t_status)
            measured_v = float(it.get('vel', [v, 0.0, 0.0])[0])
            x_now = it['pos'][0] + measured_v * age
            hover = np.array([max(x_now, zs), it['pos'][1], it['pos'][2] + HOVER_DZ])
            t_app = max(0.8, np.linalg.norm(hover - ready) / APPROACH_SPEED)
            t_earliest = now + IK_COMPUTE_BUDGET + t_app + T_HOLD
            t_descend = max(t_earliest, now + max(0.0, (zs - x_now) / v))
            x_hover = x_now + v * (t_descend - now)
            if x_hover + v * (T_DESCEND + T_CLOSE) > ze:
                continue
            if best is None or t_descend < best[1]:
                priority = 0.0 if it['category'] in PREFERRED[arm] else 0.8
                if best is None or (t_descend + priority) < best[1] + best[3]:
                    best = (it, t_descend, x_hover, priority)
        return best[:3] if best else None

    def pick(self, arm, it, t_descend, x_hover):
        name = it['name']
        v = self.items()[1]
        y, z_item = it['pos'][1], it['pos'][2]
        yaw = yaw_of(it['quat']) if it['shape'] == 'box' else 0.0
        delta = (yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4
        rot = Rotation.from_euler('z', delta) * self.home_rot[arm]
        q0 = self.arm_q(arm)
        p0, r0 = self.tcp_of(arm, q0)
        hover = np.array([x_hover, y, z_item + HOVER_DZ])
        z_grasp = z_item + 0.003
        now = self.sim_now()
        t_send = now + IK_COMPUTE_BUDGET
        t_app = t_descend - T_HOLD - t_send
        if t_app < 0.6:
            return {'item': name, 'arm': arm, 'success': False, 'touched': False, 'reason': 'no time to approach'}
        total = t_app + T_HOLD + T_DESCEND + T_CLOSE + T_LIFT + T_STOP
        times = np.arange(0, total + 1e-9, SAMPLE_DT)
        slerp = Slerp([0, 1], Rotation.concatenate([r0, rot]))
        poses = []
        t0 = t_app + T_HOLD                      # descent start, relative to send
        for t in times:
            if t <= t_app:
                s = smooth(t / t_app)
                poses.append((p0 + (hover - p0) * s, slerp(s)))
                continue
            if t <= t0:
                poses.append((hover, rot)); continue
            tau = t - t0
            follow = x_hover + v * tau            # item x on the belt
            if tau <= T_DESCEND:
                s = smooth(tau / T_DESCEND)
                poses.append((np.array([x_hover + v * tau * s, y, hover[2] + (z_grasp - hover[2]) * s]), rot))
            elif tau <= T_DESCEND + T_CLOSE:
                poses.append((np.array([follow, y, z_grasp]), rot))
            elif tau <= T_DESCEND + T_CLOSE + T_LIFT:
                s = smooth((tau - T_DESCEND - T_CLOSE) / T_LIFT)
                poses.append((np.array([follow, y, z_grasp + LIFT_DZ * s]), rot))
            else:
                x_lift = x_hover + v * (T_DESCEND + T_CLOSE + T_LIFT)
                u = min(tau - T_DESCEND - T_CLOSE - T_LIFT, T_STOP)
                poses.append((np.array([x_lift + v * (u - u * u / (2 * T_STOP)), y, z_grasp + LIFT_DZ]), rot))
        skip = {'item': name, 'arm': arm, 'success': False, 'touched': False}
        try:
            q = self.ik_path(arm, q0, poses)
        except RuntimeError as error:
            return {**skip, 'reason': str(error)}
        q[0] = q0
        speed = np.abs(np.diff(q, axis=0)) / SAMPLE_DT
        _, _, _, limits = self.ik_index[arm]
        if speed.max() > 1.9:
            joint = int(np.unravel_index(speed.argmax(), speed.shape)[1])
            return {**skip, 'reason': f'joint {joint + 1} would need {speed.max():.2f} rad/s'}
        if np.any(q < limits[:, 0] + 1e-3) or np.any(q > limits[:, 1] - 1e-3):
            return {**skip, 'reason': 'joint limit'}
        if self.sim_now() > t_send - 0.005:
            return {**skip, 'reason': 'trajectory computed too late'}
        self.wait_sim(t_send - 0.01)
        sent = self.sim_now()
        handle = self.send(arm, times, q, 'pick')
        skip['touched'] = True
        self.phase(arm, f'pick {name}')
        self.wait_sim(sent + t0 + T_DESCEND)
        self.grip(arm, CLOSED, wait=False)
        self.finish(arm, handle, times[-1], 'pick')
        self.wait_sim(sent + times[-1] + 0.15)
        _, _, after = self.item(name)
        tcp, _ = self.tcp_of(arm, self.arm_q(arm))
        separation = float(np.linalg.norm(np.asarray(after['pos']) - tcp)) if after is not None else float('inf')
        lifted = after is not None and after['pos'][2] > z_item + 0.10 and separation < 0.08
        return {'item': name, 'arm': arm, 'category': it['category'], 'shape': it['shape'], 'success': bool(lifted), 'touched': True,
                'reason': '' if lifted else 'item not in gripper after lift', 'item_tcp_distance_m': separation, 'send_sim_s': sent,
                'descend_sim_s': sent + t0, 'interception_x_m': x_hover, 'y_m': y, 'yaw_correction_rad': delta,
                'trajectory_s': float(times[-1])}

    def acquire(self, lock, finish_task=False):
        """Take a coordination lock; give up on stop, unless the arm must finish its task (it holds an item)."""
        while not lock.acquire(timeout=0.1):
            if self.failed or (self.stop.is_set() and not finish_task):
                return False
        return True

    def worker(self, arm):
        side = SIDE[arm]
        try:
            self.planned_move(arm, self.ready[arm], 'to_ready')
            while not self.stop.is_set() and not self.failed:
                choice = self.choose(arm)
                if choice is None:
                    time.sleep(0.05)
                    continue
                try:
                    it, t_descend, x_hover = choice
                    with self.lock:
                        self.claims[it['name']] = arm
                    hover = np.array([x_hover, it['pos'][1], it['pos'][2] + HOVER_DZ])
                    t_app = max(0.8, np.linalg.norm(hover - self.ready[arm]) / APPROACH_SPEED)
                    self.wait_sim(t_descend - T_HOLD - t_app - IK_COMPUTE_BUDGET - 0.02)
                    record = self.pick(arm, it, t_descend, x_hover)
                    with self.lock:
                        self.report['picks'].append(record)
                    self.save_report()
                    if not record['success'] and not record['touched']:
                        # Never moved: hand the item on to the downstream arms.
                        self.get_logger().warning(f"{arm}: skipped {it['name']}: {record['reason']}")
                        with self.lock:
                            self.claims.pop(it['name'], None)
                        continue
                    if not record['success']:
                        self.get_logger().warning(f"{arm}: missed {it['name']}: {record['reason']}")
                        with self.lock:
                            self.claims.pop(it['name'], None)
                        self.grip(arm, OPEN)
                        self.cartesian_move(arm, self.ready[arm], self.home_rot[arm], 'back_to_ready')
                        continue
                    bin_name = f"{side}_{it['category']}"
                    started = self.sim_now()
                    bin_lock = self.bin_locks[side]
                    if not self.acquire(bin_lock, finish_task=True):
                        break
                    bin_held = True
                    try:
                        waited = self.sim_now() - started
                        self.phase(arm, f'to_bin {bin_name}')
                        to_bin = self.transfer(arm, self.drop[bin_name], 'to_bin', carrying=it['name'])
                        self.grip(arm, OPEN, wait=False)
                        self.wait_sim(self.sim_now() + RELEASE_S)
                        bin_held = False             # transfer() lets go of it on the way out
                        back = self.transfer(arm, self.ready[arm], 'to_ready', release=bin_lock, dropped=it['name'])
                    finally:
                        if bin_held:
                            bin_lock.release()
                    done = self.sim_now()
                    with self.lock:
                        self.claims.pop(it['name'], None)   # the feeder recycles items by name
                        self.report['transfers'].append({'arm': arm, 'item': it['name'], 'bin': bin_name, 'bin_wait_s': waited,
                                                         'to_bin': to_bin, 'to_ready': back, 'done_sim_s': done})
                finally:
                    pass
                self.save_report()
            try:
                self.transfer(arm, self.home_tcp(arm), 'home')
            except RuntimeError as error:
                self.get_logger().warning(f'{arm}: stays at its waiting pose ({error})')
        except Exception as error:  # noqa: BLE001
            self.failed = f'{arm}: {error}'
            self.get_logger().error(self.failed + '\n' + traceback.format_exc())

    def home_tcp(self, arm):
        with self.scene_lock:
            self.scene.set_joints(self.home_joints)
            return self.scene.tcp(arm)[0]

    def save_report(self):
        with self.lock:
            text = json.dumps(self.report, indent=1, default=float)
        self.report_path.write_text(text)

    # ------------------------------------------------------------------ main
    def run(self):
        until = time.monotonic() + 60
        while time.monotonic() < until:
            joints = self.current()
            if self.status is not None and all(n in joints for n in self.scene.arm_joint_names):
                break
            time.sleep(0.05)
        else:
            raise RuntimeError('No joint states / conveyor status from the simulator')
        for client in list(self.arm_clients.values()) + list(self.grip_clients.values()):
            if not client.wait_for_server(timeout_sec=20):
                raise RuntimeError('Missing action server')
        for a in ARMS:
            self.grip(a, OPEN)
        start_sim = self.sim_now()
        self.report['start_sim_s'] = start_sim
        workers = [threading.Thread(target=self.worker, args=(a,), daemon=True, name='arm_' + a) for a in ARMS]
        for w in workers:
            w.start()
        while self.sim_now() < start_sim + self.run_seconds and not self.failed:
            time.sleep(0.1)
        self.stop.set()
        if self.conveyor_stop.wait_for_service(timeout_sec=3):
            self.wait(self.conveyor_stop.call_async(Trigger.Request()), 5)
        self.report['stop_sim_s'] = self.sim_now()
        for w in workers:
            w.join(timeout=60)
            if w.is_alive():
                self.failed = f'{w.name}: worker did not stop within 60 s'
        if self.failed:
            raise RuntimeError(self.failed)
        time.sleep(1.0)
        with self.lock:
            status = dict(self.status)
        self.report['conveyor_final'] = {k: status[k] for k in ('spawned', 'rejected', 'dropped', 'sorted')}
        self.report['on_belt_at_end'] = len(status['items'])
        self.report['run_wall_s'] = time.monotonic() - self.started_wall
        total_sorted = sum(status['sorted'].values())
        successful_picks = sum(bool(p['success']) for p in self.report['picks'])
        self.report['summary'] = {'successful_picks': successful_picks, 'pick_attempts': len(self.report['picks']),
                                  'sorted': total_sorted, 'rejected': status['rejected'],
                                  'spawned': status['spawned'], 'on_belt_at_end': self.report['on_belt_at_end']}
        self.report['success'] = total_sorted >= self.min_sorted and successful_picks >= self.min_sorted
        self.save_report()
        if self.stop_client.wait_for_service(timeout_sec=3):
            self.wait(self.stop_client.call_async(Trigger.Request()), 15)
        picks = self.report['picks']
        self.get_logger().info(f"CONVEYOR SORTING DONE: {sum(p['success'] for p in picks)}/{len(picks)} grasps, "
                               f"sorted={status['sorted']} rejected={status['rejected']} spawned={status['spawned']}")
        if not self.report['success']:
            raise RuntimeError(f"Sorting acceptance failed: expected at least {self.min_sorted} physical grasps and sorted items")


def main():
    faulthandler.register(signal.SIGUSR1, all_threads=True)
    rclpy.init()
    node = ConveyorSorting()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    code = 0
    try:
        node.run()
    except Exception:  # noqa: BLE001
        node.report['error'] = traceback.format_exc()
        node.save_report()
        node.get_logger().error(node.report['error'])
        code = 1
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
