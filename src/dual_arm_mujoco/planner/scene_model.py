"""Derive cuRobo kinematics and conservative collision spheres from compiled MJCF."""

from pathlib import Path
import copy
import itertools
import json
import warnings
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

SUFFIXES = ("shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3")
HOME = (0.0, -2.0, 2.6, -np.pi / 2 - 0.6, -np.pi / 2, 0.0)
# Task-specific elbow-up / wrist-down branch. The MuJoCo model retains its full
# mechanical limits; this planning window avoids equivalent 2-pi wrist solutions.
PLANNING_LIMITS = ((-np.pi, np.pi), (-np.pi, 0.0), (0.05, 3.0),
                   (-3.8, 0.5), (-2.8, -0.35), (-np.pi, np.pi))


def arm_names(side):
    return [f"{side}_{name}_joint" for name in SUFFIXES]


def arm_prefixes(model):
    """Every '<prefix>_shoulder_pan_joint' is one arm, in scene declaration order."""
    tail = "_shoulder_pan_joint"
    names = [model.joint(j).name for j in range(model.njnt)]
    return [n[:-len(tail)] for n in names if n.endswith(tail)]


def active_waypoints(trajectory, joint_names):
    """cuRobo returns locked joints too; select columns by name before flattening."""
    ordered = trajectory.reorder(joint_names)
    if ordered.position.shape[-1] != len(joint_names):
        raise ValueError("Trajectory joint count disagrees with its names")
    return ordered.position.detach().cpu().numpy().reshape(-1, len(joint_names))


def quat_wxyz(matrix):
    quat = np.empty(4)
    mj.mju_mat2Quat(quat, np.asarray(matrix).reshape(9))
    return quat.tolist()


def numbers(values):
    return " ".join(f"{float(v):.12g}" for v in values)


def rotation(quaternion):
    return Rotation.from_quat(np.roll(quaternion, -1))


def rpy(quaternion):
    # URDF Euler angles are nonunique at gimbal lock; scipy's chosen solution is valid.
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", message="Gimbal lock detected.*", category=UserWarning)
        return rotation(quaternion).as_euler("xyz")


class SceneModel:
    def __init__(self, scene_path, output_dir):
        self.model = mj.MjModel.from_xml_path(str(scene_path))
        self.data = mj.MjData(self.model)
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.arms = arm_prefixes(self.model)
        if len(self.arms) < 2:
            raise ValueError("Scene must contain at least two arms")
        self.arm_body_prefixes = tuple(a + "_" for a in self.arms)
        self.arm_joint_names = [n for a in self.arms for n in arm_names(a)]
        self.set_joints(dict(zip(self.arm_joint_names, HOME * len(self.arms))))
        self.spheres = {}
        self.robot_bodies = [b for b in range(1, self.model.nbody)
                             if self.model.body(b).name.startswith(self.arm_body_prefixes)]
        stem = "dual_ur10e" if len(self.arms) == 2 else f"ur10e_x{len(self.arms)}"
        self.urdf_path = self.output_dir / f"{stem}_from_mujoco.urdf"
        self._write_urdf()
        self.ignore = self._collision_ignore()
        self.object_names = [self.model.body(b).name for b in range(1, self.model.nbody)
                             if self.model.body_jntnum[b] == 1 and
                             int(self.model.jnt_type[self.model.body_jntadr[b]]) == int(mj.mjtJoint.mjJNT_FREE)]
        self.arm_geoms = {
            side: [g for g in range(self.model.ngeom)
                   if self.model.body(int(self.model.geom_bodyid[g])).name.startswith(side + "_")
                   and (self.model.geom_contype[g] or self.model.geom_conaffinity[g])]
            for side in self.arms}

    def tasks(self, path):
        tasks = []
        for task in json.loads(Path(path).read_text())["tasks"]:
            if task["object"] not in self.object_names or task["arm"] not in self.arms:
                raise ValueError(f"Invalid task: {task}")
            site = self.model.site(task["target_site"]).id
            destination = self.data.site_xpos[site].copy()
            destination[2] += 0.032  # 3 cm half-height + 2 mm release clearance.
            tasks.append((task["arm"], task["object"], destination.tolist()))
        if len({task[1] for task in tasks}) != len(tasks):
            raise ValueError("Each object must appear exactly once in the task list")
        return tasks

    def inter_arm_clearance(self, arms=None):
        arms = list(arms or self.arms)
        return min(mj.mj_geomDistance(self.model, self.data, first, second, 10.0, None)
                   for i, a in enumerate(arms) for b in arms[i + 1:]
                   for first in self.arm_geoms[a] for second in self.arm_geoms[b])

    def set_joints(self, joints):
        for name, value in joints.items():
            joint = mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_JOINT, name)
            if joint >= 0:
                self.data.qpos[self.model.jnt_qposadr[joint]] = value
        mj.mj_forward(self.model, self.data)

    def set_object(self, name, pose):
        body = self.model.body(name).id
        joint = self.model.body_jntadr[body]
        address = self.model.jnt_qposadr[joint]
        self.data.qpos[address:address + 7] = pose
        mj.mj_forward(self.model, self.data)

    def tcp(self, side):
        site = self.model.site(f"{side}_gripper_pinch").id
        return self.data.site_xpos[site].copy(), quat_wxyz(self.data.site_xmat[site])

    def _sphere_cover(self, geom):
        m = self.model
        typ = int(m.geom_type[geom])
        size = m.geom_size[geom]
        if typ in (int(mj.mjtGeom.mjGEOM_CAPSULE), int(mj.mjtGeom.mjGEOM_CYLINDER)):
            radius, half = size[:2]
            count = max(2, int(np.ceil(2 * half / radius)) + 1)
            step = 2 * half / (count - 1)
            points = np.array([[0, 0, z] for z in np.linspace(-half, half, count)])
            radius = np.hypot(radius, step / 2)
        else:
            center, halfsize = m.geom_aabb[geom, :3], m.geom_aabb[geom, 3:]
            axis = int(np.argmax(halfsize))
            count = max(2, int(np.ceil(2 * halfsize[axis] / 0.025)) + 1)
            step = 2 * halfsize[axis] / (count - 1)
            radius = np.sqrt(np.sum(np.delete(halfsize, axis) ** 2) + (step / 2) ** 2)
            points = np.tile(center, (count, 1))
            points[:, axis] += np.linspace(-halfsize[axis], halfsize[axis], count)
        points = rotation(m.geom_quat[geom]).apply(points) + m.geom_pos[geom]
        return [{"center": p.tolist(), "radius": float(radius + 0.001)} for p in points]

    def _write_urdf(self):
        m = self.model
        root = ET.Element("robot", name="dual_ur10e_mujoco" if len(self.arms) == 2 else f"ur10e_x{len(self.arms)}_mujoco")
        ET.SubElement(root, "link", name="world")
        for body in self.robot_bodies:
            name = m.body(body).name
            link = ET.SubElement(root, "link", name=name)
            inertial = ET.SubElement(link, "inertial")
            ET.SubElement(inertial, "origin", xyz=numbers(m.body_ipos[body]),
                          rpy=numbers(rpy(m.body_iquat[body])))
            ET.SubElement(inertial, "mass", value=str(max(float(m.body_mass[body]), 1e-6)))
            inertia = np.maximum(m.body_inertia[body], 1e-9)
            ET.SubElement(inertial, "inertia", ixx=str(inertia[0]), iyy=str(inertia[1]),
                          izz=str(inertia[2]), ixy="0", ixz="0", iyz="0")
            joint_id = m.body_jntadr[body] if m.body_jntnum[body] else -1
            movable = joint_id >= 0 and m.joint(joint_id).name in self.arm_joint_names
            joint_name = m.joint(joint_id).name if movable else name + "_fixed"
            parent = m.body(int(m.body_parentid[body])).name or "world"
            joint = ET.SubElement(root, "joint", name=joint_name, type="revolute" if movable else "fixed")
            ET.SubElement(joint, "parent", link=parent)
            ET.SubElement(joint, "child", link=name)
            ET.SubElement(joint, "origin", xyz=numbers(m.body_pos[body]),
                          rpy=numbers(rpy(m.body_quat[body])))
            if movable:
                if np.linalg.norm(m.jnt_pos[joint_id]) > 1e-10:
                    raise ValueError("URDF export needs zero-offset arm joints")
                ET.SubElement(joint, "axis", xyz=numbers(m.jnt_axis[joint_id]))
                axis_index = self.arm_joint_names.index(joint_name) % 6
                lower, upper = PLANNING_LIMITS[axis_index]
                ET.SubElement(joint, "limit", lower=str(max(lower, m.jnt_range[joint_id, 0])),
                              upper=str(min(upper, m.jnt_range[joint_id, 1])), effort="330", velocity="1.0")
            spheres = []
            for geom in range(m.body_geomadr[body], m.body_geomadr[body] + m.body_geomnum[body]):
                if m.geom_contype[geom] or m.geom_conaffinity[geom]:
                    spheres.extend(self._sphere_cover(geom))
            if spheres:
                self.spheres[name] = spheres
        for side in self.arms:
            site = m.site(f"{side}_gripper_pinch").id
            ET.SubElement(root, "link", name=f"{side}_tcp")
            joint = ET.SubElement(root, "joint", name=f"{side}_tcp_fixed", type="fixed")
            ET.SubElement(joint, "parent", link=m.body(int(m.site_bodyid[site])).name)
            ET.SubElement(joint, "child", link=f"{side}_tcp")
            ET.SubElement(joint, "origin", xyz=numbers(m.site_pos[site]),
                          rpy=numbers(rpy(m.site_quat[site])))
        ET.indent(root)
        ET.ElementTree(root).write(self.urdf_path, encoding="unicode", xml_declaration=True)

    def _collision_ignore(self):
        m = self.model
        ignored = {name: [] for name in self.spheres}
        for first, second in itertools.combinations(self.spheres, 2):
            if first.split("_")[0] != second.split("_")[0]:
                continue  # Never suppress checks between the two arms.
            a, b = m.body(first).id, m.body(second).id
            near = (m.body_parentid[a] == b or m.body_parentid[b] == a or
                    m.body_parentid[m.body_parentid[a]] == b or
                    m.body_parentid[m.body_parentid[b]] == a)
            gripper = ("gripper" in first and "gripper" in second) or (
                "gripper" in first and any(w in second for w in ("wrist_2", "wrist_3"))) or (
                "gripper" in second and any(w in first for w in ("wrist_2", "wrist_3")))
            if near or gripper:
                ignored[first].append(second)
        return ignored

    def robot_config(self, side, current_joints):
        ignore = {name: list(others) for name, others in self.ignore.items()}
        ignore[f"{side}_tcp"] = [n for n in self.spheres
                                    if n.startswith(side + "_") and ("gripper" in n or "wrist_2" in n or "wrist_3" in n)]
        return {"robot_cfg": {"kinematics": {
            "urdf_path": str(self.urdf_path.resolve()), "base_link": "world",
            "tool_frames": [f"{side}_tcp"],
            "collision_link_names": list(self.spheres) + [f"{side}_tcp"], "collision_spheres": copy.deepcopy(self.spheres),
            "self_collision_ignore": ignore, "collision_sphere_buffer": 0.002,
            "self_collision_buffer": {name: 0.0 for name in list(self.spheres) + [f"{side}_tcp"]},
            "lock_joints": {n: float(current_joints[n]) for a in self.arms if a != side for n in arm_names(a)},
            "extra_collision_spheres": {f"{side}_tcp": 1},
            "cspace": {"joint_names": self.arm_joint_names,
                       "default_joint_position": [float(current_joints[n]) for n in self.arm_joint_names],
                       "null_space_weight": [1.0] * len(self.arm_joint_names),
                       "cspace_distance_weight": [1.0] * len(self.arm_joint_names),
                       "max_acceleration": 2.0, "max_jerk": 30.0, "position_limit_clip": 0.01},
        }}}

    def world_config(self, objects, exclude=None):
        m, d = self.model, self.data
        boxes = {}
        for geom in range(m.ngeom):
            if m.body(int(m.geom_bodyid[geom])).name != "table":
                continue
            boxes[f"table_{geom}"] = {"dims": (2 * m.geom_size[geom]).tolist(),
                                       "pose": d.geom_xpos[geom].tolist() + quat_wxyz(d.geom_xmat[geom])}
        boxes["ground"] = {"dims": [50.0, 50.0, 0.05], "pose": [0, 0, -0.025, 1, 0, 0, 0]}
        # Conservative AABBs for global cuRobo paths. Local extraction/insertion
        # is checked against the real bore geometry by validate_dual_path.
        for body_name in self.static_bodies():
            body = m.body(body_name).id
            low, high = np.full(3, np.inf), np.full(3, -np.inf)
            for geom in range(m.body_geomadr[body], m.body_geomadr[body] + m.body_geomnum[body]):
                rot = d.geom_xmat[geom].reshape(3, 3)
                center = d.geom_xpos[geom] + rot @ m.geom_aabb[geom, :3]
                half = np.abs(rot) @ m.geom_aabb[geom, 3:]
                low, high = np.minimum(low, center-half), np.maximum(high, center+half)
            boxes[body_name] = {"dims": (high-low).tolist(), "pose": ((high+low)/2).tolist()+[1,0,0,0]}
        for name, pose in objects.items():
            if name != exclude:
                boxes[name] = {"dims": [0.06, 0.06, 0.06], "pose": list(pose)}
        return {"cuboid": boxes}

    def static_bodies(self):
        """Scene equipment (fixture, trays, stands, conveyor belt): top-level, collision geometry, no free joint.

        A body on its own slide/hinge joint (the moving conveyor belt) is equipment too: its
        bounding box does not change as it slides along itself, so it is a valid static obstacle.
        """
        m = self.model
        names = []
        for b in range(1, m.nbody):
            name = m.body(b).name
            free = any(int(m.jnt_type[j]) == int(mj.mjtJoint.mjJNT_FREE)
                       for j in range(m.body_jntadr[b], m.body_jntadr[b] + m.body_jntnum[b]))
            if not name or name == "table" or name.startswith(self.arm_body_prefixes) or free:
                continue
            if m.body_parentid[b] != 0:
                continue
            if any(m.geom_contype[g] or m.geom_conaffinity[g] for g in range(m.body_geomadr[b], m.body_geomadr[b] + m.body_geomnum[b])):
                names.append(name)
        return names

    def group_robot_config(self, sides, current_joints):
        """One planning model for a subset of arms; all other arms are locked obstacles."""
        sides = list(sides)
        config = self.robot_config(sides[0], current_joints)
        kin = config["robot_cfg"]["kinematics"]
        locked = {n: float(current_joints[n]) for a in self.arms if a not in sides for n in arm_names(a)}
        kin["lock_joints"] = locked or None
        kin["tool_frames"] = [f"{s}_tcp" for s in sides]
        for side in sides[1:]:
            kin["collision_link_names"].append(f"{side}_tcp")
            kin["extra_collision_spheres"][f"{side}_tcp"] = 1
            kin["self_collision_buffer"][f"{side}_tcp"] = 0.0
            kin["self_collision_ignore"][f"{side}_tcp"] = [
                n for n in self.spheres if n.startswith(side + "_") and
                ("gripper" in n or "wrist_2" in n or "wrist_3" in n)]
        return config

    def dual_robot_config(self, current_joints):
        return self.group_robot_config(self.arms, current_joints)

    def validate_dual_path(self, names, positions, current_joints, objects, targets=None, carrying=False, carried_targets=None):
        """Validate BOTH moving arms and both payloads at the same trajectory time."""
        targets = targets or {}
        carried_targets = (targets if carrying else {}) if carried_targets is None else carried_targets
        self.set_joints(current_joints)
        for name, pose in objects.items():
            self.set_object(name, pose)
        original = self.data.qpos.copy()
        offsets = {}
        if carried_targets:
            for side, name in carried_targets.items():
                p, q = self.tcp(side)
                r = rotation(q)
                offsets[side] = (r.inv().apply(np.asarray(objects[name][:3]) - p),
                                 r.inv() * rotation(objects[name][3:]))
        samples = [positions[0]]
        for previous, point in zip(positions[:-1], positions[1:]):
            steps = max(1, int(np.ceil(np.max(np.abs(point - previous)) / 0.01)))
            samples.extend(previous + (point - previous) * i / steps for i in range(1, steps + 1))
        minimum, checks = 10.0, 0
        stride = max(1, len(samples) // 20)
        joint_addresses = np.array([self.model.jnt_qposadr[self.model.joint(n).id] for n in names])
        object_addresses = {name: self.model.jnt_qposadr[self.model.body_jntadr[self.model.body(name).id]]
                            for name in targets.values()}
        try:
            for index, point in enumerate(samples):
                self.data.qpos[joint_addresses] = point
                mj.mj_kinematics(self.model, self.data)
                if carried_targets:
                    for side, name in carried_targets.items():
                        p, q = self.tcp(side)
                        r = rotation(q)
                        local_p, local_r = offsets[side]
                        adr = object_addresses[name]
                        self.data.qpos[adr:adr+7] = (p + r.apply(local_p)).tolist() + np.roll((r * local_r).as_quat(), 1).tolist()
                    mj.mj_kinematics(self.model, self.data)
                # Only geometric contacts are needed here. Do not solve dynamics
                # or equality forces for every hypothetical trajectory sample.
                mj.mj_collision(self.model, self.data)
                if index % stride == 0 or index == len(samples) - 1:
                    minimum = min(minimum, self.inter_arm_clearance()); checks += 1
                for contact in self.data.contact[:self.data.ncon]:
                    if contact.dist >= -0.0015:
                        continue
                    bodies = [self.model.body(int(self.model.geom_bodyid[g])).name
                              for g in (contact.geom1, contact.geom2)]
                    intended = any(name in bodies and any(b.startswith(side + "_gripper") for b in bodies)
                                   for side, name in targets.items())
                    if intended:
                        continue
                    payload_contact = any(name in bodies for name in carried_targets.values())
                    robot_contact = any(b.startswith(self.arm_body_prefixes) for b in bodies)
                    if payload_contact and "table" in bodies and contact.dist >= -0.002:
                        continue
                    if robot_contact or payload_contact:
                        raise RuntimeError(f"Synchronized path collision: {bodies}, penetration={contact.dist:.4f} m")
        finally:
            self.data.qpos[:] = original
            mj.mj_forward(self.model, self.data)
        return {"samples": len(samples), "checked_joint_step_rad": 0.01,
                "min_sampled_arm_clearance_m": float(minimum), "clearance_samples": checks}

    def validate_path(self, side, names, positions, current_joints, objects,
                      target=None, carrying=False):
        """Independent mesh/capsule check at <=0.01 rad joint increments."""
        self.set_joints(current_joints)
        for name, pose in objects.items():
            self.set_object(name, pose)
        original = self.data.qpos.copy()
        tcp_start, tcp_quat = self.tcp(side)
        payload_offset = None
        if carrying:
            tcp_rotation = rotation(tcp_quat)
            payload_offset = tcp_rotation.inv().apply(np.asarray(objects[target][:3]) - tcp_start)
            payload_rotation = tcp_rotation.inv() * rotation(objects[target][3:])
        try:
            samples = [positions[0]]
            for previous, point in zip(positions[:-1], positions[1:]):
                steps = max(1, int(np.ceil(np.max(np.abs(point - previous)) / 0.01)))
                samples.extend(previous + (point - previous) * i / steps for i in range(1, steps + 1))
            minimum_clearance = 10.0
            clearance_samples = 0
            stride = max(1, len(samples) // 20)
            for index, point in enumerate(samples):
                self.set_joints(dict(zip(names, point)))
                if carrying:
                    pos, quat = self.tcp(side)
                    rot = rotation(quat)
                    self.set_object(target, list(pos + rot.apply(payload_offset)) +
                                    np.roll((rot * payload_rotation).as_quat(), 1).tolist())
                if index % stride == 0 or index == len(samples) - 1:
                    minimum_clearance = min(minimum_clearance, self.inter_arm_clearance())
                    clearance_samples += 1
                for contact in self.data.contact[:self.data.ncon]:
                    if contact.dist >= -0.0015:
                        continue
                    bodies = [self.model.body(int(self.model.geom_bodyid[g])).name
                              for g in (contact.geom1, contact.geom2)]
                    if carrying and target in bodies and not any(b.startswith(side + "_gripper") for b in bodies):
                        if "table" not in bodies or contact.dist < -0.002:
                            raise RuntimeError(f"Payload path collision: {bodies}, penetration={contact.dist:.4f} m")
                    if not any(b.startswith(side + "_") for b in bodies):
                        continue
                    if target in bodies and any("gripper" in b for b in bodies):
                        continue  # Intended gripper/object contact only.
                    raise RuntimeError(f"MuJoCo path collision: {bodies}, penetration={contact.dist:.4f} m")
        finally:
            self.data.qpos[:] = original
            mj.mj_forward(self.model, self.data)
        return {"samples": len(samples), "checked_joint_step_rad": 0.01,
                "min_sampled_arm_clearance_m": float(minimum_clearance), "clearance_samples": clearance_samples}
