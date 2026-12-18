"""Pure-Python SE(3) homogeneous transformation math, kinematic tree topology, and FK solver."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from urdf_xray.models import (
    CameraSensorSpec,
    JointSpec,
    Mat3,
    Mat4,
    PoseRPY,
    RobotModel,
    Vec3,
)

IDENTITY_ROT3: Mat3 = (
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, 0.0, 1.0),
)

IDENTITY_SE3: Mat4 = (
    (1.0, 0.0, 0.0, 0.0),
    (0.0, 1.0, 0.0, 0.0),
    (0.0, 0.0, 1.0, 0.0),
    (0.0, 0.0, 0.0, 1.0),
)

_PRIMES: tuple[int, ...] = (
    2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53, 59, 61, 67, 71
)


def vec3_norm(v: Vec3) -> float:
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def vec3_normalize(v: Vec3) -> tuple[Vec3, float]:
    n = vec3_norm(v)
    if n <= 1e-12:
        return ((0.0, 0.0, 0.0), 0.0)
    return ((v[0] / n, v[1] / n, v[2] / n), n)


def vec3_sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def rpy_to_rot3(roll: float, pitch: float, yaw: float) -> Mat3:
    """Convert URDF fixed-axis XYZ roll-pitch-yaw (radians) to a 3x3 rotation matrix."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def rot3_to_rpy(rot: Mat3) -> Vec3:
    """Extract URDF fixed-axis XYZ (roll, pitch, yaw) in radians from a 3x3 rotation matrix."""
    sp = -rot[2][0]
    if abs(sp) < 0.9999999:
        pitch = math.asin(max(-1.0, min(1.0, sp)))
        roll = math.atan2(rot[2][1], rot[2][2])
        yaw = math.atan2(rot[1][0], rot[0][0])
    else:
        pitch = math.copysign(math.pi / 2.0, sp)
        yaw = 0.0
        roll = math.atan2(rot[0][1], rot[1][1]) if sp > 0.0 else math.atan2(-rot[0][1], rot[1][1])
    return (roll, pitch, yaw)


def axis_angle_to_rot3(axis: Vec3, theta: float) -> Mat3:
    """Rodrigues' rotation formula exp([w]_x * theta) for an arbitrary rotation axis."""
    unit, norm = vec3_normalize(axis)
    if norm <= 1e-12 or abs(theta) <= 1e-15:
        return IDENTITY_ROT3
    ux, uy, uz = unit
    c = math.cos(theta)
    s = math.sin(theta)
    v = 1.0 - c
    return (
        (ux * ux * v + c, ux * uy * v - uz * s, ux * uz * v + uy * s),
        (uy * ux * v + uz * s, uy * uy * v + c, uy * uz * v - ux * s),
        (uz * ux * v - uy * s, uz * uy * v + ux * s, uz * uz * v + c),
    )


def rot3_mul_vec(rot: Mat3, v: Vec3) -> Vec3:
    return (
        rot[0][0] * v[0] + rot[0][1] * v[1] + rot[0][2] * v[2],
        rot[1][0] * v[0] + rot[1][1] * v[1] + rot[1][2] * v[2],
        rot[2][0] * v[0] + rot[2][1] * v[1] + rot[2][2] * v[2],
    )


def se3_from_rot_trans(rot: Mat3, trans: Vec3) -> Mat4:
    return (
        (rot[0][0], rot[0][1], rot[0][2], trans[0]),
        (rot[1][0], rot[1][1], rot[1][2], trans[1]),
        (rot[2][0], rot[2][1], rot[2][2], trans[2]),
        (0.0, 0.0, 0.0, 1.0),
    )


def se3_from_pose_rpy(pose: PoseRPY) -> Mat4:
    rot = rpy_to_rot3(pose.rpy[0], pose.rpy[1], pose.rpy[2])
    return se3_from_rot_trans(rot, pose.xyz)


def se3_mul(a: Mat4, b: Mat4) -> Mat4:
    """Multiply two 4x4 SE(3) homogeneous transformation matrices."""
    r0 = (
        a[0][0] * b[0][0] + a[0][1] * b[1][0] + a[0][2] * b[2][0],
        a[0][0] * b[0][1] + a[0][1] * b[1][1] + a[0][2] * b[2][1],
        a[0][0] * b[0][2] + a[0][1] * b[1][2] + a[0][2] * b[2][2],
        a[0][0] * b[0][3] + a[0][1] * b[1][3] + a[0][2] * b[2][3] + a[0][3],
    )
    r1 = (
        a[1][0] * b[0][0] + a[1][1] * b[1][0] + a[1][2] * b[2][0],
        a[1][0] * b[0][1] + a[1][1] * b[1][1] + a[1][2] * b[2][1],
        a[1][0] * b[0][2] + a[1][1] * b[1][2] + a[1][2] * b[2][2],
        a[1][0] * b[0][3] + a[1][1] * b[1][3] + a[1][2] * b[2][3] + a[1][3],
    )
    r2 = (
        a[2][0] * b[0][0] + a[2][1] * b[1][0] + a[2][2] * b[2][0],
        a[2][0] * b[0][1] + a[2][1] * b[1][1] + a[2][2] * b[2][1],
        a[2][0] * b[0][2] + a[2][1] * b[1][2] + a[2][2] * b[2][2],
        a[2][0] * b[0][3] + a[2][1] * b[1][3] + a[2][2] * b[2][3] + a[2][3],
    )
    return (r0, r1, r2, (0.0, 0.0, 0.0, 1.0))


def se3_inv(mat: Mat4) -> Mat4:
    """Analytic SE(3) rigid transformation inverse [R^T, -R^T * t; 0, 1]."""
    r00, r01, r02, tx = mat[0]
    r10, r11, r12, ty = mat[1]
    r20, r21, r22, tz = mat[2]
    itx = -(r00 * tx + r10 * ty + r20 * tz)
    ity = -(r01 * tx + r11 * ty + r21 * tz)
    itz = -(r02 * tx + r12 * ty + r22 * tz)
    return (
        (r00, r10, r20, itx),
        (r01, r11, r21, ity),
        (r02, r12, r22, itz),
        (0.0, 0.0, 0.0, 1.0),
    )


def se3_extract_rot(mat: Mat4) -> Mat3:
    return (
        (mat[0][0], mat[0][1], mat[0][2]),
        (mat[1][0], mat[1][1], mat[1][2]),
        (mat[2][0], mat[2][1], mat[2][2]),
    )


def se3_extract_trans(mat: Mat4) -> Vec3:
    return (mat[0][3], mat[1][3], mat[2][3])


def se3_transform_point(mat: Mat4, pt: Vec3) -> Vec3:
    return (
        mat[0][0] * pt[0] + mat[0][1] * pt[1] + mat[0][2] * pt[2] + mat[0][3],
        mat[1][0] * pt[0] + mat[1][1] * pt[1] + mat[1][2] * pt[2] + mat[1][3],
        mat[2][0] * pt[0] + mat[2][1] * pt[1] + mat[2][2] * pt[2] + mat[2][3],
    )


def joint_local_transform(joint: JointSpec, q: float) -> Mat4:
    """Compute parent-to-child SE(3) matrix T_origin * T_motion(axis, q)."""
    t_origin = se3_from_pose_rpy(joint.origin)
    if joint.joint_type in {"revolute", "continuous"}:
        r_motion = axis_angle_to_rot3(joint.axis, q)
        t_motion = se3_from_rot_trans(r_motion, (0.0, 0.0, 0.0))
        return se3_mul(t_origin, t_motion)
    if joint.joint_type == "prismatic":
        unit, norm = vec3_normalize(joint.axis)
        disp = (unit[0] * q, unit[1] * q, unit[2] * q) if norm > 1e-12 else (0.0, 0.0, 0.0)
        t_motion = se3_from_rot_trans(IDENTITY_ROT3, disp)
        return se3_mul(t_origin, t_motion)
    return t_origin


@dataclass(frozen=True)
class TopologyAnalysis:
    """Directed graph analysis of the URDF kinematic structure."""

    root_links: tuple[str, ...]
    leaf_links: tuple[str, ...]
    orphan_links: tuple[str, ...]
    unreachable_links: tuple[str, ...]
    missing_link_refs: tuple[tuple[str, str, str], ...]  # (joint_name, role, missing_link)
    multi_parent_links: tuple[tuple[str, tuple[str, ...]], ...]  # (child_link, joint_names)
    cycles: tuple[tuple[str, ...], ...]
    parent_to_joints: dict[str, tuple[JointSpec, ...]]
    child_to_joint: dict[str, JointSpec]
    link_depths: dict[str, int]

    @property
    def is_valid_tree(self) -> bool:
        return (
            len(self.root_links) == 1
            and not self.orphan_links
            and not self.unreachable_links
            and not self.missing_link_refs
            and not self.multi_parent_links
            and not self.cycles
        )


def analyze_topology(robot: RobotModel) -> TopologyAnalysis:
    """Inspect kinematic graph for roots, leaves, cycles, missing links, and disconnected islands."""
    known_links = set(robot.links.keys())
    missing_refs: list[tuple[str, str, str]] = []
    incoming_joints: dict[str, list[JointSpec]] = {name: [] for name in robot.links}
    outgoing_joints: dict[str, list[JointSpec]] = {name: [] for name in robot.links}

    valid_joints: list[JointSpec] = []
    for joint in robot.joints:
        parent_ok = joint.parent in known_links
        child_ok = joint.child in known_links
        if not parent_ok:
            missing_refs.append((joint.name, "parent", joint.parent or "<empty>"))
        if not child_ok:
            missing_refs.append((joint.name, "child", joint.child or "<empty>"))
        if parent_ok and child_ok:
            outgoing_joints[joint.parent].append(joint)
            incoming_joints[joint.child].append(joint)
            valid_joints.append(joint)

    multi_parents: list[tuple[str, tuple[str, ...]]] = []
    child_to_joint: dict[str, JointSpec] = {}
    for link_name, in_list in incoming_joints.items():
        if in_list:
            child_to_joint[link_name] = in_list[0]
        if len(in_list) > 1:
            multi_parents.append((link_name, tuple(j.name for j in in_list)))

    # 3-color DFS cycle detection over valid joints
    color: dict[str, int] = {name: 0 for name in robot.links}  # 0=white, 1=gray, 2=black
    stack: list[str] = []
    cycles: list[tuple[str, ...]] = []
    seen_cycle_sets: set[frozenset[str]] = set()

    def _dfs_cycle(node: str) -> None:
        color[node] = 1
        stack.append(node)
        for j in outgoing_joints[node]:
            nxt = j.child
            if color[nxt] == 1:
                idx = stack.index(nxt)
                cyc = tuple([*stack[idx:], nxt])
                key = frozenset(cyc)
                if key not in seen_cycle_sets:
                    seen_cycle_sets.add(key)
                    cycles.append(cyc)
            elif color[nxt] == 0:
                _dfs_cycle(nxt)
        stack.pop()
        color[node] = 2

    for link_name in robot.links:
        if color[link_name] == 0:
            _dfs_cycle(link_name)

    # Identify candidate roots (in-degree == 0)
    in_degree_zero = [name for name in robot.links if len(incoming_joints[name]) == 0]
    orphan_links: list[str] = []
    connected_roots: list[str] = []
    if len(robot.links) > 1:
        for name in in_degree_zero:
            if len(outgoing_joints[name]) == 0:
                orphan_links.append(name)
            else:
                connected_roots.append(name)
    else:
        connected_roots = list(in_degree_zero)

    root_links = tuple(connected_roots) if connected_roots else tuple(in_degree_zero[:1])

    # Compute BFS reachability and link depth from primary root(s)
    link_depths: dict[str, int] = {}
    queue: list[str] = []
    for r in root_links:
        link_depths[r] = 0
        queue.append(r)

    head = 0
    while head < len(queue):
        curr = queue[head]
        head += 1
        curr_depth = link_depths[curr]
        for j in outgoing_joints[curr]:
            if j.child not in link_depths:
                link_depths[j.child] = curr_depth + 1
                queue.append(j.child)

    unreachable = [
        name
        for name in robot.links
        if name not in link_depths and name not in orphan_links
    ]

    leaf_links = [
        name
        for name in link_depths
        if len(outgoing_joints[name]) == 0
    ]

    parent_to_joints = {k: tuple(v) for k, v in outgoing_joints.items()}

    return TopologyAnalysis(
        root_links=root_links,
        leaf_links=tuple(leaf_links),
        orphan_links=tuple(orphan_links),
        unreachable_links=tuple(unreachable),
        missing_link_refs=tuple(missing_refs),
        multi_parent_links=tuple(multi_parents),
        cycles=tuple(cycles),
        parent_to_joints=parent_to_joints,
        child_to_joint=child_to_joint,
        link_depths=link_depths,
    )


@dataclass(frozen=True)
class LinkWorldState:
    """World-frame SE(3) pose and Center-of-Mass state of a link."""

    name: str
    transform: Mat4
    position: Vec3
    rpy: Vec3
    mass: float
    com_world: Vec3 | None


@dataclass(frozen=True)
class JointWorldState:
    """World-frame SE(3) pose and world axis vector of a joint."""

    name: str
    joint_type: str
    value: float
    transform: Mat4
    position: Vec3
    rpy: Vec3
    axis_world: Vec3


@dataclass(frozen=True)
class CameraWorldFrustum:
    """World-frame 3D FOV frustum geometry for a robot camera sensor."""

    sensor: CameraSensorSpec
    transform: Mat4
    origin: Vec3
    rpy: Vec3
    forward_dir: Vec3
    near_corners: tuple[Vec3, Vec3, Vec3, Vec3]
    far_corners: tuple[Vec3, Vec3, Vec3, Vec3]

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.sensor.name,
            "link_name": self.sensor.link_name,
            "origin": [round(v, 6) for v in self.origin],
            "rpy": [round(v, 6) for v in self.rpy],
            "forward_dir": [round(v, 6) for v in self.forward_dir],
            "near_corners": [[round(c, 6) for c in pt] for pt in self.near_corners],
            "far_corners": [[round(c, 6) for c in pt] for pt in self.far_corners],
        }


@dataclass(frozen=True)
class FKResult:
    """Complete Forward-Kinematics world state at a given joint configuration."""

    joint_positions: dict[str, float]
    link_states: dict[str, LinkWorldState]
    joint_states: dict[str, JointWorldState]
    camera_frustums: tuple[CameraWorldFrustum, ...]
    total_mass: float
    global_com: Vec3
    base_link: str | None
    end_effector_link: str | None

    def to_dict(self) -> dict[str, Any]:
        ee_pose: dict[str, Any] | None = None
        if self.end_effector_link and self.end_effector_link in self.link_states:
            ee = self.link_states[self.end_effector_link]
            ee_pose = {
                "link": ee.name,
                "xyz": [round(v, 6) for v in ee.position],
                "rpy_rad": [round(v, 6) for v in ee.rpy],
                "rpy_deg": [round(math.degrees(v), 3) for v in ee.rpy],
            }
        return {
            "base_link": self.base_link,
            "end_effector": ee_pose,
            "total_mass_kg": round(self.total_mass, 6),
            "global_com_xyz": [round(v, 6) for v in self.global_com],
            "joint_positions": {k: round(v, 6) for k, v in self.joint_positions.items()},
            "links": {
                name: {
                    "xyz": [round(v, 6) for v in st.position],
                    "rpy_rad": [round(v, 6) for v in st.rpy],
                    "mass_kg": round(st.mass, 6),
                    "com_xyz": [round(v, 6) for v in st.com_world] if st.com_world else None,
                }
                for name, st in self.link_states.items()
            },
            "cameras": [cam.to_dict() for cam in self.camera_frustums],
        }


@dataclass(frozen=True)
class ReachEnvelope:
    """Sampled & upper-bounded workspace reach envelope of the primary kinematic chain."""

    base_link: str | None
    end_effector_link: str | None
    min_reach_m: float
    max_reach_m: float
    chain_upper_bound_m: float
    aabb_min: Vec3
    aabb_max: Vec3
    samples_evaluated: int

    def to_dict(self) -> dict[str, Any]:
        return {
            "base_link": self.base_link,
            "end_effector_link": self.end_effector_link,
            "min_reach_m": round(self.min_reach_m, 5),
            "max_reach_m": round(self.max_reach_m, 5),
            "chain_upper_bound_m": round(self.chain_upper_bound_m, 5),
            "aabb_min": [round(v, 5) for v in self.aabb_min],
            "aabb_max": [round(v, 5) for v in self.aabb_max],
            "samples_evaluated": self.samples_evaluated,
        }


def select_primary_end_effector(robot: RobotModel, topology: TopologyAnalysis) -> str | None:
    """Choose the primary end-effector leaf link (preferring non-camera tool/gripper leaves)."""
    if not topology.leaf_links:
        if topology.link_depths:
            return max(topology.link_depths.items(), key=lambda kv: kv[1])[0]
        return next(iter(robot.links.keys())) if robot.links else None

    camera_links = {c.link_name for c in robot.cameras}
    non_cam_leaves = [name for name in topology.leaf_links if name not in camera_links]
    candidates = non_cam_leaves if non_cam_leaves else list(topology.leaf_links)
    return max(candidates, key=lambda name: topology.link_depths.get(name, 0))


def _compute_camera_frustum(
    cam: CameraSensorSpec, link_transform: Mat4
) -> CameraWorldFrustum:
    t_cam = se3_mul(link_transform, se3_from_pose_rpy(cam.origin))
    rot = se3_extract_rot(t_cam)
    origin = se3_extract_trans(t_cam)
    rpy = rot3_to_rpy(rot)

    th = math.tan(max(0.05, min(2.8, cam.horizontal_fov_rad)) * 0.5)
    tv = th / max(0.2, cam.aspect_ratio)
    dn = cam.near_clip
    df = cam.far_clip

    if cam.optical_forward_axis == "+z":
        forward_local: Vec3 = (0.0, 0.0, 1.0)
        near_local = (
            (-dn * th, -dn * tv, dn),
            (dn * th, -dn * tv, dn),
            (dn * th, dn * tv, dn),
            (-dn * th, dn * tv, dn),
        )
        far_local = (
            (-df * th, -df * tv, df),
            (df * th, -df * tv, df),
            (df * th, df * tv, df),
            (-df * th, df * tv, df),
        )
    else:
        forward_local = (1.0, 0.0, 0.0)
        near_local = (
            (dn, dn * th, dn * tv),
            (dn, -dn * th, dn * tv),
            (dn, -dn * th, -dn * tv),
            (dn, dn * th, -dn * tv),
        )
        far_local = (
            (df, df * th, df * tv),
            (df, -df * th, df * tv),
            (df, -df * th, -df * tv),
            (df, df * th, -df * tv),
        )

    fwd_world = rot3_mul_vec(rot, forward_local)
    near_world = (
        se3_transform_point(t_cam, near_local[0]),
        se3_transform_point(t_cam, near_local[1]),
        se3_transform_point(t_cam, near_local[2]),
        se3_transform_point(t_cam, near_local[3]),
    )
    far_world = (
        se3_transform_point(t_cam, far_local[0]),
        se3_transform_point(t_cam, far_local[1]),
        se3_transform_point(t_cam, far_local[2]),
        se3_transform_point(t_cam, far_local[3]),
    )
    return CameraWorldFrustum(
        sensor=cam,
        transform=t_cam,
        origin=origin,
        rpy=rpy,
        forward_dir=fwd_world,
        near_corners=near_world,
        far_corners=far_world,
    )


def solve_forward_kinematics(
    robot: RobotModel,
    joint_positions: dict[str, float] | None = None,
    clamp_limits: bool = False,
    topology: TopologyAnalysis | None = None,
) -> FKResult:
    """Compute world-frame SE(3) poses, link CoMs, global CoM, and camera frustums."""
    topo = topology if topology is not None else analyze_topology(robot)
    requested = joint_positions or {}

    resolved_q: dict[str, float] = {}
    for joint in robot.joints:
        q = float(requested.get(joint.name, 0.0))
        if clamp_limits and joint.limit is not None and joint.joint_type in {"revolute", "prismatic"}:
            if joint.limit.lower is not None:
                q = max(joint.limit.lower, q)
            if joint.limit.upper is not None:
                q = min(joint.limit.upper, q)
        resolved_q[joint.name] = q

    link_transforms: dict[str, Mat4] = {}
    joint_states: dict[str, JointWorldState] = {}

    seeds = list(topo.root_links) if topo.root_links else list(robot.links.keys())[:1]
    queue: list[str] = []
    for root_name in seeds:
        if root_name in robot.links and root_name not in link_transforms:
            link_transforms[root_name] = IDENTITY_SE3
            queue.append(root_name)

    # Also place orphan/unreachable links at identity if needed so inspection never crashes on flawed URDFs
    head = 0
    while head < len(queue):
        parent_name = queue[head]
        head += 1
        t_parent = link_transforms[parent_name]
        for joint in topo.parent_to_joints.get(parent_name, ()):
            if joint.child in link_transforms:
                # Cycle guard: do not re-traverse already visited links
                continue
            q_val = resolved_q.get(joint.name, 0.0)
            t_local = joint_local_transform(joint, q_val)
            t_child = se3_mul(t_parent, t_local)
            link_transforms[joint.child] = t_child

            rot_child = se3_extract_rot(t_child)
            unit_axis, _ = vec3_normalize(joint.axis)
            axis_world = rot3_mul_vec(rot_child, unit_axis)
            joint_states[joint.name] = JointWorldState(
                name=joint.name,
                joint_type=joint.joint_type,
                value=q_val,
                transform=t_child,
                position=se3_extract_trans(t_child),
                rpy=rot3_to_rpy(rot_child),
                axis_world=axis_world,
            )
            queue.append(joint.child)

    for link_name in robot.links:
        if link_name not in link_transforms:
            link_transforms[link_name] = IDENTITY_SE3

    link_states: dict[str, LinkWorldState] = {}
    total_mass = 0.0
    weighted_cx = 0.0
    weighted_cy = 0.0
    weighted_cz = 0.0

    for link_name, link in robot.links.items():
        t_link = link_transforms[link_name]
        pos = se3_extract_trans(t_link)
        rpy = rot3_to_rpy(se3_extract_rot(t_link))
        mass = 0.0
        com_world: Vec3 | None = None
        if link.inertial is not None:
            mass = link.inertial.mass
            com_world = se3_transform_point(t_link, link.inertial.origin.xyz)
            if mass > 0.0 and math.isfinite(mass):
                total_mass += mass
                weighted_cx += mass * com_world[0]
                weighted_cy += mass * com_world[1]
                weighted_cz += mass * com_world[2]
        link_states[link_name] = LinkWorldState(
            name=link_name,
            transform=t_link,
            position=pos,
            rpy=rpy,
            mass=mass,
            com_world=com_world,
        )

    if total_mass > 0.0:
        global_com: Vec3 = (
            weighted_cx / total_mass,
            weighted_cy / total_mass,
            weighted_cz / total_mass,
        )
    else:
        global_com = (0.0, 0.0, 0.0)

    frustums: list[CameraWorldFrustum] = []
    for cam in robot.cameras:
        if cam.link_name in link_transforms:
            frustums.append(_compute_camera_frustum(cam, link_transforms[cam.link_name]))

    base_link = (
        topo.root_links[0]
        if topo.root_links
        else (next(iter(robot.links.keys())) if robot.links else None)
    )
    ee_link = select_primary_end_effector(robot, topo)

    return FKResult(
        joint_positions=resolved_q,
        link_states=link_states,
        joint_states=joint_states,
        camera_frustums=tuple(frustums),
        total_mass=total_mass,
        global_com=global_com,
        base_link=base_link,
        end_effector_link=ee_link,
    )


def _halton(index: int, base: int) -> float:
    result = 0.0
    f = 1.0 / base
    i = index
    while i > 0:
        result += f * (i % base)
        i //= base
        f /= base
    return result


def _joint_sample_bounds(joint: JointSpec) -> tuple[float, float]:
    if joint.joint_type == "continuous":
        return (-math.pi, math.pi)
    if joint.joint_type == "revolute":
        lo = joint.limit.lower if (joint.limit and joint.limit.lower is not None) else -math.pi
        hi = joint.limit.upper if (joint.limit and joint.limit.upper is not None) else math.pi
        return (min(lo, hi), max(lo, hi))
    if joint.joint_type == "prismatic":
        lo = joint.limit.lower if (joint.limit and joint.limit.lower is not None) else -0.25
        hi = joint.limit.upper if (joint.limit and joint.limit.upper is not None) else 0.25
        return (min(lo, hi), max(lo, hi))
    return (0.0, 0.0)


def estimate_reach_envelope(
    robot: RobotModel,
    samples: int = 96,
    topology: TopologyAnalysis | None = None,
) -> ReachEnvelope:
    """Compute deterministic workspace reach envelope via quasi-random Halton sampling over joint bounds."""
    topo = topology if topology is not None else analyze_topology(robot)
    base_link = (
        topo.root_links[0]
        if topo.root_links
        else (next(iter(robot.links.keys())) if robot.links else None)
    )
    ee_link = select_primary_end_effector(robot, topo)

    if base_link is None or ee_link is None:
        return ReachEnvelope(
            base_link=base_link,
            end_effector_link=ee_link,
            min_reach_m=0.0,
            max_reach_m=0.0,
            chain_upper_bound_m=0.0,
            aabb_min=(0.0, 0.0, 0.0),
            aabb_max=(0.0, 0.0, 0.0),
            samples_evaluated=0,
        )

    # Compute analytic kinematic chain upper-bound from base_link to ee_link
    chain_upper = 0.0
    cursor = ee_link
    visited_chain: set[str] = set()
    while cursor in topo.child_to_joint and cursor not in visited_chain:
        visited_chain.add(cursor)
        j = topo.child_to_joint[cursor]
        chain_upper += vec3_norm(j.origin.xyz)
        if j.joint_type == "prismatic":
            lo, hi = _joint_sample_bounds(j)
            chain_upper += max(abs(lo), abs(hi))
        cursor = j.parent

    sliders = list(robot.slider_joints)
    configs: list[dict[str, float]] = [{}]
    if sliders:
        bounds = {j.name: _joint_sample_bounds(j) for j in sliders}
        configs.append({j.name: bounds[j.name][0] for j in sliders})
        configs.append({j.name: bounds[j.name][1] for j in sliders})
        configs.append(
            {j.name: 0.5 * (bounds[j.name][0] + bounds[j.name][1]) for j in sliders}
        )
        extra = max(0, samples - len(configs))
        for s_idx in range(1, extra + 1):
            cfg: dict[str, float] = {}
            for dim, j in enumerate(sliders):
                prime = _PRIMES[dim % len(_PRIMES)]
                u = _halton(s_idx, prime)
                lo, hi = bounds[j.name]
                cfg[j.name] = lo + u * (hi - lo)
            configs.append(cfg)

    min_r = float("inf")
    max_r = 0.0
    xs: list[float] = []
    ys: list[float] = []
    zs: list[float] = []

    for cfg in configs:
        fk = solve_forward_kinematics(robot, cfg, topology=topo)
        base_pos = fk.link_states[base_link].position
        ee_pos = fk.link_states[ee_link].position
        delta = vec3_sub(ee_pos, base_pos)
        dist = vec3_norm(delta)
        min_r = min(min_r, dist)
        max_r = max(max_r, dist)
        xs.append(ee_pos[0])
        ys.append(ee_pos[1])
        zs.append(ee_pos[2])

    if min_r == float("inf"):
        min_r = 0.0

    return ReachEnvelope(
        base_link=base_link,
        end_effector_link=ee_link,
        min_reach_m=min_r,
        max_reach_m=max_r,
        chain_upper_bound_m=max(max_r, chain_upper),
        aabb_min=(min(xs), min(ys), min(zs)) if xs else (0.0, 0.0, 0.0),
        aabb_max=(max(xs), max(ys), max(zs)) if xs else (0.0, 0.0, 0.0),
        samples_evaluated=len(configs),
    )
