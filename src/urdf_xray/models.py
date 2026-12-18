"""Typed domain models for URDF robot kinematics, inertia tensors, sensors, and lint findings."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Any

Vec3 = tuple[float, float, float]
RGBA = tuple[float, float, float, float]
Mat3 = tuple[
    tuple[float, float, float],
    tuple[float, float, float],
    tuple[float, float, float],
]
Mat4 = tuple[
    tuple[float, float, float, float],
    tuple[float, float, float, float],
    tuple[float, float, float, float],
    tuple[float, float, float, float],
]

MOVABLE_JOINT_TYPES: frozenset[str] = frozenset(
    {"revolute", "continuous", "prismatic", "floating", "planar"}
)
SLIDER_JOINT_TYPES: frozenset[str] = frozenset({"revolute", "continuous", "prismatic"})
VALID_JOINT_TYPES: frozenset[str] = frozenset(
    {"revolute", "continuous", "prismatic", "fixed", "floating", "planar"}
)


class Severity(str, Enum):
    """Severity levels for URDF physics and simulation readiness findings."""

    CRITICAL = "critical"
    HIGH = "high"
    MEDIUM = "medium"
    LOW = "low"
    INFO = "info"

    @property
    def rank(self) -> int:
        ranks = {
            Severity.CRITICAL: 5,
            Severity.HIGH: 4,
            Severity.MEDIUM: 3,
            Severity.LOW: 2,
            Severity.INFO: 1,
        }
        return ranks[self]

    @property
    def penalty(self) -> int:
        penalties = {
            Severity.CRITICAL: 30,
            Severity.HIGH: 15,
            Severity.MEDIUM: 8,
            Severity.LOW: 4,
            Severity.INFO: 1,
        }
        return penalties[self]


@dataclass(frozen=True)
class PoseRPY:
    """3D translation (meters) and fixed-axis XYZ roll-pitch-yaw orientation (radians)."""

    xyz: Vec3 = (0.0, 0.0, 0.0)
    rpy: Vec3 = (0.0, 0.0, 0.0)

    def to_dict(self) -> dict[str, list[float]]:
        return {
            "xyz": [round(v, 6) for v in self.xyz],
            "rpy": [round(v, 6) for v in self.rpy],
        }


@dataclass(frozen=True)
class InertiaTensor:
    """Symmetric 3x3 rigid-body inertia tensor (kg * m^2) about the link CoM frame."""

    ixx: float
    ixy: float
    ixz: float
    iyy: float
    iyz: float
    izz: float

    def as_matrix(self) -> Mat3:
        return (
            (self.ixx, self.ixy, self.ixz),
            (self.ixy, self.iyy, self.iyz),
            (self.ixz, self.iyz, self.izz),
        )

    def trace(self) -> float:
        return self.ixx + self.iyy + self.izz

    def determinant(self) -> float:
        return (
            self.ixx * (self.iyy * self.izz - self.iyz * self.iyz)
            - self.ixy * (self.ixy * self.izz - self.iyz * self.ixz)
            + self.ixz * (self.ixy * self.iyz - self.iyy * self.ixz)
        )

    def leading_principal_minors(self) -> tuple[float, float, float]:
        """Return Sylvester's leading principal minors (Delta_1, Delta_2, Delta_3)."""
        d1 = self.ixx
        d2 = self.ixx * self.iyy - self.ixy * self.ixy
        d3 = self.determinant()
        return (d1, d2, d3)

    def principal_moments(self) -> tuple[float, float, float]:
        """Compute exact sorted eigenvalues (lambda_1 <= lambda_2 <= lambda_3) of symmetric 3x3 matrix."""
        p1 = self.ixy * self.ixy + self.ixz * self.ixz + self.iyz * self.iyz
        if p1 <= 1e-30:
            vals = sorted((self.ixx, self.iyy, self.izz))
            return (vals[0], vals[1], vals[2])

        q = self.trace() / 3.0
        p2 = (
            (self.ixx - q) ** 2
            + (self.iyy - q) ** 2
            + (self.izz - q) ** 2
            + 2.0 * p1
        )
        p = math.sqrt(p2 / 6.0)
        if p <= 1e-30:
            return (q, q, q)

        inv_p = 1.0 / p
        b00 = (self.ixx - q) * inv_p
        b01 = self.ixy * inv_p
        b02 = self.ixz * inv_p
        b11 = (self.iyy - q) * inv_p
        b12 = self.iyz * inv_p
        b22 = (self.izz - q) * inv_p

        det_b = (
            b00 * (b11 * b22 - b12 * b12)
            - b01 * (b01 * b22 - b12 * b02)
            + b02 * (b01 * b12 - b11 * b02)
        )
        r = max(-1.0, min(1.0, 0.5 * det_b))
        phi = math.acos(r) / 3.0

        lam3 = q + 2.0 * p * math.cos(phi)
        lam1 = q + 2.0 * p * math.cos(phi + (2.0 * math.pi / 3.0))
        lam2 = 3.0 * q - lam3 - lam1
        ordered = sorted((lam1, lam2, lam3))
        return (ordered[0], ordered[1], ordered[2])

    def is_spd(self, eps: float = 1e-15) -> bool:
        """Return True iff the inertia matrix is strictly Symmetric Positive Definite."""
        if not all(
            math.isfinite(v)
            for v in (self.ixx, self.ixy, self.ixz, self.iyy, self.iyz, self.izz)
        ):
            return False
        d1, d2, d3 = self.leading_principal_minors()
        if d1 <= eps or d2 <= eps * eps or d3 <= eps * eps * eps:
            return False
        if self.iyy <= eps or self.izz <= eps:
            return False
        lam1, _, _ = self.principal_moments()
        return lam1 > eps

    def to_dict(self) -> dict[str, Any]:
        d1, d2, d3 = self.leading_principal_minors()
        l1, l2, l3 = self.principal_moments()
        return {
            "ixx": self.ixx,
            "ixy": self.ixy,
            "ixz": self.ixz,
            "iyy": self.iyy,
            "iyz": self.iyz,
            "izz": self.izz,
            "principal_minors": [d1, d2, d3],
            "principal_moments": [l1, l2, l3],
            "is_spd": self.is_spd(),
        }


@dataclass(frozen=True)
class InertialSpec:
    """Inertial properties of a URDF link."""

    mass: float
    origin: PoseRPY = field(default_factory=PoseRPY)
    inertia: InertiaTensor = field(
        default_factory=lambda: InertiaTensor(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    )
    has_mass_tag: bool = True
    has_inertia_tag: bool = True


@dataclass(frozen=True)
class MaterialSpec:
    """Visual material RGBA color definition."""

    name: str
    rgba: RGBA = (0.56, 0.64, 0.74, 1.0)
    texture_filename: str | None = None


@dataclass(frozen=True)
class GeometrySpec:
    """URDF geometry primitive or mesh reference."""

    kind: str  # "box" | "cylinder" | "sphere" | "mesh" | "unknown"
    size: Vec3 | None = None
    radius: float | None = None
    length: float | None = None
    filename: str | None = None
    scale: Vec3 = (1.0, 1.0, 1.0)

    def to_dict(self) -> dict[str, Any]:
        payload: dict[str, Any] = {"kind": self.kind}
        if self.size is not None:
            payload["size"] = list(self.size)
        if self.radius is not None:
            payload["radius"] = self.radius
        if self.length is not None:
            payload["length"] = self.length
        if self.filename is not None:
            payload["filename"] = self.filename
            payload["scale"] = list(self.scale)
        return payload


@dataclass(frozen=True)
class VisualSpec:
    """Visual geometry block attached to a URDF link."""

    origin: PoseRPY
    geometry: GeometrySpec
    name: str | None = None
    material: MaterialSpec | None = None


@dataclass(frozen=True)
class CollisionSpec:
    """Collision geometry block attached to a URDF link."""

    origin: PoseRPY
    geometry: GeometrySpec
    name: str | None = None


@dataclass(frozen=True)
class JointLimit:
    """Joint range, effort, and velocity bounds."""

    lower: float | None = None
    upper: float | None = None
    effort: float | None = None
    velocity: float | None = None


@dataclass(frozen=True)
class JointDynamics:
    """Joint viscous damping and Coulomb static friction."""

    damping: float = 0.0
    friction: float = 0.0
    explicit: bool = False


@dataclass(frozen=True)
class JointSpec:
    """Directed kinematic joint connecting parent link to child link."""

    name: str
    joint_type: str
    parent: str
    child: str
    origin: PoseRPY = field(default_factory=PoseRPY)
    axis: Vec3 = (1.0, 0.0, 0.0)
    limit: JointLimit | None = None
    dynamics: JointDynamics = field(default_factory=JointDynamics)

    @property
    def is_movable(self) -> bool:
        return self.joint_type in MOVABLE_JOINT_TYPES

    @property
    def is_slider_controllable(self) -> bool:
        return self.joint_type in SLIDER_JOINT_TYPES


@dataclass(frozen=True)
class CameraSensorSpec:
    """Camera or depth sensor attachment extracted from URDF sensor/gazebo tags or optical frames."""

    name: str
    link_name: str
    origin: PoseRPY = field(default_factory=PoseRPY)
    horizontal_fov_rad: float = 1.04719755  # 60 deg default
    aspect_ratio: float = 1.33333333  # 4:3
    near_clip: float = 0.04
    far_clip: float = 0.45
    sensor_type: str = "rgbd"
    optical_forward_axis: str = "+x"  # "+x" for standard link/gazebo camera, "+z" for *_optical_frame

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "link_name": self.link_name,
            "origin": self.origin.to_dict(),
            "horizontal_fov_rad": round(self.horizontal_fov_rad, 6),
            "horizontal_fov_deg": round(math.degrees(self.horizontal_fov_rad), 2),
            "aspect_ratio": round(self.aspect_ratio, 4),
            "near_clip": self.near_clip,
            "far_clip": self.far_clip,
            "sensor_type": self.sensor_type,
            "optical_forward_axis": self.optical_forward_axis,
        }


@dataclass(frozen=True)
class LinkSpec:
    """Complete URDF link specification."""

    name: str
    inertial: InertialSpec | None = None
    visuals: tuple[VisualSpec, ...] = ()
    collisions: tuple[CollisionSpec, ...] = ()


@dataclass(frozen=True)
class RobotModel:
    """Parsed URDF robot model."""

    name: str
    links: dict[str, LinkSpec]
    joints: tuple[JointSpec, ...]
    cameras: tuple[CameraSensorSpec, ...] = ()
    materials: dict[str, MaterialSpec] = field(default_factory=dict)
    source_path: str | None = None
    duplicate_link_names: tuple[str, ...] = ()
    duplicate_joint_names: tuple[str, ...] = ()

    @property
    def movable_joints(self) -> tuple[JointSpec, ...]:
        return tuple(j for j in self.joints if j.is_movable)

    @property
    def slider_joints(self) -> tuple[JointSpec, ...]:
        return tuple(j for j in self.joints if j.is_slider_controllable)

    @property
    def dof_count(self) -> int:
        dof = 0
        for joint in self.joints:
            if joint.joint_type in {"revolute", "continuous", "prismatic"}:
                dof += 1
            elif joint.joint_type == "planar":
                dof += 3
            elif joint.joint_type == "floating":
                dof += 6
        return dof


@dataclass(frozen=True)
class LintFinding:
    """Single physics or simulation readiness finding."""

    rule_id: str
    severity: Severity
    target: str
    title: str
    message: str
    remediation: str

    def to_dict(self) -> dict[str, str]:
        return {
            "rule_id": self.rule_id,
            "severity": self.severity.value,
            "target": self.target,
            "title": self.title,
            "message": self.message,
            "remediation": self.remediation,
        }


@dataclass(frozen=True)
class PhysicsAuditReport:
    """Aggregated physics scorecard and findings for a URDF model."""

    robot_name: str
    score: int
    grade: str
    findings: tuple[LintFinding, ...]
    total_mass: float
    dof_count: int
    link_count: int
    joint_count: int
    camera_count: int

    def has_failures_at_or_above(self, threshold: Severity | None) -> bool:
        if threshold is None:
            return False
        return any(f.severity.rank >= threshold.rank for f in self.findings)

    def counts_by_severity(self) -> dict[str, int]:
        counts = {s.value: 0 for s in Severity}
        for finding in self.findings:
            counts[finding.severity.value] += 1
        return counts

    def to_dict(self) -> dict[str, Any]:
        return {
            "robot_name": self.robot_name,
            "score": self.score,
            "grade": self.grade,
            "total_mass_kg": round(self.total_mass, 6),
            "dof_count": self.dof_count,
            "link_count": self.link_count,
            "joint_count": self.joint_count,
            "camera_count": self.camera_count,
            "severity_counts": self.counts_by_severity(),
            "findings": [f.to_dict() for f in self.findings],
        }
