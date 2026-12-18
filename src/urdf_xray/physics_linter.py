"""10-Rule Robotics Physics & Simulation Readiness Linter (URDF001-URDF010)."""

from __future__ import annotations

import math
from pathlib import Path

from urdf_xray.kinematics import TopologyAnalysis, analyze_topology, vec3_norm
from urdf_xray.models import (
    SLIDER_JOINT_TYPES,
    VALID_JOINT_TYPES,
    GeometrySpec,
    LintFinding,
    PhysicsAuditReport,
    RobotModel,
    Severity,
)

RULE_CATALOG: dict[str, tuple[Severity, str]] = {
    "URDF001": (Severity.CRITICAL, "Kinematic tree cycle, orphan link, or missing link reference"),
    "URDF002": (Severity.CRITICAL, "Non-positive or missing dynamic link mass"),
    "URDF003": (Severity.CRITICAL, "Non-Symmetric-Positive-Definite (Non-SPD) inertia tensor"),
    "URDF004": (Severity.HIGH, "Rigid-body principal moment triangle inequality violation"),
    "URDF005": (Severity.HIGH, "Zero-norm joint rotation or translation axis"),
    "URDF006": (Severity.HIGH, "Inverted or missing joint position/effort/velocity limits"),
    "URDF007": (Severity.MEDIUM, "Missing <collision> geometry on visual link"),
    "URDF008": (Severity.MEDIUM, "Unresolved mesh URI or extreme mesh scale anomaly"),
    "URDF009": (Severity.LOW, "Extreme adjacent link mass-ratio instability (>1000:1)"),
    "URDF010": (Severity.INFO, "Zero-friction and zero-damping movable joint notice"),
}


def compute_grade(score: int) -> str:
    """Map 0-100 physics readiness score to letter grade."""
    if score >= 97:
        return "A+"
    if score >= 90:
        return "A"
    if score >= 80:
        return "B"
    if score >= 70:
        return "C"
    if score >= 60:
        return "D"
    return "F"


def _check_mesh_geometry(
    geom: GeometrySpec,
    target_label: str,
    source_dir: Path | None,
    findings: list[LintFinding],
) -> None:
    if geom.kind != "mesh":
        return

    fname = (geom.filename or "").strip()
    if not fname:
        findings.append(
            LintFinding(
                rule_id="URDF008",
                severity=Severity.MEDIUM,
                target=target_label,
                title="Empty mesh filename attribute",
                message=f"{target_label} declares a <mesh> element with an empty filename.",
                remediation="Provide a valid relative mesh path (e.g. 'meshes/link.stl') or portable asset URI.",
            )
        )
    elif fname.startswith(("package://", "model://")):
        scheme = "package://" if fname.startswith("package://") else "model://"
        rel_after_pkg = fname[len(scheme) :].split("/", 1)
        resolved_locally = False
        if source_dir is not None and len(rel_after_pkg) == 2:
            subpath = rel_after_pkg[1]
            for candidate_root in (source_dir, source_dir.parent, source_dir.parent.parent):
                if (candidate_root / subpath).is_file():
                    resolved_locally = True
                    break
        if not resolved_locally:
            findings.append(
                LintFinding(
                    rule_id="URDF008",
                    severity=Severity.MEDIUM,
                    target=target_label,
                    title=f"Unresolved ROS/Gazebo '{scheme}' mesh URI",
                    message=(
                        f"{target_label} references '{fname}', which requires external ROS package "
                        "resolution and fails in standalone MuJoCo, web viewers, or portable Isaac pipelines."
                    ),
                    remediation="Convert mesh paths to package-relative paths (e.g. 'meshes/part.obj') or bundle the mesh directory alongside the URDF.",
                )
            )
    elif source_dir is not None:
        clean_rel = fname[7:] if fname.startswith("file://") else fname
        candidate = Path(clean_rel)
        full_path = candidate if candidate.is_absolute() else (source_dir / candidate)
        if not full_path.is_file():
            findings.append(
                LintFinding(
                    rule_id="URDF008",
                    severity=Severity.MEDIUM,
                    target=target_label,
                    title="Missing relative mesh asset file",
                    message=f"{target_label} references mesh '{fname}', which could not be found relative to the URDF directory.",
                    remediation="Verify the relative path and file extension (.stl, .obj, .dae) exist on disk.",
                )
            )

    sx, sy, sz = geom.scale
    if (
        not all(math.isfinite(s) for s in (sx, sy, sz))
        or any(s <= 0.0 for s in (sx, sy, sz))
        or any(abs(s) < 1e-4 or abs(s) > 1000.0 for s in (sx, sy, sz))
    ):
        findings.append(
            LintFinding(
                rule_id="URDF008",
                severity=Severity.MEDIUM,
                target=target_label,
                title="Non-positive or extreme mesh scale anomaly",
                message=(
                    f"{target_label} specifies scale=({sx:g}, {sy:g}, {sz:g}), indicating inverted normals "
                    "or an extreme unit conversion mismatch."
                ),
                remediation="Use positive metric scale factors (typically '1 1 1' for meters or '0.001 0.001 0.001' for mm-to-m CAD exports).",
            )
        )


def lint_robot_physics(
    robot: RobotModel,
    ignore_rules: set[str] | None = None,
    topology: TopologyAnalysis | None = None,
) -> PhysicsAuditReport:
    """Run all 10 URDF001-URDF010 physics & simulation readiness rules."""
    ignored = {r.upper() for r in (ignore_rules or set())}
    topo = topology if topology is not None else analyze_topology(robot)
    findings: list[LintFinding] = []

    # --- URDF001 (CRITICAL): Kinematic tree topology ---
    for dup_link in robot.duplicate_link_names:
        findings.append(
            LintFinding(
                rule_id="URDF001",
                severity=Severity.CRITICAL,
                target=f"link:{dup_link}",
                title="Duplicate link name definition",
                message=f"Link '{dup_link}' is defined multiple times in the same <robot> model.",
                remediation="Assign a unique name to every <link> element.",
            )
        )
    for dup_joint in robot.duplicate_joint_names:
        findings.append(
            LintFinding(
                rule_id="URDF001",
                severity=Severity.CRITICAL,
                target=f"joint:{dup_joint}",
                title="Duplicate joint name definition",
                message=f"Joint '{dup_joint}' is defined multiple times in the same <robot> model.",
                remediation="Assign a unique name to every <joint> element.",
            )
        )
    for jname, role, missing_link in topo.missing_link_refs:
        findings.append(
            LintFinding(
                rule_id="URDF001",
                severity=Severity.CRITICAL,
                target=f"joint:{jname}",
                title=f"Missing {role} link reference",
                message=f"Joint '{jname}' references {role} link '{missing_link}', which does not exist in <robot>.",
                remediation=f"Define <link name=\"{missing_link}\"/> or fix the <{role} link=\"...\"/> attribute on joint '{jname}'.",
            )
        )
    for child_link, parent_joints in topo.multi_parent_links:
        findings.append(
            LintFinding(
                rule_id="URDF001",
                severity=Severity.CRITICAL,
                target=f"link:{child_link}",
                title="Closed-loop multi-parent link in URDF tree",
                message=f"Link '{child_link}' is the child of multiple joints ({', '.join(parent_joints)}). Standard URDF requires a directed tree.",
                remediation="Break kinematic loops into a spanning tree and model loop-closure constraints via MuJoCo <equality> or SDF.",
            )
        )
    for cyc in topo.cycles:
        cycle_str = " -> ".join(cyc)
        findings.append(
            LintFinding(
                rule_id="URDF001",
                severity=Severity.CRITICAL,
                target=f"cycle:{cyc[0]}",
                title="Directed kinematic cycle detected",
                message=f"Kinematic loop '{cycle_str}' violates tree topology and crashes articulated-body solvers.",
                remediation="Remove the cycle-forming <joint> so the URDF forms a directed acyclic spanning tree.",
            )
        )
    for orphan in topo.orphan_links:
        findings.append(
            LintFinding(
                rule_id="URDF001",
                severity=Severity.CRITICAL,
                target=f"link:{orphan}",
                title="Disconnected orphan link",
                message=f"Link '{orphan}' is not connected to any joint in the robot kinematic tree.",
                remediation=f"Connect '{orphan}' to a parent link via a <joint> or remove the unused <link>.",
            )
        )
    if len(topo.root_links) > 1:
        roots_joined = ", ".join(topo.root_links)
        findings.append(
            LintFinding(
                rule_id="URDF001",
                severity=Severity.CRITICAL,
                target="robot",
                title="Multiple disconnected kinematic root trees",
                message=f"Found {len(topo.root_links)} disconnected root links ({roots_joined}); URDF expects a single root base link.",
                remediation="Join disconnected sub-assemblies under a common world/base_link via fixed or floating joints.",
            )
        )
    for unreach in topo.unreachable_links:
        findings.append(
            LintFinding(
                rule_id="URDF001",
                severity=Severity.CRITICAL,
                target=f"link:{unreach}",
                title="Unreachable kinematic island link",
                message=f"Link '{unreach}' cannot be reached from root link(s) ({', '.join(topo.root_links)}).",
                remediation="Inspect joint parent/child directionality so all links descend from the root link.",
            )
        )

    root_set = set(topo.root_links)
    source_dir = Path(robot.source_path).resolve().parent if robot.source_path else None

    # --- Per-link physics & geometry checks (URDF002, URDF003, URDF004, URDF007, URDF008) ---
    for link_name, link in robot.links.items():
        incoming_joint = topo.child_to_joint.get(link_name)
        is_movable_child = incoming_joint is not None and incoming_joint.is_movable
        is_root = link_name in root_set

        # URDF002: Non-positive or missing dynamic link mass
        if is_movable_child:
            if link.inertial is None or not link.inertial.has_mass_tag:
                findings.append(
                    LintFinding(
                        rule_id="URDF002",
                        severity=Severity.CRITICAL,
                        target=f"link:{link_name}",
                        title="Missing <inertial> mass on movable dynamic link",
                        message=(
                            f"Movable link '{link_name}' (driven by {incoming_joint.joint_type if incoming_joint else 'joint'} "
                            f"'{incoming_joint.name if incoming_joint else ''}') has no <inertial><mass> definition."
                        ),
                        remediation="Add an <inertial> block with positive <mass value=\"...\"/> and a valid 3x3 <inertia/> tensor.",
                    )
                )
            elif not math.isfinite(link.inertial.mass) or link.inertial.mass <= 0.0:
                findings.append(
                    LintFinding(
                        rule_id="URDF002",
                        severity=Severity.CRITICAL,
                        target=f"link:{link_name}",
                        title="Non-positive dynamic link mass",
                        message=f"Movable link '{link_name}' specifies mass={link.inertial.mass:g} kg (must be strictly > 0).",
                        remediation="Set <mass value=\"...\"/> to the physical positive mass in kilograms.",
                    )
                )
        elif not is_root and link.inertial is not None and (
            not math.isfinite(link.inertial.mass) or link.inertial.mass <= 0.0
        ):
            findings.append(
                LintFinding(
                    rule_id="URDF002",
                    severity=Severity.CRITICAL,
                    target=f"link:{link_name}",
                    title="Non-positive explicit link mass",
                    message=f"Link '{link_name}' declares an <inertial> block with mass={link.inertial.mass:g} kg.",
                    remediation="Specify a positive mass in kg, or omit <inertial> on massless fixed virtual frames.",
                )
            )

        # URDF003 & URDF004: SPD inertia tensor & rigid-body triangle inequality
        if link.inertial is not None and (is_movable_child or link.inertial.mass > 0.0 or link.inertial.has_inertia_tag):
            tensor = link.inertial.inertia
            if not link.inertial.has_inertia_tag or not tensor.is_spd():
                d1, d2, d3 = tensor.leading_principal_minors()
                l1, l2, l3 = tensor.principal_moments()
                findings.append(
                    LintFinding(
                        rule_id="URDF003",
                        severity=Severity.CRITICAL,
                        target=f"link:{link_name}",
                        title="Non-Symmetric-Positive-Definite (Non-SPD) inertia tensor",
                        message=(
                            f"Link '{link_name}' inertia tensor fails Sylvester's criterion "
                            f"(minors=[{d1:.3e}, {d2:.3e}, {d3:.3e}], eigenvalues=[{l1:.3e}, {l2:.3e}, {l3:.3e}]); "
                            "causes Cholesky failure and immediate NaN explosion in MuJoCo/PyBullet/Isaac."
                        ),
                        remediation=(
                            "Ensure ixx, iyy, izz > 0 and all leading principal minors > 0 "
                            "(compute inertia about the link's Center of Mass, not the joint origin)."
                        ),
                    )
                )
            else:
                l1, l2, l3 = tensor.principal_moments()
                tol = 1e-9 * max(l3, 1e-12)
                if (l1 + l2 + tol) < l3:
                    findings.append(
                        LintFinding(
                            rule_id="URDF004",
                            severity=Severity.HIGH,
                            target=f"link:{link_name}",
                            title="Rigid-body triangle inequality violation",
                            message=(
                                f"Link '{link_name}' principal moments ({l1:.4e}, {l2:.4e}, {l3:.4e}) violate "
                                f"lambda_1 + lambda_2 >= lambda_3 ({l1 + l2:.4e} < {l3:.4e}), representing a physically impossible mass distribution."
                            ),
                            remediation="Recompute principal moments from CAD volume integrals or enable MuJoCo inertia-from-geom.",
                        )
                    )

        # URDF007: Visual without collision
        if len(link.visuals) > 0 and len(link.collisions) == 0:
            findings.append(
                LintFinding(
                    rule_id="URDF007",
                    severity=Severity.MEDIUM,
                    target=f"link:{link_name}",
                    title="Missing <collision> geometry on visual link",
                    message=f"Link '{link_name}' defines {len(link.visuals)} <visual> block(s) but 0 <collision> geometries.",
                    remediation="Add simplified primitive or convex-hull <collision> geometry so contact solvers detect collisions.",
                )
            )

        # URDF008: Mesh URI & scale checks
        for idx, vis in enumerate(link.visuals):
            _check_mesh_geometry(vis.geometry, f"link:{link_name}/visual[{idx}]", source_dir, findings)
        for idx, col in enumerate(link.collisions):
            _check_mesh_geometry(col.geometry, f"link:{link_name}/collision[{idx}]", source_dir, findings)

    # --- Per-joint checks (URDF005, URDF006, URDF009, URDF010) ---
    for joint in robot.joints:
        # URDF005: Zero-norm axis on axis-parameterized joints
        if joint.joint_type in {"revolute", "continuous", "prismatic", "planar"}:
            axis_norm = vec3_norm(joint.axis)
            if not math.isfinite(axis_norm) or axis_norm <= 1e-9:
                findings.append(
                    LintFinding(
                        rule_id="URDF005",
                        severity=Severity.HIGH,
                        target=f"joint:{joint.name}",
                        title="Zero-norm joint motion axis",
                        message=f"Joint '{joint.name}' ({joint.joint_type}) declares zero-length axis={joint.axis}.",
                        remediation="Specify a unit motion vector such as <axis xyz=\"0 0 1\"/>.",
                    )
                )

        # URDF006: Unknown joint type or inverted/missing limits
        if joint.joint_type not in VALID_JOINT_TYPES:
            findings.append(
                LintFinding(
                    rule_id="URDF006",
                    severity=Severity.HIGH,
                    target=f"joint:{joint.name}",
                    title="Unsupported URDF joint type",
                    message=f"Joint '{joint.name}' uses unrecognized type='{joint.joint_type}'.",
                    remediation="Use one of: revolute, continuous, prismatic, fixed, floating, planar.",
                )
            )
        elif joint.joint_type in {"revolute", "prismatic"}:
            if joint.limit is None:
                findings.append(
                    LintFinding(
                        rule_id="URDF006",
                        severity=Severity.HIGH,
                        target=f"joint:{joint.name}",
                        title=f"Missing <limit> on {joint.joint_type} joint",
                        message=f"Joint '{joint.name}' ({joint.joint_type}) is missing a required <limit> element.",
                        remediation="Add <limit lower=\"...\" upper=\"...\" effort=\"...\" velocity=\"...\"/>.",
                    )
                )
            else:
                issues: list[str] = []
                lo = joint.limit.lower
                hi = joint.limit.upper
                eff = joint.limit.effort
                vel = joint.limit.velocity
                if lo is None or hi is None:
                    issues.append("missing lower/upper bounds")
                elif lo > hi:
                    issues.append(f"inverted bounds (lower={lo:g} > upper={hi:g})")
                if eff is None or eff <= 0.0:
                    issues.append(f"non-positive or missing effort ({eff})")
                if vel is None or vel <= 0.0:
                    issues.append(f"non-positive or missing velocity ({vel})")
                if issues:
                    findings.append(
                        LintFinding(
                            rule_id="URDF006",
                            severity=Severity.HIGH,
                            target=f"joint:{joint.name}",
                            title="Invalid or inverted joint limits",
                            message=f"Joint '{joint.name}' ({joint.joint_type}) has invalid <limit>: {', '.join(issues)}.",
                            remediation="Ensure lower <= upper and both effort > 0 and velocity > 0.",
                        )
                    )
        elif joint.joint_type == "continuous" and joint.limit is not None:
            c_issues: list[str] = []
            if joint.limit.effort is not None and joint.limit.effort <= 0.0:
                c_issues.append(f"effort={joint.limit.effort:g} <= 0")
            if joint.limit.velocity is not None and joint.limit.velocity <= 0.0:
                c_issues.append(f"velocity={joint.limit.velocity:g} <= 0")
            if c_issues:
                findings.append(
                    LintFinding(
                        rule_id="URDF006",
                        severity=Severity.HIGH,
                        target=f"joint:{joint.name}",
                        title="Non-positive continuous joint effort/velocity limit",
                        message=f"Continuous joint '{joint.name}' specifies {', '.join(c_issues)}.",
                        remediation="Specify strictly positive effort and velocity bounds.",
                    )
                )

        # URDF009: Extreme mass-ratio instability (>1000:1) between adjacent dynamic links
        parent_spec = robot.links.get(joint.parent)
        child_spec = robot.links.get(joint.child)
        if (
            parent_spec is not None
            and child_spec is not None
            and parent_spec.inertial is not None
            and child_spec.inertial is not None
            and parent_spec.inertial.mass > 0.0
            and child_spec.inertial.mass > 0.0
        ):
            m_p = parent_spec.inertial.mass
            m_c = child_spec.inertial.mass
            ratio = max(m_p, m_c) / min(m_p, m_c)
            if ratio > 1000.0:
                findings.append(
                    LintFinding(
                        rule_id="URDF009",
                        severity=Severity.LOW,
                        target=f"joint:{joint.name}",
                        title="Extreme adjacent link mass ratio (>1000:1)",
                        message=(
                            f"Joint '{joint.name}' connects '{joint.parent}' ({m_p:g} kg) to "
                            f"'{joint.child}' ({m_c:g} kg) — a {ratio:.1f}:1 mass ratio that induces iterative solver stiffness."
                        ),
                        remediation="Check unit mismatches (grams vs kilograms) or use direct Newton/Cholesky solvers in MuJoCo.",
                    )
                )

        # URDF010: Zero-friction and zero-damping movable joint notice
        if (
            joint.joint_type in SLIDER_JOINT_TYPES
            and abs(joint.dynamics.damping) <= 1e-12
            and abs(joint.dynamics.friction) <= 1e-12
        ):
            findings.append(
                LintFinding(
                    rule_id="URDF010",
                    severity=Severity.INFO,
                    target=f"joint:{joint.name}",
                    title="Zero-damping and zero-friction movable joint",
                    message=f"Movable joint '{joint.name}' ({joint.joint_type}) has damping=0 and friction=0.",
                    remediation="Add <dynamics damping=\"0.05\" friction=\"0.02\"/> (tuned to actuator identification) to prevent undamped sim oscillation.",
                )
            )

    filtered = [f for f in findings if f.rule_id.upper() not in ignored]
    filtered.sort(key=lambda f: (-f.severity.rank, f.rule_id, f.target))

    total_penalty = sum(f.severity.penalty for f in filtered)
    score = max(0, min(100, 100 - total_penalty))
    grade = compute_grade(score)

    total_mass = sum(
        link.inertial.mass
        for link in robot.links.values()
        if link.inertial is not None and link.inertial.mass > 0.0 and math.isfinite(link.inertial.mass)
    )

    return PhysicsAuditReport(
        robot_name=robot.name,
        score=score,
        grade=grade,
        findings=tuple(filtered),
        total_mass=total_mass,
        dof_count=robot.dof_count,
        link_count=len(robot.links),
        joint_count=len(robot.joints),
        camera_count=len(robot.cameras),
    )
