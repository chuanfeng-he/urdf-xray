"""Terminal, JSON, Markdown, and dark-mode vector SVG blueprint reporters."""

from __future__ import annotations

import html
import json
import math
from pathlib import Path
from typing import Any

from urdf_xray import __version__
from urdf_xray.kinematics import (
    FKResult,
    ReachEnvelope,
    TopologyAnalysis,
    analyze_topology,
    rot3_mul_vec,
    se3_extract_rot,
)
from urdf_xray.models import JointSpec, PhysicsAuditReport, RobotModel, Vec3


def _format_tree_lines(
    robot: RobotModel,
    topo: TopologyAnalysis,
) -> list[str]:
    camera_by_link: dict[str, list[str]] = {}
    for cam in robot.cameras:
        camera_by_link.setdefault(cam.link_name, []).append(cam.name)

    lines: list[str] = []
    visited: set[str] = set()

    def _link_badge(link_name: str) -> str:
        link = robot.links.get(link_name)
        if link is None:
            return f"{link_name} [MISSING]"
        parts = [link_name]
        if link.inertial is not None:
            spd_tag = "SPD" if link.inertial.inertia.is_spd() else "NON-SPD!"
            parts.append(f"({link.inertial.mass:.3f} kg, {spd_tag})")
        else:
            parts.append("(massless/virtual)")
        if link_name in camera_by_link:
            cams = ",".join(camera_by_link[link_name])
            parts.append(f"[CAM:{cams}]")
        return " ".join(parts)

    def _walk(link_name: str, prefix: str) -> None:
        visited.add(link_name)
        children_joints: list[JointSpec] = list(topo.parent_to_joints.get(link_name, ()))
        for idx, joint in enumerate(children_joints):
            is_last = idx == len(children_joints) - 1
            branch = "└─" if is_last else "├─"
            next_prefix = prefix + ("   " if is_last else "│  ")
            lim_str = ""
            if joint.limit and joint.limit.lower is not None and joint.limit.upper is not None:
                lim_str = f" [{joint.limit.lower:.2f}..{joint.limit.upper:.2f}]"
            j_desc = f"{joint.name} ({joint.joint_type}, axis={joint.axis[0]:g},{joint.axis[1]:g},{joint.axis[2]:g}{lim_str})"
            if joint.child in visited:
                lines.append(f"{prefix}{branch} {j_desc} -> {joint.child} [CYCLE!]")
            else:
                lines.append(f"{prefix}{branch} {j_desc} -> {_link_badge(joint.child)}")
                if joint.child in robot.links:
                    _walk(joint.child, next_prefix)

    roots = list(topo.root_links) if topo.root_links else list(robot.links.keys())[:1]
    for r in roots:
        lines.append(f"● {_link_badge(r)}")
        _walk(r, "")

    for orphan in topo.orphan_links:
        lines.append(f"○ {_link_badge(orphan)} [ORPHAN]")

    return lines


def render_terminal_report(
    robot: RobotModel,
    audit: PhysicsAuditReport,
    fk: FKResult,
    reach: ReachEnvelope,
    topology: TopologyAnalysis | None = None,
) -> str:
    """Render full kinematic tree, forward-kinematics telemetry, and physics scorecard for terminal."""
    topo = topology if topology is not None else analyze_topology(robot)
    out: list[str] = []
    out.append(f"URDF X-Ray v{__version__} — Kinematic & Physics Readiness Audit")
    out.append("═" * 74)
    out.append(
        f"Robot: {robot.name}  |  Physics Score: {audit.score}/100 [{audit.grade}]  |  "
        f"DoF: {robot.dof_count}  |  Links: {len(robot.links)}  |  Joints: {len(robot.joints)}  |  Cameras: {len(robot.cameras)}"
    )
    out.append(
        f"Total Mass: {fk.total_mass:.4f} kg  |  "
        f"Global CoM: ({fk.global_com[0]:+.4f}, {fk.global_com[1]:+.4f}, {fk.global_com[2]:+.4f}) m"
    )
    if fk.end_effector_link and fk.end_effector_link in fk.link_states:
        ee = fk.link_states[fk.end_effector_link]
        out.append(
            f"End-Effector ({ee.name}): xyz=({ee.position[0]:+.4f}, {ee.position[1]:+.4f}, {ee.position[2]:+.4f}) m, "
            f"rpy=({math.degrees(ee.rpy[0]):+.1f}°, {math.degrees(ee.rpy[1]):+.1f}°, {math.degrees(ee.rpy[2]):+.1f}°)"
        )
    out.append(
        f"Reach Envelope: min={reach.min_reach_m:.4f} m, max={reach.max_reach_m:.4f} m "
        f"(chain bound={reach.chain_upper_bound_m:.4f} m)"
    )
    out.append("─" * 74)
    out.append("Kinematic Tree:")
    for tline in _format_tree_lines(robot, topo):
        out.append(f"  {tline}")

    out.append("─" * 74)
    if not audit.findings:
        out.append(
            "Physics Linter: 0 findings — Simulation-ready for MuJoCo, Isaac Lab, Gazebo & PyBullet."
        )
    else:
        out.append(f"Physics Linter Findings ({len(audit.findings)}):")
        for f in audit.findings:
            out.append(
                f"  [{f.severity.value.upper():8s}] {f.rule_id} ({f.target}): {f.title}"
            )
            out.append(f"             {f.message}")
            out.append(f"             Fix: {f.remediation}")
    return "\n".join(out)


def render_fk_terminal_report(
    robot: RobotModel,
    fk: FKResult,
    reach: ReachEnvelope,
) -> str:
    """Render detailed Forward-Kinematics SE(3) pose table for terminal."""
    out: list[str] = []
    out.append(f"URDF X-Ray v{__version__} — Forward Kinematics Solver ({robot.name})")
    out.append("═" * 78)
    movable_q = [
        f"{j.name}={fk.joint_positions.get(j.name, 0.0):+.4f}"
        for j in robot.slider_joints
    ]
    out.append("Joint Config : " + (", ".join(movable_q) if movable_q else "(all fixed)"))
    out.append(
        f"Total Mass   : {fk.total_mass:.4f} kg  |  "
        f"Global CoM: ({fk.global_com[0]:+.4f}, {fk.global_com[1]:+.4f}, {fk.global_com[2]:+.4f}) m"
    )
    out.append(
        f"Reach Bounds : [{reach.min_reach_m:.4f}, {reach.max_reach_m:.4f}] m "
        f"(EE: {fk.end_effector_link or '-'})"
    )
    out.append("─" * 78)
    out.append(f"{'Link Name':24s} {'X (m)':>9s} {'Y (m)':>9s} {'Z (m)':>9s} {'Roll°':>8s} {'Pitch°':>8s} {'Yaw°':>8s}")
    out.append("─" * 78)
    for lname, st in fk.link_states.items():
        out.append(
            f"{lname[:24]:24s} "
            f"{st.position[0]:+9.4f} {st.position[1]:+9.4f} {st.position[2]:+9.4f} "
            f"{math.degrees(st.rpy[0]):+8.2f} {math.degrees(st.rpy[1]):+8.2f} {math.degrees(st.rpy[2]):+8.2f}"
        )
    if fk.camera_frustums:
        out.append("─" * 78)
        out.append("Camera Frustums:")
        for c in fk.camera_frustums:
            out.append(
                f"  {c.sensor.name} (on {c.sensor.link_name}): origin=({c.origin[0]:+.4f}, {c.origin[1]:+.4f}, {c.origin[2]:+.4f}) m, "
                f"fwd=({c.forward_dir[0]:+.3f}, {c.forward_dir[1]:+.3f}, {c.forward_dir[2]:+.3f}), "
                f"hfov={math.degrees(c.sensor.horizontal_fov_rad):.1f}°"
            )
    return "\n".join(out)


def build_json_report_dict(
    robot: RobotModel,
    audit: PhysicsAuditReport,
    fk: FKResult,
    reach: ReachEnvelope,
    topology: TopologyAnalysis | None = None,
) -> dict[str, Any]:
    """Build structured JSON dictionary for CI and downstream robotics pipelines."""
    topo = topology if topology is not None else analyze_topology(robot)
    return {
        "tool": "urdf-xray",
        "version": __version__,
        "robot": {
            "name": robot.name,
            "dof_count": robot.dof_count,
            "link_count": len(robot.links),
            "joint_count": len(robot.joints),
            "camera_count": len(robot.cameras),
            "root_links": list(topo.root_links),
            "leaf_links": list(topo.leaf_links),
            "orphan_links": list(topo.orphan_links),
            "is_valid_tree": topo.is_valid_tree,
        },
        "audit": audit.to_dict(),
        "forward_kinematics": fk.to_dict(),
        "reach_envelope": reach.to_dict(),
    }


def render_json_report(
    robot: RobotModel,
    audit: PhysicsAuditReport,
    fk: FKResult,
    reach: ReachEnvelope,
    topology: TopologyAnalysis | None = None,
) -> str:
    """Serialize complete URDF audit & FK report as formatted JSON."""
    return json.dumps(
        build_json_report_dict(robot, audit, fk, reach, topology=topology),
        indent=2,
    )


def render_markdown_report(
    robot: RobotModel,
    audit: PhysicsAuditReport,
    fk: FKResult,
    reach: ReachEnvelope,
) -> str:
    """Render GitHub-flavored Markdown report for CI pull requests and job summaries."""
    lines: list[str] = []
    lines.append(f"## URDF X-Ray Physics & Kinematics Report — `{robot.name}`")
    lines.append("")
    lines.append(
        f"- **Physics Readiness Score**: **{audit.score}/100 (`{audit.grade}`)**"
    )
    lines.append(
        f"- **Topology**: `{len(robot.links)}` links, `{len(robot.joints)}` joints, `{robot.dof_count}` DoF, `{len(robot.cameras)}` camera(s)"
    )
    lines.append(
        f"- **Total Mass**: `{fk.total_mass:.4f} kg` | **Global CoM**: `({fk.global_com[0]:+.4f}, {fk.global_com[1]:+.4f}, {fk.global_com[2]:+.4f}) m`"
    )
    lines.append(
        f"- **Workspace Reach**: `[{reach.min_reach_m:.4f}, {reach.max_reach_m:.4f}] m` (EE: `{fk.end_effector_link or '-'}`)"
    )
    lines.append("")
    lines.append("### Forward Kinematics (`SE(3)` World Poses)")
    lines.append("")
    lines.append("| Link | X (m) | Y (m) | Z (m) | Roll (°) | Pitch (°) | Yaw (°) | Mass (kg) |")
    lines.append("| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
    for lname, st in fk.link_states.items():
        lines.append(
            f"| `{lname}` | {st.position[0]:+.4f} | {st.position[1]:+.4f} | {st.position[2]:+.4f} | "
            f"{math.degrees(st.rpy[0]):+.1f} | {math.degrees(st.rpy[1]):+.1f} | {math.degrees(st.rpy[2]):+.1f} | {st.mass:.4f} |"
        )
    lines.append("")
    lines.append("### Physics Linter Scorecard")
    lines.append("")
    if not audit.findings:
        lines.append("All 10 `URDF001`–`URDF010` physics & simulation readiness checks passed with **0 findings**.")
    else:
        lines.append("| Rule | Severity | Target | Issue | Remediation |")
        lines.append("| :--- | :--- | :--- | :--- | :--- |")
        for f in audit.findings:
            lines.append(
                f"| `{f.rule_id}` | **{f.severity.value.upper()}** | `{f.target}` | {f.message} | {f.remediation} |"
            )
    return "\n".join(lines)


def render_blueprint_svg(
    robot: RobotModel,
    audit: PhysicsAuditReport,
    fk: FKResult,
    reach: ReachEnvelope,
    topology: TopologyAnalysis | None = None,
) -> str:
    """Render standalone dark-mode vector SVG Kinematic & Inertia Blueprint (860x500)."""
    topo = topology if topology is not None else analyze_topology(robot)

    # Compute isometric 3D bounding scale over all link positions & camera frustums
    pts3d: list[Vec3] = [(0.0, 0.0, 0.0)]
    for st in fk.link_states.values():
        pts3d.append(st.position)
        if st.com_world is not None:
            pts3d.append(st.com_world)
    for cam in fk.camera_frustums:
        pts3d.extend(cam.far_corners)

    cx3 = sum(p[0] for p in pts3d) / len(pts3d)
    cy3 = sum(p[1] for p in pts3d) / len(pts3d)
    cz3 = sum(p[2] for p in pts3d) / len(pts3d)

    az = 0.68
    el = 0.46
    ca, sa = math.cos(az), math.sin(az)
    ce, se = math.cos(el), math.sin(el)

    def _iso_raw(pt: Vec3) -> tuple[float, float]:
        dx, dy, dz = pt[0] - cx3, pt[1] - cy3, pt[2] - cz3
        xr = -sa * dx + ca * dy
        yr = -se * ca * dx - se * sa * dy + ce * dz
        return (xr, yr)

    raw_2d = [_iso_raw(p) for p in pts3d]
    span_x = max((abs(p[0]) for p in raw_2d), default=0.2) * 2.0
    span_y = max((abs(p[1]) for p in raw_2d), default=0.2) * 2.0
    scale = min(360.0 / max(0.18, span_x), 300.0 / max(0.18, span_y))
    scale = max(240.0, min(920.0, scale))

    vp_cx, vp_cy = 270.0, 275.0

    def _proj(pt: Vec3) -> tuple[float, float]:
        rx, ry = _iso_raw(pt)
        return (vp_cx + rx * scale, vp_cy - ry * scale)

    svg: list[str] = []
    svg.append(
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 860 500" width="860" height="500" role="img" aria-label="URDF X-Ray Kinematic and Inertia Blueprint">'
    )
    svg.append("<defs>")
    svg.append(
        '<linearGradient id="bgGrad" x1="0" y1="0" x2="1" y2="1">'
        '<stop offset="0%" stop-color="#080d17"/><stop offset="100%" stop-color="#0f172a"/></linearGradient>'
    )
    svg.append(
        '<radialGradient id="comGlow" cx="35%" cy="35%" r="65%">'
        '<stop offset="0%" stop-color="#fef08a"/><stop offset="60%" stop-color="#f59e0b"/><stop offset="100%" stop-color="#b45309"/></radialGradient>'
    )
    svg.append("</defs>")
    svg.append('<rect width="860" height="500" rx="14" fill="url(#bgGrad)" stroke="#1e293b" stroke-width="2"/>')

    # Header bar
    safe_name = html.escape(robot.name)
    score_col = "#10b981" if audit.score >= 90 else ("#f59e0b" if audit.score >= 70 else "#f43f5e")
    svg.append('<rect x="16" y="14" width="828" height="44" rx="9" fill="#111a2e" stroke="#243554"/>')
    svg.append(
        f'<text x="30" y="41" fill="#38bdf8" font-family="monospace" font-size="14" font-weight="bold">URDF X-RAY BLUEPRINT</text>'
        f'<text x="215" y="41" fill="#e2e8f0" font-family="monospace" font-size="13">{safe_name} · {robot.dof_count} DoF · {fk.total_mass:.3f} kg</text>'
    )
    svg.append(
        f'<rect x="706" y="22" width="124" height="28" rx="14" fill="rgba(16,185,129,0.12)" stroke="{score_col}"/>'
        f'<text x="768" y="40" text-anchor="middle" fill="{score_col}" font-family="monospace" font-size="12" font-weight="bold">{audit.score}/100 ({html.escape(audit.grade)})</text>'
    )

    # 3D Viewport frame
    svg.append('<rect x="16" y="70" width="508" height="414" rx="10" fill="#09101d" stroke="#1e2f4d"/>')

    # Isometric ground grid
    for g_idx in range(-3, 4):
        gv = g_idx * 0.08
        p1, p2 = _proj((gv, -0.24, 0.0)), _proj((gv, 0.24, 0.0))
        p3, p4 = _proj((-0.24, gv, 0.0)), _proj((0.24, gv, 0.0))
        stroke = "#1e3a5f" if g_idx == 0 else "#132238"
        svg.append(f'<line x1="{p1[0]:.1f}" y1="{p1[1]:.1f}" x2="{p2[0]:.1f}" y2="{p2[1]:.1f}" stroke="{stroke}" stroke-width="1"/>')
        svg.append(f'<line x1="{p3[0]:.1f}" y1="{p3[1]:.1f}" x2="{p4[0]:.1f}" y2="{p4[1]:.1f}" stroke="{stroke}" stroke-width="1"/>')

    # Camera FOV Frustums
    for cam in fk.camera_frustums:
        po = _proj(cam.origin)
        pf = [_proj(c) for c in cam.far_corners]
        for i in range(4):
            j = (i + 1) % 4
            svg.append(
                f'<polygon points="{po[0]:.1f},{po[1]:.1f} {pf[i][0]:.1f},{pf[i][1]:.1f} {pf[j][0]:.1f},{pf[j][1]:.1f}" '
                'fill="#22d3ee" fill-opacity="0.10" stroke="#22d3ee" stroke-opacity="0.55" stroke-width="1.1"/>'
            )
        poly_far = " ".join(f"{pt[0]:.1f},{pt[1]:.1f}" for pt in pf)
        svg.append(f'<polygon points="{poly_far}" fill="#38bdf8" fill-opacity="0.08" stroke="#22d3ee" stroke-width="1.4"/>')

    # Kinematic bones
    for joint in robot.joints:
        if joint.parent in fk.link_states and joint.child in fk.link_states:
            pa = _proj(fk.link_states[joint.parent].position)
            pb = _proj(fk.link_states[joint.child].position)
            svg.append(
                f'<line x1="{pa[0]:.1f}" y1="{pa[1]:.1f}" x2="{pb[0]:.1f}" y2="{pb[1]:.1f}" '
                'stroke="#60a5fa" stroke-width="3.2" stroke-linecap="round"/>'
            )

    # Joint RGB XYZ coordinate triads
    axis_len = 0.032
    for jst in fk.joint_states.values():
        rot = se3_extract_rot(jst.transform)
        o2 = _proj(jst.position)
        for vec, col in (((axis_len, 0.0, 0.0), "#f43f5e"), ((0.0, axis_len, 0.0), "#22c55e"), ((0.0, 0.0, axis_len), "#38bdf8")):
            d = rot3_mul_vec(rot, vec)
            tip = _proj((jst.position[0] + d[0], jst.position[1] + d[1], jst.position[2] + d[2]))
            svg.append(f'<line x1="{o2[0]:.1f}" y1="{o2[1]:.1f}" x2="{tip[0]:.1f}" y2="{tip[1]:.1f}" stroke="{col}" stroke-width="1.8"/>')

    # Link CoM Inertia Spheres
    for lname, st in fk.link_states.items():
        if st.com_world is not None and st.mass > 0:
            pc = _proj(st.com_world)
            rad = max(4.0, min(10.5, (st.mass ** (1.0 / 3.0)) * 7.5))
            link_spec = robot.links[lname]
            is_spd = link_spec.inertial.inertia.is_spd() if link_spec.inertial else True
            fill = "url(#comGlow)" if is_spd else "#f43f5e"
            svg.append(f'<circle cx="{pc[0]:.1f}" cy="{pc[1]:.1f}" r="{rad:.1f}" fill="{fill}" opacity="0.92"/>')

    # Global CoM ground projection stability marker
    if fk.total_mass > 0:
        g3 = _proj(fk.global_com)
        g0 = _proj((fk.global_com[0], fk.global_com[1], 0.0))
        svg.append(
            f'<line x1="{g3[0]:.1f}" y1="{g3[1]:.1f}" x2="{g0[0]:.1f}" y2="{g0[1]:.1f}" '
            'stroke="#10b981" stroke-width="1.5" stroke-dasharray="4,3"/>'
        )
        svg.append(f'<circle cx="{g0[0]:.1f}" cy="{g0[1]:.1f}" r="6" fill="none" stroke="#10b981" stroke-width="1.5"/>')
        svg.append(f'<circle cx="{g0[0]:.1f}" cy="{g0[1]:.1f}" r="2.8" fill="#10b981"/>')

    svg.append(
        '<text x="30" y="468" fill="#94a3b8" font-family="monospace" font-size="10.5">'
        'RGB: Joint XYZ · Gold: SPD CoM · Cyan: Camera FOV · Green: CoM Plumb</text>'
    )

    # Right telemetry panel
    svg.append('<rect x="536" y="70" width="308" height="176" rx="10" fill="#0d1627" stroke="#1e2f4d"/>')
    svg.append('<text x="552" y="95" fill="#22d3ee" font-family="monospace" font-size="12" font-weight="bold">FORWARD KINEMATICS &amp; REACH</text>')

    ee_xyz_str = "-"
    if fk.end_effector_link and fk.end_effector_link in fk.link_states:
        ep = fk.link_states[fk.end_effector_link].position
        ee_xyz_str = f"({ep[0]:+.3f}, {ep[1]:+.3f}, {ep[2]:+.3f}) m"

    telemetry_rows = [
        ("Root Link", topo.root_links[0] if topo.root_links else "-"),
        ("End-Effector", fk.end_effector_link or "-"),
        ("EE Position", ee_xyz_str),
        ("Global CoM", f"({fk.global_com[0]:+.3f}, {fk.global_com[1]:+.3f}, {fk.global_com[2]:+.3f}) m"),
        ("Reach Span", f"[{reach.min_reach_m:.3f}, {reach.max_reach_m:.3f}] m"),
        ("Cameras", f"{len(robot.cameras)} attached"),
    ]
    y_cursor = 120
    for k, v in telemetry_rows:
        svg.append(f'<text x="552" y="{y_cursor}" fill="#94a3b8" font-family="monospace" font-size="11">{html.escape(k)}</text>')
        svg.append(f'<text x="828" y="{y_cursor}" text-anchor="end" fill="#f1f5f9" font-family="monospace" font-size="11">{html.escape(v)}</text>')
        y_cursor += 20

    # Bottom-right Physics Audit summary card
    svg.append('<rect x="536" y="258" width="308" height="226" rx="10" fill="#0d1627" stroke="#1e2f4d"/>')
    svg.append('<text x="552" y="283" fill="#22d3ee" font-family="monospace" font-size="12" font-weight="bold">PHYSICS LINTER AUDIT</text>')
    if not audit.findings:
        checks = [
            "✓ URDF001 Tree topology acyclic & connected",
            "✓ URDF002 All dynamic links mass > 0",
            "✓ URDF003 Inertia tensors strictly SPD",
            "✓ URDF004 Triangle inequalities satisfied",
            "✓ URDF005-008 Axes, limits, collisions valid",
            "✓ URDF009-010 Mass ratios & damping healthy",
        ]
        cy = 310
        for chk in checks:
            svg.append(f'<text x="552" y="{cy}" fill="#34d399" font-family="monospace" font-size="11">{html.escape(chk)}</text>')
            cy += 24
    else:
        cy = 308
        for f in audit.findings[:7]:
            col = "#f43f5e" if f.severity.value in {"critical", "high"} else "#fbbf24"
            line_txt = f"{f.rule_id} [{f.severity.value.upper()[:4]}] {f.target}"
            svg.append(f'<text x="552" y="{cy}" fill="{col}" font-family="monospace" font-size="10.8">{html.escape(line_txt[:38])}</text>')
            cy += 23

    svg.append("</svg>\n")
    return "\n".join(svg)


def export_blueprint_svg(
    output_path: str | Path,
    robot: RobotModel,
    audit: PhysicsAuditReport,
    fk: FKResult,
    reach: ReachEnvelope,
    topology: TopologyAnalysis | None = None,
) -> Path:
    """Write dark-mode vector SVG Kinematic & Inertia Blueprint to disk."""
    dest = Path(output_path)
    dest.parent.mkdir(parents=True, exist_ok=True)
    svg_text = render_blueprint_svg(robot, audit, fk, reach, topology=topology)
    dest.write_text(svg_text, encoding="utf-8")
    return dest
