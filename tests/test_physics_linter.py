"""Tests for all 10 URDF001-URDF010 robotics physics & simulation readiness rules."""

from __future__ import annotations

from pathlib import Path

import pytest

from urdf_xray.kinematics import rpy_to_rot3
from urdf_xray.models import InertiaTensor, Severity
from urdf_xray.parser import parse_urdf_file, parse_urdf_string
from urdf_xray.physics_linter import RULE_CATALOG, lint_robot_physics
from urdf_xray.presets import build_demo_urdf


def test_so101_preset_scores_100_a_plus_with_zero_findings() -> None:
    robot = parse_urdf_string(build_demo_urdf("so101_wrist_cam"))
    report = lint_robot_physics(robot)
    assert report.score == 100
    assert report.grade == "A+"
    assert len(report.findings) == 0
    assert not report.has_failures_at_or_above(Severity.INFO)


def test_flawed_humanoid_preset_triggers_all_ten_rules() -> None:
    robot = parse_urdf_string(build_demo_urdf("flawed_humanoid_arm"))
    report = lint_robot_physics(robot)
    triggered_rules = {f.rule_id for f in report.findings}
    assert triggered_rules == set(RULE_CATALOG.keys())
    assert report.score == 0
    assert report.grade == "F"
    assert report.has_failures_at_or_above(Severity.CRITICAL)


def test_urdf001_detects_directed_kinematic_cycle_and_missing_link() -> None:
    cycle_urdf = """\
<robot name="cyclic_bot">
  <link name="a"/>
  <link name="b"/>
  <joint name="jab" type="fixed"><parent link="a"/><child link="b"/></joint>
  <joint name="jba" type="fixed"><parent link="b"/><child link="a"/></joint>
  <joint name="jghost" type="fixed"><parent link="a"/><child link="missing_link"/></joint>
</robot>
"""
    robot = parse_urdf_string(cycle_urdf)
    report = lint_robot_physics(robot)
    r001 = [f for f in report.findings if f.rule_id == "URDF001"]
    assert any("cycle" in f.title.lower() for f in r001)
    assert any("missing" in f.title.lower() for f in r001)


def test_urdf002_movable_zero_mass_flagged_while_virtual_fixed_frame_allowed() -> None:
    urdf = """\
<robot name="mass_test">
  <link name="base_link">
    <inertial><mass value="1.0"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
  </link>
  <joint name="fixed_cam" type="fixed">
    <parent link="base_link"/><child link="virtual_optical_frame"/>
  </joint>
  <link name="virtual_optical_frame"/>
  <joint name="actuated" type="revolute">
    <parent link="base_link"/><child link="bad_movable"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="5" velocity="1"/>
    <dynamics damping="0.1" friction="0.02"/>
  </joint>
  <link name="bad_movable">
    <inertial><mass value="-0.5"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
  </link>
</robot>
"""
    report = lint_robot_physics(parse_urdf_string(urdf))
    r002_targets = [f.target for f in report.findings if f.rule_id == "URDF002"]
    assert r002_targets == ["link:bad_movable"]


def test_urdf003_rotated_spd_eigenvalues_and_non_spd_detection() -> None:
    # Construct rotated 3x3 inertia matrix R * diag(0.02, 0.03, 0.04) * R^T
    rot = rpy_to_rot3(0.4, -0.6, 0.9)
    diag = (0.02, 0.03, 0.04)
    mat = [[0.0] * 3 for _ in range(3)]
    for i in range(3):
        for j in range(3):
            mat[i][j] = sum(rot[i][k] * diag[k] * rot[j][k] for k in range(3))

    spd_tensor = InertiaTensor(
        ixx=mat[0][0], ixy=mat[0][1], ixz=mat[0][2],
        iyy=mat[1][1], iyz=mat[1][2], izz=mat[2][2],
    )
    assert spd_tensor.is_spd()
    l1, l2, l3 = spd_tensor.principal_moments()
    assert (l1, l2, l3) == pytest.approx((0.02, 0.03, 0.04), rel=1e-9)

    # Off-diagonal coupling ixy^2 > ixx * iyy violates Sylvester's 2nd principal minor
    non_spd = InertiaTensor(ixx=0.01, ixy=0.02, ixz=0.0, iyy=0.01, iyz=0.0, izz=0.01)
    assert not non_spd.is_spd()


def test_urdf004_triangle_inequality_violation() -> None:
    urdf = """\
<robot name="impossible_rod">
  <link name="base">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.005" ixy="0" ixz="0" iyy="0.005" iyz="0" izz="0.050"/>
    </inertial>
  </link>
</robot>
"""
    report = lint_robot_physics(parse_urdf_string(urdf))
    assert [f.rule_id for f in report.findings] == ["URDF004"]


def test_urdf005_and_urdf006_zero_axis_and_missing_limits() -> None:
    urdf = """\
<robot name="bad_joint_bot">
  <link name="l0"><inertial><mass value="1"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial></link>
  <link name="l1"><inertial><mass value="1"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial></link>
  <joint name="j_bad" type="prismatic">
    <parent link="l0"/><child link="l1"/>
    <axis xyz="0 0 0"/>
    <dynamics damping="0.1" friction="0.1"/>
  </joint>
</robot>
"""
    report = lint_robot_physics(parse_urdf_string(urdf))
    rules = {f.rule_id for f in report.findings}
    assert "URDF005" in rules
    assert "URDF006" in rules


def test_urdf007_008_009_010_file_mesh_and_dynamics_checks(tmp_path: Path) -> None:
    urdf_text = """\
<robot name="mesh_bot">
  <link name="heavy_base">
    <inertial><mass value="250.0"/><inertia ixx="2.0" ixy="0" ixz="0" iyy="2.0" iyz="0" izz="2.0"/></inertial>
    <visual><geometry><mesh filename="meshes/missing_base.stl" scale="-1 1 1"/></geometry></visual>
  </link>
  <joint name="undamped_joint" type="continuous">
    <parent link="heavy_base"/><child link="tiny_tip"/>
    <axis xyz="0 0 1"/>
  </joint>
  <link name="tiny_tip">
    <inertial><mass value="0.05"/><inertia ixx="0.0001" ixy="0" ixz="0" iyy="0.0001" iyz="0" izz="0.0001"/></inertial>
  </link>
</robot>
"""
    urdf_path = tmp_path / "mesh_bot.urdf"
    urdf_path.write_text(urdf_text, encoding="utf-8")
    robot = parse_urdf_file(urdf_path)
    report = lint_robot_physics(robot)
    rules = {f.rule_id for f in report.findings}
    assert {"URDF007", "URDF008", "URDF009", "URDF010"}.issubset(rules)
