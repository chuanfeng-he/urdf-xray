"""Analytical tests for pure-Python SE(3) math, Rodrigues rotation, FK, CoM, and reach."""

from __future__ import annotations

import math

import pytest

from urdf_xray.kinematics import (
    axis_angle_to_rot3,
    estimate_reach_envelope,
    rot3_mul_vec,
    rot3_to_rpy,
    rpy_to_rot3,
    se3_from_pose_rpy,
    se3_inv,
    se3_mul,
    solve_forward_kinematics,
)
from urdf_xray.models import PoseRPY
from urdf_xray.parser import parse_urdf_string
from urdf_xray.presets import build_demo_urdf


def test_rpy_to_rot3_and_inverse_roundtrip() -> None:
    samples = [
        (0.0, 0.0, 0.0),
        (0.35, -0.42, 1.15),
        (-1.25, 0.78, -2.10),
        (0.40, math.pi / 2.0, 0.0),   # +90 deg gimbal lock
        (-0.55, -math.pi / 2.0, 0.0), # -90 deg gimbal lock
    ]
    for r, p, y in samples:
        rot = rpy_to_rot3(r, p, y)
        r2, p2, y2 = rot3_to_rpy(rot)
        rot_reconstructed = rpy_to_rot3(r2, p2, y2)
        for row_idx in range(3):
            for col_idx in range(3):
                assert rot[row_idx][col_idx] == pytest.approx(
                    rot_reconstructed[row_idx][col_idx], abs=1e-9
                )


def test_rodrigues_axis_angle_arbitrary_axis() -> None:
    # 120 deg (2*pi/3) rotation around diagonal (2, 2, 2) permutes X -> Y -> Z -> X
    rot = axis_angle_to_rot3((2.0, 2.0, 2.0), 2.0 * math.pi / 3.0)
    vx = rot3_mul_vec(rot, (1.0, 0.0, 0.0))
    vy = rot3_mul_vec(rot, (0.0, 1.0, 0.0))
    vz = rot3_mul_vec(rot, (0.0, 0.0, 1.0))
    assert vx == pytest.approx((0.0, 1.0, 0.0), abs=1e-12)
    assert vy == pytest.approx((0.0, 0.0, 1.0), abs=1e-12)
    assert vz == pytest.approx((1.0, 0.0, 0.0), abs=1e-12)


def test_se3_inverse_identity_product() -> None:
    t = se3_from_pose_rpy(PoseRPY(xyz=(0.35, -0.18, 0.62), rpy=(0.4, -0.7, 1.2)))
    prod = se3_mul(t, se3_inv(t))
    for i in range(4):
        for j in range(4):
            expected = 1.0 if i == j else 0.0
            assert prod[i][j] == pytest.approx(expected, abs=1e-12)


def test_two_link_planar_arm_analytical_fk_and_com() -> None:
    urdf = """\
<robot name="planar_2r">
  <link name="base">
    <inertial><origin xyz="0 0 0"/><mass value="2.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="link1"/>
    <origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="10" velocity="2"/>
  </joint>
  <link name="link1">
    <inertial><origin xyz="0.5 0 0"/><mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="j2" type="revolute">
    <parent link="link1"/><child link="ee"/>
    <origin xyz="1.0 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="10" velocity="2"/>
  </joint>
  <link name="ee">
    <inertial><origin xyz="0 0 0"/><mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
</robot>
"""
    robot = parse_urdf_string(urdf)
    # j1 = +90 deg -> link1 points along +Y, ee origin is at (0, 1, 0), link1 CoM at (0, 0.5, 0)
    fk = solve_forward_kinematics(robot, {"j1": math.pi / 2.0, "j2": -math.pi / 2.0})
    ee_state = fk.link_states["ee"]
    assert ee_state.position == pytest.approx((0.0, 1.0, 0.0), abs=1e-9)
    assert ee_state.rpy == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
    assert fk.total_mass == pytest.approx(4.0)
    # Global CoM = (2*(0,0,0) + 1*(0,0.5,0) + 1*(0,1.0,0)) / 4 = (0, 0.375, 0)
    assert fk.global_com == pytest.approx((0.0, 0.375, 0.0), abs=1e-9)


def test_prismatic_joint_translation_and_limit_clamping() -> None:
    urdf = """\
<robot name="linear_stage">
  <link name="rail"/>
  <joint name="slider" type="prismatic">
    <parent link="rail"/><child link="carriage"/>
    <origin xyz="0 0 0.1"/><axis xyz="0 1 0"/>
    <limit lower="-0.20" upper="0.35" effort="50" velocity="1.0"/>
  </joint>
  <link name="carriage"/>
</robot>
"""
    robot = parse_urdf_string(urdf)
    fk = solve_forward_kinematics(robot, {"slider": 0.90}, clamp_limits=True)
    assert fk.joint_positions["slider"] == pytest.approx(0.35)
    assert fk.link_states["carriage"].position == pytest.approx((0.0, 0.35, 0.10))


def test_camera_frustum_world_transform_and_reach_envelope() -> None:
    robot = parse_urdf_string(build_demo_urdf("so101_wrist_cam"))
    fk_zero = solve_forward_kinematics(robot)
    fk_pan = solve_forward_kinematics(robot, {"shoulder_pan": math.pi / 2.0})
    assert len(fk_zero.camera_frustums) == 1
    assert len(fk_pan.camera_frustums) == 1
    f0 = fk_zero.camera_frustums[0]
    f1 = fk_pan.camera_frustums[0]
    # Rotating shoulder_pan by +90 deg around Z rotates camera forward X-component into Y-component
    assert f1.forward_dir[1] == pytest.approx(f0.forward_dir[0], abs=1e-6)
    assert len(f1.near_corners) == 4
    assert len(f1.far_corners) == 4

    reach = estimate_reach_envelope(robot, samples=48)
    assert reach.end_effector_link == "gripper_link"
    assert 0.35 < reach.max_reach_m <= reach.chain_upper_bound_m + 1e-6
    assert 0.0 <= reach.min_reach_m < reach.max_reach_m
