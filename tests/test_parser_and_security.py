"""Tests for safe URDF XML parsing, XXE/Billion-Laughs defense, and sensor extraction."""

from __future__ import annotations

from pathlib import Path

import pytest

from urdf_xray.parser import (
    MAX_URDF_BYTES,
    URDFParseError,
    parse_urdf_file,
    parse_urdf_string,
)
from urdf_xray.presets import build_demo_urdf


def test_parse_so101_preset_links_joints_and_camera() -> None:
    robot = parse_urdf_string(build_demo_urdf("so101_wrist_cam"))
    assert robot.name == "so101_wrist_cam"
    assert robot.dof_count == 6
    assert len(robot.links) == 8
    assert len(robot.joints) == 7
    assert len(robot.cameras) == 1
    cam = robot.cameras[0]
    assert cam.name == "wrist_rgbd_cam"
    assert cam.link_name == "wrist_camera_link"
    assert cam.near_clip == pytest.approx(0.035)
    assert cam.far_clip == pytest.approx(0.34)


def test_reject_billion_laughs_entity_expansion() -> None:
    malicious_xml = """\
<?xml version="1.0"?>
<!DOCTYPE lolz [
  <!ENTITY lol "lol">
  <!ENTITY lol2 "&lol;&lol;&lol;&lol;&lol;">
]>
<robot name="bomb">&lol2;</robot>
"""
    with pytest.raises(URDFParseError, match="Unsafe XML declaration rejected"):
        parse_urdf_string(malicious_xml)


def test_reject_xxe_external_entity_declaration() -> None:
    xxe_xml = """\
<?xml version="1.0"?>
<!DOCTYPE robot [
  <!ENTITY xxe SYSTEM "file:///etc/passwd">
]>
<robot name="xxe_bot"><link name="&xxe;"/></robot>
"""
    with pytest.raises(URDFParseError, match="Unsafe XML declaration rejected"):
        parse_urdf_string(xxe_xml)


def test_reject_non_robot_root_element() -> None:
    with pytest.raises(URDFParseError, match="Expected <robot> root element"):
        parse_urdf_string("<sdf version='1.7'><model name='m'/></sdf>")


def test_reject_oversized_urdf_payload() -> None:
    padding = " " * (MAX_URDF_BYTES + 32)
    oversized = f"<robot name='huge'>{padding}</robot>"
    with pytest.raises(URDFParseError, match="exceeds maximum limit"):
        parse_urdf_string(oversized)


def test_inferred_optical_frame_camera_and_file_roundtrip(tmp_path: Path) -> None:
    xml_text = """\
<robot name="cam_arm">
  <link name="base_link"/>
  <link name="wrist_camera_link"/>
  <link name="wrist_camera_optical_frame"/>
  <joint name="j1" type="fixed">
    <parent link="base_link"/>
    <child link="wrist_camera_link"/>
  </joint>
  <joint name="j2" type="fixed">
    <parent link="wrist_camera_link"/>
    <child link="wrist_camera_optical_frame"/>
  </joint>
</robot>
"""
    urdf_file = tmp_path / "cam_arm.urdf"
    urdf_file.write_text(xml_text, encoding="utf-8")
    robot = parse_urdf_file(urdf_file)
    assert len(robot.cameras) == 1
    assert robot.cameras[0].link_name == "wrist_camera_optical_frame"
    assert robot.cameras[0].optical_forward_axis == "+z"
