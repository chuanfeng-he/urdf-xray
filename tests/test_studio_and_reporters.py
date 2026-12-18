"""Tests for 3D Studio HTML export, localhost HTTP server lifecycle, and reporters."""

from __future__ import annotations

import json
import threading
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

from urdf_xray.kinematics import (
    analyze_topology,
    estimate_reach_envelope,
    solve_forward_kinematics,
)
from urdf_xray.parser import parse_urdf_string
from urdf_xray.physics_linter import lint_robot_physics
from urdf_xray.presets import build_demo_urdf
from urdf_xray.reporters import (
    export_blueprint_svg,
    render_fk_terminal_report,
    render_json_report,
    render_markdown_report,
    render_terminal_report,
)
from urdf_xray.studio_server import (
    create_studio_server,
    export_studio_html,
    render_studio_html,
)


def test_studio_html_export_and_xss_script_breakout_escaping(tmp_path: Path) -> None:
    xss_urdf = '<robot name="arm&lt;/script&gt;&lt;script&gt;alert(1)&lt;/script&gt;"><link name="base"/></robot>'
    robot = parse_urdf_string(xss_urdf)
    assert "</script><script>" in robot.name
    html_text = render_studio_html(robot)
    assert "</script><script>alert(1)" not in html_text
    assert "\\u003c/script>" in html_text

    out_file = export_studio_html(robot, tmp_path / "viewer.html")
    assert out_file.is_file()
    assert "URDF X-RAY" in out_file.read_text(encoding="utf-8")


def test_studio_http_server_live_endpoints_and_clean_socket_close() -> None:
    robot = parse_urdf_string(build_demo_urdf("so101_wrist_cam"))
    server = create_studio_server(robot, host="127.0.0.1", port=0)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        host, port = server.server_address[0], server.server_address[1]
        base_url = f"http://{host}:{port}"

        req_root = urllib.request.Request(f"{base_url}/", headers={"Connection": "close"})
        with urllib.request.urlopen(req_root, timeout=5.0) as resp:
            assert resp.status == 200
            body_html = resp.read().decode("utf-8")
            assert "so101_wrist_cam" in body_html
            assert "Joint Sliders" in body_html

        req_api = urllib.request.Request(f"{base_url}/api/model", headers={"Connection": "close"})
        with urllib.request.urlopen(req_api, timeout=5.0) as resp:
            assert resp.status == 200
            model_json = json.loads(resp.read().decode("utf-8"))
            assert model_json["robot_name"] == "so101_wrist_cam"
            assert model_json["audit"]["score"] == 100
            assert len(model_json["cameras"]) == 1
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=5.0)


def test_svg_blueprint_json_markdown_and_terminal_reporters(tmp_path: Path) -> None:
    robot = parse_urdf_string(build_demo_urdf("so101_wrist_cam"))
    topo = analyze_topology(robot)
    audit = lint_robot_physics(robot, topology=topo)
    fk = solve_forward_kinematics(robot, {"shoulder_pan": 0.3, "elbow_flex": 0.6}, topology=topo)
    reach = estimate_reach_envelope(robot, samples=32, topology=topo)

    term = render_terminal_report(robot, audit, fk, reach, topology=topo)
    assert "100/100 [A+]" in term
    assert "wrist_rgbd_cam" in term

    fk_term = render_fk_terminal_report(robot, fk, reach)
    assert "gripper_link" in fk_term
    assert "Camera Frustums:" in fk_term

    md = render_markdown_report(robot, audit, fk, reach)
    assert "## URDF X-Ray Physics & Kinematics Report" in md
    assert "| `gripper_link` |" in md

    parsed_json = json.loads(render_json_report(robot, audit, fk, reach, topology=topo))
    assert parsed_json["audit"]["grade"] == "A+"
    assert parsed_json["robot"]["dof_count"] == 6

    svg_path = export_blueprint_svg(tmp_path / "blueprint.svg", robot, audit, fk, reach, topology=topo)
    svg_content = svg_path.read_text(encoding="utf-8")
    # Ensure exported SVG is strictly well-formed XML
    svg_root = ET.fromstring(svg_content)
    assert svg_root.tag.endswith("svg")
    assert "URDF X-RAY BLUEPRINT" in svg_content


def test_repository_svg_assets_are_well_formed_xml() -> None:
    repo_root = Path(__file__).resolve().parent.parent
    for asset_rel in ("assets/demo.svg", "assets/badge.svg"):
        asset_path = repo_root / asset_rel
        assert asset_path.is_file()
        root = ET.fromstring(asset_path.read_text(encoding="utf-8"))
        assert root.tag.endswith("svg")

