"""Tests for dual-framing stdio MCP server (NDJSON + Content-Length) and CLI subcommands."""

from __future__ import annotations

import io
import json
from pathlib import Path

import pytest

from urdf_xray.cli import main
from urdf_xray.mcp_server import run_mcp_stdio_server


def test_mcp_ndjson_initialize_list_and_call_all_three_tools() -> None:
    requests = [
        {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}},
        {"jsonrpc": "2.0", "method": "notifications/initialized"},
        {"jsonrpc": "2.0", "id": 2, "method": "tools/list"},
        {
            "jsonrpc": "2.0",
            "id": 3,
            "method": "tools/call",
            "params": {"name": "urdf_inspect_tree", "arguments": {"preset": "so101_wrist_cam"}},
        },
        {
            "jsonrpc": "2.0",
            "id": 4,
            "method": "tools/call",
            "params": {"name": "urdf_lint_physics", "arguments": {"preset": "flawed_humanoid_arm"}},
        },
        {
            "jsonrpc": "2.0",
            "id": 5,
            "method": "tools/call",
            "params": {
                "name": "urdf_forward_kinematics",
                "arguments": {
                    "preset": "so101_wrist_cam",
                    "joint_positions": {"shoulder_pan": 0.5, "elbow_flex": -0.4},
                },
            },
        },
    ]
    stdin_buf = io.BytesIO(
        "\n".join(json.dumps(r) for r in requests).encode("utf-8") + b"\n"
    )
    stdout_buf = io.BytesIO()

    rc = run_mcp_stdio_server(stdin=stdin_buf, stdout=stdout_buf)
    assert rc == 0

    lines = [
        json.loads(line.decode("utf-8"))
        for line in stdout_buf.getvalue().splitlines()
        if line.strip()
    ]
    # 5 requests with id (notification produces no response)
    assert len(lines) == 5
    assert lines[0]["result"]["serverInfo"]["name"] == "urdf-xray"

    tool_names = {t["name"] for t in lines[1]["result"]["tools"]}
    assert tool_names == {
        "urdf_inspect_tree",
        "urdf_lint_physics",
        "urdf_forward_kinematics",
    }

    tree_data = lines[2]["result"]["structuredContent"]
    assert tree_data["dof_count"] == 6
    assert tree_data["is_valid_tree"] is True

    lint_data = lines[3]["result"]["structuredContent"]
    assert lint_data["score"] == 0
    assert len(lint_data["findings"]) >= 10

    fk_data = lines[4]["result"]["structuredContent"]
    assert fk_data["end_effector"]["link"] == "gripper_link"
    assert len(fk_data["cameras"]) == 1


def test_mcp_content_length_framing_roundtrip_and_error_handling() -> None:
    msgs = [
        {"jsonrpc": "2.0", "id": 10, "method": "ping"},
        {
            "jsonrpc": "2.0",
            "id": 11,
            "method": "tools/call",
            "params": {"name": "urdf_lint_physics", "arguments": {"urdf_xml": "<not_robot/>"}},
        },
        {"jsonrpc": "2.0", "id": 12, "method": "unknown/method"},
    ]
    raw_in = bytearray()
    for m in msgs:
        body = json.dumps(m).encode("utf-8")
        raw_in.extend(f"Content-Length: {len(body)}\r\n\r\n".encode("ascii"))
        raw_in.extend(body)

    stdout_buf = io.BytesIO()
    run_mcp_stdio_server(stdin=io.BytesIO(bytes(raw_in)), stdout=stdout_buf)

    out_bytes = stdout_buf.getvalue()
    assert out_bytes.startswith(b"Content-Length:")
    # Parse Content-Length framed responses
    stream = io.BytesIO(out_bytes)
    responses = []
    while True:
        hdr = stream.readline()
        if not hdr:
            break
        if not hdr.strip():
            continue
        length = int(hdr.split(b":", 1)[1].strip())
        blank = stream.readline()
        assert blank in {b"\r\n", b"\n"}
        payload = json.loads(stream.read(length).decode("utf-8"))
        responses.append(payload)

    assert len(responses) == 3
    assert responses[0]["result"] == {}
    assert responses[1]["result"]["isError"] is True
    assert responses[2]["error"]["code"] == -32601


def test_cli_shorthand_demo_and_check_exit_codes(capsys: pytest.CaptureFixture[str]) -> None:
    assert main(["--demo"]) == 0
    out_clean = capsys.readouterr().out
    assert "100/100 [A+]" in out_clean

    assert main(["check", "--demo", "--preset", "flawed_humanoid_arm", "--fail-on", "high"]) == 1
    out_flawed = capsys.readouterr().out
    assert "URDF003" in out_flawed

    assert main(["check", "--demo", "--preset", "flawed_humanoid_arm", "--fail-on", "none"]) == 0
    capsys.readouterr()


def test_cli_fk_with_joint_overrides_json_and_svg(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    svg_file = tmp_path / "fk_pose.svg"
    rc = main(
        [
            "fk",
            "--demo",
            "--joint",
            "shoulder_pan=0.4",
            "--joint",
            "elbow_flex=0.5",
            "--format",
            "json",
            "--svg",
            str(svg_file),
        ]
    )
    assert rc == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["forward_kinematics"]["joint_positions"]["shoulder_pan"] == pytest.approx(0.4)
    assert svg_file.is_file()


def test_cli_studio_export_html(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    html_out = tmp_path / "studio_demo.html"
    rc = main(["studio", "--demo", "--export-html", str(html_out)])
    assert rc == 0
    capsys.readouterr()
    assert html_out.is_file()
    assert html_out.stat().st_size > 8000
