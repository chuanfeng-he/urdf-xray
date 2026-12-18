"""Robotics stdio JSON-RPC 2.0 MCP Server (supporting both NDJSON and Content-Length framing)."""

from __future__ import annotations

import json
import sys
from typing import Any, BinaryIO

from urdf_xray import __version__
from urdf_xray.kinematics import (
    analyze_topology,
    estimate_reach_envelope,
    solve_forward_kinematics,
)
from urdf_xray.models import RobotModel
from urdf_xray.parser import URDFParseError, parse_urdf_file, parse_urdf_string
from urdf_xray.physics_linter import lint_robot_physics
from urdf_xray.presets import PRESET_NAMES, build_demo_urdf

MAX_MCP_MESSAGE_BYTES = 12 * 1024 * 1024

MCP_TOOLS_SCHEMA: list[dict[str, Any]] = [
    {
        "name": "urdf_inspect_tree",
        "description": (
            "Parse a URDF robot model (from file path, inline XML, or built-in preset) and return "
            "its directed kinematic tree, DoF count, link masses, inertia tensor SPD status, attached "
            "camera sensors, and workspace reach envelope."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "urdf_path": {
                    "type": "string",
                    "description": "Filesystem path to a .urdf file.",
                },
                "urdf_xml": {
                    "type": "string",
                    "description": "Inline URDF XML string.",
                },
                "preset": {
                    "type": "string",
                    "enum": list(PRESET_NAMES),
                    "description": "Built-in synthetic URDF preset name if urdf_path/urdf_xml are omitted.",
                },
            },
            "additionalProperties": False,
        },
    },
    {
        "name": "urdf_lint_physics",
        "description": (
            "Audit a URDF robot model against 10 robotics physics & simulation readiness rules "
            "(URDF001-URDF010: kinematic cycles, zero mass, non-SPD inertia tensors, triangle inequality "
            "violations, zero joint axes, inverted limits, missing collisions, unresolved meshes, extreme "
            "mass ratios, and zero joint damping) for MuJoCo, Isaac Lab, Gazebo, and PyBullet."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "urdf_path": {
                    "type": "string",
                    "description": "Filesystem path to a .urdf file.",
                },
                "urdf_xml": {
                    "type": "string",
                    "description": "Inline URDF XML string.",
                },
                "preset": {
                    "type": "string",
                    "enum": list(PRESET_NAMES),
                    "description": "Built-in synthetic URDF preset name.",
                },
                "ignore_rules": {
                    "type": "array",
                    "items": {"type": "string"},
                    "description": "Optional list of rule IDs to ignore (e.g. ['URDF010']).",
                },
            },
            "additionalProperties": False,
        },
    },
    {
        "name": "urdf_forward_kinematics",
        "description": (
            "Compute exact SE(3) world poses (xyz, roll/pitch/yaw), link Centers of Mass, global "
            "Center of Mass, end-effector pose, and 3D camera FOV frustum vertices at arbitrary "
            "joint positions."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "urdf_path": {
                    "type": "string",
                    "description": "Filesystem path to a .urdf file.",
                },
                "urdf_xml": {
                    "type": "string",
                    "description": "Inline URDF XML string.",
                },
                "preset": {
                    "type": "string",
                    "enum": list(PRESET_NAMES),
                    "description": "Built-in synthetic URDF preset name.",
                },
                "joint_positions": {
                    "type": "object",
                    "additionalProperties": {"type": "number"},
                    "description": "Dictionary mapping joint names to angle (rad) or displacement (m).",
                },
                "clamp_limits": {
                    "type": "boolean",
                    "description": "Clamp revolute/prismatic joint values to URDF [lower, upper] bounds.",
                },
            },
            "additionalProperties": False,
        },
    },
]


def _resolve_robot_from_args(args: dict[str, Any]) -> RobotModel:
    urdf_xml = args.get("urdf_xml")
    urdf_path = args.get("urdf_path")
    preset = args.get("preset")

    if isinstance(urdf_xml, str) and urdf_xml.strip():
        return parse_urdf_string(urdf_xml)
    if isinstance(urdf_path, str) and urdf_path.strip():
        return parse_urdf_file(urdf_path)
    chosen_preset = str(preset) if preset else "so101_wrist_cam"
    return parse_urdf_string(build_demo_urdf(chosen_preset))


def _execute_tool(name: str, arguments: dict[str, Any]) -> dict[str, Any]:
    robot = _resolve_robot_from_args(arguments)
    topo = analyze_topology(robot)

    if name == "urdf_inspect_tree":
        fk0 = solve_forward_kinematics(robot, topology=topo)
        reach = estimate_reach_envelope(robot, samples=64, topology=topo)
        return {
            "robot_name": robot.name,
            "dof_count": robot.dof_count,
            "total_mass_kg": round(fk0.total_mass, 6),
            "is_valid_tree": topo.is_valid_tree,
            "root_links": list(topo.root_links),
            "leaf_links": list(topo.leaf_links),
            "orphan_links": list(topo.orphan_links),
            "links": [
                {
                    "name": lname,
                    "mass_kg": round(lspec.inertial.mass, 6) if lspec.inertial else None,
                    "is_spd": lspec.inertial.inertia.is_spd() if lspec.inertial else None,
                    "visual_count": len(lspec.visuals),
                    "collision_count": len(lspec.collisions),
                }
                for lname, lspec in robot.links.items()
            ],
            "joints": [
                {
                    "name": j.name,
                    "type": j.joint_type,
                    "parent": j.parent,
                    "child": j.child,
                    "axis": list(j.axis),
                    "lower": j.limit.lower if j.limit else None,
                    "upper": j.limit.upper if j.limit else None,
                }
                for j in robot.joints
            ],
            "cameras": [c.to_dict() for c in robot.cameras],
            "reach_envelope": reach.to_dict(),
        }

    if name == "urdf_lint_physics":
        raw_ignore = arguments.get("ignore_rules")
        ignore_set = (
            {str(r) for r in raw_ignore}
            if isinstance(raw_ignore, list)
            else set()
        )
        report = lint_robot_physics(robot, ignore_rules=ignore_set, topology=topo)
        return report.to_dict()

    if name == "urdf_forward_kinematics":
        raw_joints = arguments.get("joint_positions")
        joint_map: dict[str, float] = {}
        if isinstance(raw_joints, dict):
            for k, v in raw_joints.items():
                if isinstance(v, int | float):
                    joint_map[str(k)] = float(v)
                else:
                    raise ValueError(f"Joint position for {k!r} must be numeric.")
        clamp = bool(arguments.get("clamp_limits", False))
        fk = solve_forward_kinematics(
            robot,
            joint_positions=joint_map,
            clamp_limits=clamp,
            topology=topo,
        )
        return fk.to_dict()

    raise KeyError(f"Unknown MCP tool: {name}")


def handle_jsonrpc_message(msg: dict[str, Any]) -> dict[str, Any] | None:
    """Process a single JSON-RPC 2.0 request or notification and return response dict (or None)."""
    method = msg.get("method")
    has_id = "id" in msg
    req_id = msg.get("id")
    params = msg.get("params")
    if not isinstance(params, dict):
        params = {}

    if not has_id:
        # JSON-RPC 2.0 notification (e.g. notifications/initialized)
        return None

    if method == "initialize":
        client_proto = params.get("protocolVersion")
        proto = str(client_proto) if isinstance(client_proto, str) and client_proto else "2024-11-05"
        return {
            "jsonrpc": "2.0",
            "id": req_id,
            "result": {
                "protocolVersion": proto,
                "capabilities": {"tools": {}},
                "serverInfo": {
                    "name": "urdf-xray",
                    "version": __version__,
                },
            },
        }

    if method == "ping":
        return {"jsonrpc": "2.0", "id": req_id, "result": {}}

    if method == "tools/list":
        return {
            "jsonrpc": "2.0",
            "id": req_id,
            "result": {"tools": MCP_TOOLS_SCHEMA},
        }

    if method == "tools/call":
        tool_name = params.get("name")
        tool_args = params.get("arguments")
        if not isinstance(tool_name, str) or not tool_name:
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "error": {"code": -32602, "message": "Missing required string parameter 'name'."},
            }
        if tool_args is None:
            tool_args = {}
        if not isinstance(tool_args, dict):
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "error": {"code": -32602, "message": "Tool 'arguments' must be an object."},
            }
        known_names = {t["name"] for t in MCP_TOOLS_SCHEMA}
        if tool_name not in known_names:
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "error": {"code": -32602, "message": f"Unknown tool '{tool_name}'."},
            }
        try:
            payload = _execute_tool(tool_name, tool_args)
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "result": {
                    "content": [
                        {
                            "type": "text",
                            "text": json.dumps(payload, indent=2),
                        }
                    ],
                    "structuredContent": payload,
                    "isError": False,
                },
            }
        except (URDFParseError, FileNotFoundError, ValueError) as exc:
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "result": {
                    "content": [{"type": "text", "text": f"URDF X-Ray error: {exc}"}],
                    "isError": True,
                },
            }

    return {
        "jsonrpc": "2.0",
        "id": req_id,
        "error": {"code": -32601, "message": f"Method not found: {method}"},
    }


def _read_framed_message(stream: BinaryIO) -> tuple[dict[str, Any] | None, str]:
    """Read next JSON-RPC message supporting both NDJSON and Content-Length headers."""
    while True:
        line = stream.readline()
        if not line:
            return (None, "eof")
        stripped = line.strip()
        if not stripped:
            continue

        if stripped.startswith((b"{", b"[")):
            if len(stripped) > MAX_MCP_MESSAGE_BYTES:
                raise ValueError("MCP NDJSON message exceeds maximum allowed byte length.")
            parsed = json.loads(stripped.decode("utf-8"))
            if not isinstance(parsed, dict):
                raise ValueError("Expected JSON object for JSON-RPC message.")
            return (parsed, "ndjson")

        lower = stripped.lower()
        if lower.startswith(b"content-length:"):
            length_str = stripped.split(b":", 1)[1].strip().decode("ascii")
            content_length = int(length_str)
            if content_length < 0 or content_length > MAX_MCP_MESSAGE_BYTES:
                raise ValueError(f"Invalid Content-Length: {content_length}")
            # Consume remaining headers up to blank line
            while True:
                hdr_line = stream.readline()
                if not hdr_line or hdr_line in {b"\r\n", b"\n"}:
                    break
            body = stream.read(content_length)
            if len(body) < content_length:
                return (None, "eof")
            parsed = json.loads(body.decode("utf-8"))
            if not isinstance(parsed, dict):
                raise ValueError("Expected JSON object for JSON-RPC message.")
            return (parsed, "content-length")

        raise ValueError(f"Unrecognized stdio MCP framing header: {stripped[:48]!r}")


def _write_framed_message(stream: BinaryIO, payload: dict[str, Any], framing: str) -> None:
    encoded = json.dumps(payload, separators=(",", ":")).encode("utf-8")
    if framing == "content-length":
        header = f"Content-Length: {len(encoded)}\r\n\r\n".encode("ascii")
        stream.write(header)
        stream.write(encoded)
    else:
        stream.write(encoded + b"\n")
    stream.flush()


def run_mcp_stdio_server(
    stdin: BinaryIO | None = None,
    stdout: BinaryIO | None = None,
) -> int:
    """Run the synchronous JSON-RPC 2.0 MCP loop over stdio."""
    in_stream = stdin if stdin is not None else sys.stdin.buffer
    out_stream = stdout if stdout is not None else sys.stdout.buffer

    while True:
        try:
            msg, framing = _read_framed_message(in_stream)
        except Exception as exc:
            err_resp = {
                "jsonrpc": "2.0",
                "id": None,
                "error": {"code": -32700, "message": f"Parse error: {exc}"},
            }
            _write_framed_message(out_stream, err_resp, "ndjson")
            continue

        if msg is None:
            break

        response = handle_jsonrpc_message(msg)
        if response is not None:
            _write_framed_message(out_stream, response, framing)

    return 0
