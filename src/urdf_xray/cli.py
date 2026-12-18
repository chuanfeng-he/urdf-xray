"""Command-line interface for urdf-xray (check, fk, studio, mcp)."""

from __future__ import annotations

import argparse
import sys
from collections.abc import Sequence

from urdf_xray import __version__
from urdf_xray.kinematics import (
    analyze_topology,
    estimate_reach_envelope,
    solve_forward_kinematics,
)
from urdf_xray.mcp_server import run_mcp_stdio_server
from urdf_xray.models import RobotModel, Severity
from urdf_xray.parser import (
    URDFParseError,
    load_project_config,
    parse_urdf_file,
    parse_urdf_string,
)
from urdf_xray.physics_linter import lint_robot_physics
from urdf_xray.presets import PRESET_NAMES, build_demo_urdf
from urdf_xray.reporters import (
    export_blueprint_svg,
    render_fk_terminal_report,
    render_json_report,
    render_markdown_report,
    render_terminal_report,
)
from urdf_xray.studio_server import export_studio_html, serve_studio

_SUBCOMMANDS = frozenset({"check", "fk", "studio", "mcp"})


def _add_model_source_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "file",
        nargs="?",
        help="Path to a .urdf robot description file (omit when using --demo).",
    )
    parser.add_argument(
        "--demo",
        action="store_true",
        help="Load a built-in synthetic URDF preset with zero files required.",
    )
    parser.add_argument(
        "--preset",
        choices=list(PRESET_NAMES),
        default="so101_wrist_cam",
        help="Synthetic demo preset to load with --demo (default: so101_wrist_cam).",
    )


def _load_target_robot(args: argparse.Namespace) -> RobotModel:
    file_arg: str | None = getattr(args, "file", None)
    use_demo: bool = bool(getattr(args, "demo", False))
    preset: str = str(getattr(args, "preset", "so101_wrist_cam"))

    if file_arg:
        return parse_urdf_file(file_arg)
    if use_demo:
        return parse_urdf_string(build_demo_urdf(preset))
    raise ValueError("Provide a URDF file path or pass --demo.")


def _parse_joint_assignments(items: Sequence[str] | None) -> dict[str, float]:
    result: dict[str, float] = {}
    if not items:
        return result
    for raw in items:
        if "=" not in raw:
            raise ValueError(f"Expected --joint NAME=VALUE format, got {raw!r}.")
        name, val_str = raw.split("=", 1)
        jname = name.strip()
        if not jname:
            raise ValueError(f"Empty joint name in {raw!r}.")
        try:
            result[jname] = float(val_str.strip())
        except ValueError as exc:
            raise ValueError(f"Non-numeric joint value in {raw!r}.") from exc
    return result


def _parse_fail_on(raw: str) -> Severity | None:
    key = raw.strip().lower()
    if key == "none":
        return None
    return Severity(key)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="urdf-xray",
        description=(
            "Zero-ROS2 Browser 3D URDF Robot Joint-Slider & Camera-Frustum Viewer, "
            "MuJoCo/Isaac Inertia-Tensor Physics Linter, Forward-Kinematics Solver & Robotics MCP Server."
        ),
    )
    parser.add_argument(
        "-V",
        "--version",
        action="version",
        version=f"urdf-xray {__version__}",
    )

    subparsers = parser.add_subparsers(dest="command")

    # 1. check
    p_check = subparsers.add_parser(
        "check",
        help="Inspect URDF kinematic tree and run 10-rule physics & simulation readiness audit.",
    )
    _add_model_source_args(p_check)
    p_check.add_argument(
        "--format",
        choices=["terminal", "json", "markdown"],
        default="terminal",
        help="Output report format (default: terminal).",
    )
    p_check.add_argument(
        "--svg",
        metavar="PATH",
        help="Export dark-mode vector SVG Kinematic & Inertia Blueprint to PATH.",
    )
    p_check.add_argument(
        "--fail-on",
        choices=["critical", "high", "medium", "low", "info", "none"],
        default=None,
        help="Exit with code 1 if findings meet or exceed this severity (default: high).",
    )
    p_check.add_argument(
        "--ignore",
        metavar="RULES",
        default="",
        help="Comma-separated rule IDs to ignore (e.g. URDF010).",
    )

    # 2. fk
    p_fk = subparsers.add_parser(
        "fk",
        help="Compute SE(3) forward kinematics, link/global CoM, camera frustums, and reach bounds.",
    )
    _add_model_source_args(p_fk)
    p_fk.add_argument(
        "-j",
        "--joint",
        action="append",
        default=[],
        metavar="NAME=VAL",
        help="Set joint angle (rad) or prismatic displacement (m), repeatable (e.g. --joint shoulder_pan=0.5).",
    )
    p_fk.add_argument(
        "--clamp",
        action="store_true",
        help="Clamp revolute/prismatic joint positions to URDF [lower, upper] bounds.",
    )
    p_fk.add_argument(
        "--format",
        choices=["terminal", "json", "markdown"],
        default="terminal",
        help="Output format (default: terminal).",
    )
    p_fk.add_argument(
        "--svg",
        metavar="PATH",
        help="Export dark-mode vector SVG Kinematic & Inertia Blueprint at the solved pose.",
    )

    # 3. studio
    p_studio = subparsers.add_parser(
        "studio",
        help="Launch interactive 3D Browser URDF Joint-Slider & Camera-Frustum Studio (or export standalone HTML).",
    )
    _add_model_source_args(p_studio)
    p_studio.add_argument(
        "--host",
        default="127.0.0.1",
        help="Bind host address for local 3D Studio server (default: 127.0.0.1).",
    )
    p_studio.add_argument(
        "--port",
        type=int,
        default=8765,
        help="Bind TCP port for local 3D Studio server (default: 8765).",
    )
    p_studio.add_argument(
        "--open",
        action="store_true",
        help="Automatically open the 3D Studio URL in the default web browser.",
    )
    p_studio.add_argument(
        "--export-html",
        metavar="HTML_PATH",
        help="Export standalone zero-dependency single-file 3D HTML viewer and exit.",
    )

    # 4. mcp
    subparsers.add_parser(
        "mcp",
        help="Start stdio JSON-RPC 2.0 Model Context Protocol (MCP) server for robotics AI agents.",
    )

    return parser


def _normalize_argv(argv: Sequence[str]) -> list[str]:
    args = list(argv)
    if not args:
        return args
    first = args[0]
    if first in {"-h", "--help", "-V", "--version"} or first in _SUBCOMMANDS:
        return args
    # Shorthand: `urdf-xray --demo` or `urdf-xray my_robot.urdf` routes to `check`
    return ["check", *args]


def main(argv: Sequence[str] | None = None) -> int:
    raw_argv = list(argv) if argv is not None else sys.argv[1:]
    parser = build_parser()
    if not raw_argv:
        parser.print_help()
        return 0

    norm_argv = _normalize_argv(raw_argv)
    args = parser.parse_args(norm_argv)

    if args.command == "mcp":
        return run_mcp_stdio_server()

    try:
        robot = _load_target_robot(args)
    except (URDFParseError, FileNotFoundError, ValueError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2

    if args.command == "check":
        proj_cfg = load_project_config()
        cfg_ignore = proj_cfg.get("ignore_rules", [])
        ignore_set: set[str] = set()
        if isinstance(cfg_ignore, list):
            ignore_set.update(str(x).strip().upper() for x in cfg_ignore if str(x).strip())
        if args.ignore:
            ignore_set.update(x.strip().upper() for x in str(args.ignore).split(",") if x.strip())

        fail_on_str = args.fail_on or str(proj_cfg.get("fail_on", "high"))
        threshold = _parse_fail_on(fail_on_str)

        topo = analyze_topology(robot)
        audit = lint_robot_physics(robot, ignore_rules=ignore_set, topology=topo)
        fk = solve_forward_kinematics(robot, topology=topo)
        reach = estimate_reach_envelope(robot, topology=topo)

        if args.svg:
            export_blueprint_svg(args.svg, robot, audit, fk, reach, topology=topo)

        if args.format == "json":
            print(render_json_report(robot, audit, fk, reach, topology=topo))
        elif args.format == "markdown":
            print(render_markdown_report(robot, audit, fk, reach))
        else:
            print(render_terminal_report(robot, audit, fk, reach, topology=topo))

        return 1 if audit.has_failures_at_or_above(threshold) else 0

    if args.command == "fk":
        try:
            joint_map = _parse_joint_assignments(args.joint)
        except ValueError as exc:
            print(f"Error: {exc}", file=sys.stderr)
            return 2

        topo = analyze_topology(robot)
        fk = solve_forward_kinematics(
            robot,
            joint_positions=joint_map,
            clamp_limits=bool(args.clamp),
            topology=topo,
        )
        reach = estimate_reach_envelope(robot, topology=topo)
        audit = lint_robot_physics(robot, topology=topo)

        if args.svg:
            export_blueprint_svg(args.svg, robot, audit, fk, reach, topology=topo)

        if args.format == "json":
            print(render_json_report(robot, audit, fk, reach, topology=topo))
        elif args.format == "markdown":
            print(render_markdown_report(robot, audit, fk, reach))
        else:
            print(render_fk_terminal_report(robot, fk, reach))
        return 0

    if args.command == "studio":
        if args.export_html:
            out_path = export_studio_html(robot, args.export_html)
            print(f"Exported standalone 3D URDF X-Ray Studio HTML to {out_path}")
            return 0
        serve_studio(
            robot,
            host=str(args.host),
            port=int(args.port),
            open_browser=bool(args.open),
        )
        return 0

    parser.print_help()
    return 0
