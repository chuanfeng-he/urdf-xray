# AGENTS.md — urdf-xray

Canonical engineering instructions for AI coding agents (OpenAI Codex, Claude Code, Cursor, GitHub Copilot, Gemini).

## Project Overview

`urdf-xray` is a zero-dependency Python (`>=3.10`) robotics CLI, interactive 3D browser joint-slider & camera-frustum viewer, physics readiness linter, `SE(3)` forward-kinematics solver, GitHub Action, and `stdio` Model Context Protocol (MCP) server:

1. **URDF Models & Hardened Parser (`src/urdf_xray/models.py`, `src/urdf_xray/parser.py`)**: Safe stdlib XML parser rejecting DTD/entity expansion while extracting links, 3x3 symmetric inertia tensors, primitive/mesh geometries, joints, and RGB-D camera sensors.
2. **Forward Kinematics & Workspace Reach (`src/urdf_xray/kinematics.py`)**: Pure-Python 4x4 `SE(3)` homogeneous transformation math (RPY rotations, Rodrigues axis-angle exponentials, prismatic translations), directed tree topology validation, global Center of Mass, 3D camera frustums, and Halton reach envelopes.
3. **Physics Readiness Linter (`src/urdf_xray/physics_linter.py`, `src/urdf_xray/presets.py`)**: 10 simulation readiness rules (`URDF001`–`URDF010`) catching kinematic cycles, zero mass, non-SPD inertia tensors, rigid-body triangle inequality violations, zero axes, inverted limits, missing collisions, unresolved mesh URIs, mass-ratio stiffness, and undamped joints.
4. **3D Studio, Reporters, CLI & MCP (`src/urdf_xray/studio_server.py`, `src/urdf_xray/reporters.py`, `src/urdf_xray/mcp_server.py`, `src/urdf_xray/cli.py`)**: Zero-build HTML5 Canvas 3D viewer, vector SVG blueprint exporter, JSON/Markdown reporters, and dual-framing `stdio` JSON-RPC 2.0 MCP server.

## Verified Directory Layout

- `src/urdf_xray/` — Core library, parser, `SE(3)` kinematics, physics linter, presets, 3D Studio, reporters, MCP server, and CLI.
- `tests/` — Deterministic cross-platform `pytest` suite.
- `assets/` — Vector 3D Studio showcase (`assets/demo.svg`) and physics score badge (`assets/badge.svg`).

## Verification Commands

```bash
ruff check src tests
mypy --strict --python-version 3.10 -p urdf_xray
pytest -v
```

## Mandatory Guardrails

- **Zero Runtime Dependencies on Python 3.11+**: Keep core runtime strictly on Python standard library (`tomli` backport allowed only for Python `<3.11`).
- **Offline & Safe XML Parsing**: Always reject `<!DOCTYPE` and `<!ENTITY` declarations prior to XML parsing and never add outbound telemetry or external CDN calls.
- **Strict Privacy Hygiene**: Never embed workstation home paths, local OS usernames, internal hostnames, private IPs, or personal emails in code, tests, fixtures, or SVGs.
