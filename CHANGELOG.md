# Changelog

All notable changes to `urdf-xray` will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.1.0] - 2026-12-18

### Added
- **Hardened Stdlib URDF Parser (`urdf_xray.parser`)**: Safe XML parser with `<!DOCTYPE>` / `<!ENTITY>` rejection, extracting links, symmetric $3 \times 3$ inertia matrices, primitive/mesh visual & collision geometries, joints, dynamics, and Gazebo/URDF/inferred RGB-D camera attachments.
- **Pure-Python `SE(3)` Forward-Kinematics & Reach Solver (`urdf_xray.kinematics`)**: $4 \times 4$ homogeneous transforms, Rodrigues' axis-angle rotation formula, directed tree cycle/orphan topology analysis, world link/joint/CoM poses, 3D camera FOV frustums, and quasi-random Halton reach envelopes.
- **10-Rule Robotics Physics Linter (`urdf_xray.physics_linter`)**: `URDF001`–`URDF010` catching kinematic cycles, zero dynamic mass, non-SPD inertia tensors (Sylvester's criterion), rigid-body triangle inequality violations ($\lambda_1 + \lambda_2 < \lambda_3$), zero joint axes, inverted limits, missing collision geometry, unresolved `package://` mesh URIs, `>1000:1` mass ratios, and undamped movable joints.
- **Zero-Build 3D Browser URDF Studio (`urdf-xray studio`)**: Offline dark-glass HTML5 Canvas 3D interactive viewer on `127.0.0.1` and `--export-html` standalone single-file HTML exporter with live joint sliders, X-Ray Inertia CoM spheres, RGB XYZ joint triads, translucent wrist-camera 3D FOV frustum cones, global CoM stability plumb dot, and physics scorecard drawer.
- **Built-in Synthetic URDF Presets (`urdf_xray.presets`)**: `so101_wrist_cam` (6-DoF desktop manipulator with wrist RGB-D camera scoring `100/100 A+`) and `flawed_humanoid_arm` (showcasing all 10 physics failure modes) for instant `--demo` usage.
- **Reporters & Blueprint SVG Exporter (`urdf_xray.reporters`)**: Terminal kinematic tree & physics scorecard, dark-mode vector SVG blueprint (`--svg`), JSON, and GitHub Markdown reporters.
- **Robotics `stdio` MCP Server (`urdf-xray mcp`)**: Dual-framing (NDJSON + `Content-Length`) JSON-RPC 2.0 MCP server exposing `urdf_inspect_tree`, `urdf_lint_physics`, and `urdf_forward_kinematics`.
