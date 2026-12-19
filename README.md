<div align="center">

# `urdf-xray`

**Zero-ROS2 Browser 3D URDF Robot Joint-Slider & Camera-Frustum Viewer, MuJoCo/Isaac Inertia-Tensor Physics Linter, Forward-Kinematics Solver & Robotics `stdio` MCP Server.**

[![CI](https://github.com/chuanfeng-he/urdf-xray/actions/workflows/ci.yml/badge.svg)](https://github.com/chuanfeng-he/urdf-xray/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/chuanfeng-he/urdf-xray?include_prereleases&label=release)](https://github.com/chuanfeng-he/urdf-xray/releases)
[![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-3b82f6.svg)](https://www.python.org/)
[![Zero Dependencies](https://img.shields.io/badge/dependencies-zero-10b981.svg)](#installation)
[![ROS2 Free](https://img.shields.io/badge/ROS2-not%20required-06b6d4.svg)](#why-urdf-xray)
[![License: MIT](https://img.shields.io/badge/License-MIT-f59e0b.svg)](LICENSE)

[![Indexed on TensorBlock MCP Index](https://mcp-index.tensorblock.co/v1/servers/github-chuanfeng-he-urdf-xray-ab0a59cb/badge.svg)](https://www.tensorblock.co/mcp/servers/github-chuanfeng-he-urdf-xray-ab0a59cb)

[**English**](README.md) | [**简体中文**](README.zh-CN.md)

<br/>

<img src="assets/demo.svg" alt="URDF X-Ray 3D Browser Studio Showcase" width="880"/>

</div>

---

## Why `urdf-xray`?

Inspecting a `.urdf` robot model or diagnosing why it explodes with `NaN` velocities on frame 1 in **MuJoCo**, **NVIDIA Isaac Lab**, **Gazebo**, or **PyBullet** traditionally requires installing gigabytes of ROS2 packages (`xacro`, `robot_state_publisher`, `rviz2`) or heavy C++ physics engines.

**`urdf-xray`** runs anywhere Python `>=3.10` runs — **zero external runtime dependencies, zero ROS2 setup, zero WebGL/CDN builds**:

- **Interactive 3D Browser Joint-Slider & Camera-Frustum Studio (`urdf-xray studio`)**: Instant offline dark-glass HTML5 Canvas 3D viewer on `127.0.0.1` (plus single-file `--export-html viewer.html` sharing) featuring orbit/pan/zoom, **X-Ray Inertia CoM spheres**, **RGB XYZ joint coordinate triads**, translucent **Wrist-Camera 3D FOV Frustum cones**, **Global CoM ground-projection stability dot**, and live `SE(3)` end-effector telemetry.
- **10-Rule Robotics Physics & Simulation Readiness Linter (`URDF001`–`URDF010`)**: Mathematically verifies Sylvester's Symmetric-Positive-Definite (SPD) inertia criterion ($\Delta_1, \Delta_2, \det(I) > 0$), exact $3 \times 3$ principal moment triangle inequalities ($\lambda_1 + \lambda_2 \ge \lambda_3$), acyclic kinematic topology, positive dynamic link masses, unit motion axes, joint limits, collision coverage, and portable mesh URIs.
- **Pure-Python `SE(3)` Forward Kinematics & Workspace Reach Solver (`urdf-xray fk`)**: Exact $4 \times 4$ homogeneous transformations, Rodrigues' axis-angle exponentials $\exp([\hat{\omega}]_\times \theta)$, link/global Centers of Mass, camera frustum geometry, and deterministic Halton workspace reach bounds.
- **Dark-Mode Vector SVG Blueprint Exporter (`--svg`)**: Export crisp isometric kinematic & inertia blueprints for documentation, pull requests, and hardware datasheets.
- **Robotics `stdio` MCP Server (`urdf-xray mcp`)**: Dual-framing (`NDJSON` + `Content-Length`) Model Context Protocol server giving Claude Code, OpenAI Codex, Cursor, and Gemini direct URDF tree inspection, physics linting, and forward-kinematics tools.

---

## Installation

```bash
pip install urdf-xray
```

Or run ephemerally with `uvx` (zero install):

```bash
uvx urdf-xray --demo
```

---

## 30-Second Quickstart (Zero Files Needed!)

`urdf-xray` ships with built-in synthetic URDF presets (`so101_wrist_cam` and `flawed_humanoid_arm`) so you can test every feature immediately:

```bash
# 1. Audit the built-in 6-DoF wrist-camera manipulator (scores 100/100 A+)
urdf-xray --demo

# 2. Catch all 10 physics bugs on the flawed humanoid arm showcase
urdf-xray check --demo --preset flawed_humanoid_arm

# 3. Launch the interactive 3D Browser Studio on http://127.0.0.1:8765
urdf-xray studio --demo --open

# 4. Export a standalone single-file 3D HTML viewer (shareable anywhere offline!)
urdf-xray studio --demo --export-html so101_viewer.html

# 5. Solve SE(3) forward kinematics at custom joint angles & export an SVG blueprint
urdf-xray fk --demo \
  --joint shoulder_pan=0.45 \
  --joint shoulder_lift=-0.35 \
  --joint elbow_flex=0.75 \
  --svg so101_blueprint.svg
```

---

## 10-Rule Robotics Physics Linter (`URDF001`–`URDF010`)

| Rule | Severity | Check | Simulator Failure Prevented |
| :--- | :--- | :--- | :--- |
| `URDF001` | **CRITICAL** | Kinematic cycle, orphan link, multi-parent link, or missing link ref | Articulated-Body Algorithm (ABA) tree builder crash |
| `URDF002` | **CRITICAL** | Non-positive or missing dynamic link mass (`mass <= 0`) | Singular mass matrix $M(q)$ division-by-zero |
| `URDF003` | **CRITICAL** | **Non-SPD Inertia Tensor** (Sylvester principal minors $\Delta_k \le 0$) | Cholesky factorization failure & frame-1 `NaN` explosion in MuJoCo/PyBullet |
| `URDF004` | **HIGH** | **Rigid-Body Triangle Inequality Violation** ($\lambda_1 + \lambda_2 < \lambda_3$) | Physically impossible negative spatial density & unstable angular momentum |
| `URDF005` | **HIGH** | Zero-norm joint motion axis (`axis="0 0 0"`) | Undefined joint subspace screw vector / `NaN` Jacobian column |
| `URDF006` | **HIGH** | Inverted or missing joint limits (`lower > upper`, `effort <= 0`, `velocity <= 0`) | Broken joint constraint clamping & RL action-space collapse in Isaac Lab |
| `URDF007` | **MEDIUM** | Missing `<collision>` geometry on links with `<visual>` geometry | Robot links ghosting straight through floors, tables, and objects |
| `URDF008` | **MEDIUM** | Unresolved `package://` / missing relative mesh URI or extreme scale | Headless container asset load failure or `1000x` mm-vs-m CAD blowup |
| `URDF009` | **LOW** | Extreme adjacent link mass ratio (`> 1000:1`) | Iterative PGS / Gauss-Seidel constraint solver stiffness & jitter |
| `URDF010` | **INFO** | Zero damping and zero friction on movable joint | Undamped perpetual joint oscillation widening the sim-to-real gap |

---

## CLI Reference

### `urdf-xray check`

```bash
urdf-xray check robot.urdf
urdf-xray check robot.urdf --fail-on medium --format markdown > report.md
urdf-xray check robot.urdf --format json --svg blueprint.svg
urdf-xray check robot.urdf --ignore URDF010
```

### `urdf-xray fk`

```bash
urdf-xray fk robot.urdf --joint j1=0.5 --joint j2=-0.8 --clamp
urdf-xray fk robot.urdf --joint j1=1.2 --format json
```

### `urdf-xray studio`

```bash
urdf-xray studio robot.urdf --port 8765 --open
urdf-xray studio robot.urdf --export-html standalone_viewer.html
```

---

## Robotics `stdio` MCP Server (`urdf-xray mcp`)

Connect `urdf-xray` to **Claude Code**, **OpenAI Codex**, **Cursor**, or any MCP client (`NDJSON` and `Content-Length` JSON-RPC 2.0 framing are both supported automatically):

```json
{
  "mcpServers": {
    "urdf-xray": {
      "command": "urdf-xray",
      "args": ["mcp"]
    }
  }
}
```

Exposed MCP tools:
1. `urdf_inspect_tree` — Inspect directed kinematic hierarchy, DoF, link masses, SPD flags, cameras, and workspace reach bounds.
2. `urdf_lint_physics` — Run `URDF001`–`URDF010` physics audit and receive `0–100` score, grade, and actionable remediations.
3. `urdf_forward_kinematics` — Compute exact `SE(3)` world poses, link/global CoM, and 3D camera FOV frustum vertices at arbitrary `joint_positions`.

---

## GitHub Action Integration

Gate robotics pull requests automatically in GitHub Actions:

```yaml
- name: Audit Robot URDF Physics & Kinematics
  uses: chuanfeng-he/urdf-xray@v0.1.0
  with:
    urdf-file: descriptions/so101.urdf
    fail-on: high
    format: terminal
    svg-output: artifacts/kinematic_blueprint.svg
```

---

## Python API

```python
from urdf_xray.kinematics import estimate_reach_envelope, solve_forward_kinematics
from urdf_xray.parser import parse_urdf_string
from urdf_xray.physics_linter import lint_robot_physics
from urdf_xray.presets import build_demo_urdf

robot = parse_urdf_string(build_demo_urdf("so101_wrist_cam"))
audit = lint_robot_physics(robot)
fk = solve_forward_kinematics(robot, {"shoulder_pan": 0.4, "elbow_flex": 0.7})
reach = estimate_reach_envelope(robot)

print(f"{robot.name}: {audit.score}/100 ({audit.grade}), max reach = {reach.max_reach_m:.3f} m")
print("Global CoM:", fk.global_com)
```

---

## License

Released under the [MIT License](LICENSE).
