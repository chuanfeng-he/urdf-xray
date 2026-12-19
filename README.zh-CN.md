<div align="center">

# `urdf-xray`

**零 ROS2 依赖的浏览器 3D URDF 机器人关节滑块与相机视锥体交互查看器、MuJoCo/Isaac 惯性张量物理静态检查器、正运动学求解器与具身智能 `stdio` MCP 服务器。**

[![CI](https://github.com/chuanfeng-he/urdf-xray/actions/workflows/ci.yml/badge.svg)](https://github.com/chuanfeng-he/urdf-xray/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/chuanfeng-he/urdf-xray?include_prereleases&label=release)](https://github.com/chuanfeng-he/urdf-xray/releases)
[![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-3b82f6.svg)](https://www.python.org/)
[![Zero Dependencies](https://img.shields.io/badge/dependencies-zero-10b981.svg)](#安装)
[![ROS2 Free](https://img.shields.io/badge/ROS2-not%20required-06b6d4.svg)](#核心特性)
[![License: MIT](https://img.shields.io/badge/License-MIT-f59e0b.svg)](LICENSE)

[![Indexed on TensorBlock MCP Index](https://mcp-index.tensorblock.co/v1/servers/github-chuanfeng-he-urdf-xray-ab0a59cb/badge.svg)](https://www.tensorblock.co/mcp/servers/github-chuanfeng-he-urdf-xray-ab0a59cb)

[**English**](README.md) | [**简体中文**](README.zh-CN.md)

<br/>

<img src="assets/demo.svg" alt="URDF X-Ray 3D Browser Studio Showcase" width="880"/>

</div>

---

## 核心特性

无需安装数 GB 的 ROS2（`rviz2`、`robot_state_publisher`）或重型 C++ 物理引擎，仅需标准 Python `>=3.10`（**零第三方运行时依赖、100% 离线运行**）即可完成 URDF 机器人模型三维透视、物理排错与运动学验证：

1. **零构建 3D 浏览器交互工作台 (`urdf-xray studio`)**：
   - 本地 `127.0.0.1` 即时启动暗色毛玻璃 HTML5 Canvas 3D 视图，并支持 `--export-html viewer.html` 导出单文件离线网页。
   - 支持鼠标旋转/平移/缩放、**X-Ray 质心惯性球透视**、**RGB XYZ 关节坐标轴系**、**腕部 RGB-D 相机 3D 视锥体 (FOV Frustum)**、**整机全局质心地面投影稳定点**，以及全部可动关节实时滑块与末端 `SE(3)` 位姿读数。
2. **10 项高价值物理仿真就绪度规则 (`URDF001`–`URDF010`)**：
   - 在导入 **MuJoCo**、**NVIDIA Isaac Lab**、**Gazebo** 或 **PyBullet** 之前，精准拦截导致首帧 `NaN` 爆炸的非对称正定（Non-SPD）惯性张量（Sylvester 主子式准则）、违背刚体三角不等式（$\lambda_1 + \lambda_2 < \lambda_3$）的非物理主惯性矩、运动学闭环/孤立连杆、零质量动态连杆、零模长关节轴与反转关节限位。
3. **纯 Python `SE(3)` 正运动学与工作空间包络求解 (`urdf-xray fk`)**：
   - 精确计算 $4 \times 4$ 齐次变换矩阵、Rodrigues 任意轴角旋转指数映射、各连杆与整机质心、相机三维视锥顶点以及基于 Halton 低差异序列的工作空间可达半径包络。
4. **暗色矢量 SVG 工程蓝图导出 (`--svg`)** 与 **双帧格式 `stdio` MCP 服务器 (`urdf-xray mcp`)**（同时兼容 `NDJSON` 与 `Content-Length` 协议帧）。

---

## 安装

```bash
pip install urdf-xray
```

或使用 `uvx` 免安装即开即用：

```bash
uvx urdf-xray --demo
```

---

## 30 秒快速体验（内置双预设，无需准备外部文件）

```bash
# 1. 检查内置 6 自由度腕部相机机械臂（满分 100/100 A+）
urdf-xray --demo

# 2. 演示存在物理缺陷的人形机械臂（一次性展示 URDF001-URDF010 全部诊断能力）
urdf-xray check --demo --preset flawed_humanoid_arm

# 3. 启动本地 3D 浏览器交互关节滑块与相机视锥工作台
urdf-xray studio --demo --open

# 4. 导出零依赖单文件离线 3D HTML 查看器
urdf-xray studio --demo --export-html so101_viewer.html

# 5. 计算任意关节角下的 SE(3) 正运动学并导出矢量 SVG 蓝图
urdf-xray fk --demo \
  --joint shoulder_pan=0.45 \
  --joint shoulder_lift=-0.35 \
  --joint elbow_flex=0.75 \
  --svg so101_blueprint.svg
```

---

## 物理检查规则目录 (`URDF001`–`URDF010`)

| 规则编号 | 严重级别 | 检查内容 | 预防的物理仿真器故障 |
| :--- | :--- | :--- | :--- |
| `URDF001` | **CRITICAL** | 运动学有向环、孤立连杆、多父节点或缺失连杆引用 | Featherstone ABA 铰接体树构建崩溃 |
| `URDF002` | **CRITICAL** | 动态可动连杆缺失质量或质量 `<= 0` | 质量矩阵 $M(q)$ 奇异导致除零崩溃 |
| `URDF003` | **CRITICAL** | **非对称正定 (Non-SPD) 惯性张量**（Sylvester 顺序主子式 $\le 0$） | MuJoCo / PyBullet 中 Cholesky 分解失败引发首帧 `NaN` 爆炸 |
| `URDF004` | **HIGH** | **刚体主惯性矩三角不等式违背**（$\lambda_1 + \lambda_2 < \lambda_3$） | 物理上不可能存在的负质量密度分布与角动量失稳 |
| `URDF005` | **HIGH** | 关节运动轴零向量（`axis="0 0 0"`） | 关节旋量无定义与雅可比矩阵 `NaN` 列 |
| `URDF006` | **HIGH** | 关节限位缺失或上下界反转（`lower > upper`、`effort <= 0`、`velocity <= 0`） | Isaac Lab 强化学习动作空间异常与关节约束失效 |
| `URDF007` | **MEDIUM** | 含 `<visual>` 外观的连杆缺失 `<collision>` 碰撞几何体 | 机械臂穿透桌面、地面或抓取目标物体 |
| `URDF008` | **MEDIUM** | 未解析的 `package://` 网格路径、缺失本地网格或极端缩放比例 | 无 ROS 容器加载网格失败或毫米/米单位错位放大 1000 倍 |
| `URDF009` | **LOW** | 相邻动态连杆极端质量比（`> 1000:1`） | PGS / Gauss-Seidel 迭代约束求解器病态刚度与抖动 |
| `URDF010` | **INFO** | 可动关节零阻尼且零摩擦（`damping=0, friction=0`） | 仿真中无能量耗散的永动振荡扩大 Sim-to-Real 差距 |

---

## MCP 服务器配置 (`urdf-xray mcp`)

在 Claude Code、OpenAI Codex 或 Cursor 中接入 `urdf-xray`：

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

提供工具：`urdf_inspect_tree`、`urdf_lint_physics`、`urdf_forward_kinematics`。

---

## 开源许可

本项目基于 [MIT License](LICENSE) 开源发布。
