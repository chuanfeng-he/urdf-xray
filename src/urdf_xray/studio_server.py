"""Zero-build interactive 3D Browser URDF Joint-Slider & Camera-Frustum Studio."""

from __future__ import annotations

import html
import json
import math
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

from urdf_xray import __version__
from urdf_xray.kinematics import (
    analyze_topology,
    estimate_reach_envelope,
    select_primary_end_effector,
    solve_forward_kinematics,
)
from urdf_xray.models import RobotModel
from urdf_xray.physics_linter import lint_robot_physics


class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    """ThreadingHTTPServer with deterministic socket reuse and daemon worker threads."""

    allow_reuse_address = True
    daemon_threads = True


def build_studio_payload(robot: RobotModel) -> dict[str, Any]:
    """Serialize parsed URDF, topology, inertia properties, cameras, and physics audit for the 3D client."""
    topo = analyze_topology(robot)
    audit = lint_robot_physics(robot, topology=topo)
    fk0 = solve_forward_kinematics(robot, topology=topo)
    reach = estimate_reach_envelope(robot, samples=64, topology=topo)
    ee_link = select_primary_end_effector(robot, topo)

    links_payload: dict[str, Any] = {}
    for name, link in robot.links.items():
        visuals_list: list[dict[str, Any]] = []
        for vis in link.visuals:
            rgba = vis.material.rgba if vis.material is not None else (0.56, 0.64, 0.74, 1.0)
            visuals_list.append(
                {
                    "origin": {"xyz": list(vis.origin.xyz), "rpy": list(vis.origin.rpy)},
                    "geometry": vis.geometry.to_dict(),
                    "rgba": list(rgba),
                }
            )
        inertial_dict: dict[str, Any] | None = None
        if link.inertial is not None:
            inertial_dict = {
                "mass": link.inertial.mass,
                "origin": {
                    "xyz": list(link.inertial.origin.xyz),
                    "rpy": list(link.inertial.origin.rpy),
                },
                "inertia": link.inertial.inertia.to_dict(),
            }
        links_payload[name] = {
            "name": name,
            "inertial": inertial_dict,
            "visuals": visuals_list,
            "collision_count": len(link.collisions),
        }

    joints_payload: list[dict[str, Any]] = []
    for joint in robot.joints:
        if joint.joint_type == "continuous":
            lo, hi = -math.pi, math.pi
        elif joint.joint_type == "revolute":
            lo = joint.limit.lower if (joint.limit and joint.limit.lower is not None) else -math.pi
            hi = joint.limit.upper if (joint.limit and joint.limit.upper is not None) else math.pi
        elif joint.joint_type == "prismatic":
            lo = joint.limit.lower if (joint.limit and joint.limit.lower is not None) else -0.25
            hi = joint.limit.upper if (joint.limit and joint.limit.upper is not None) else 0.25
        else:
            lo, hi = 0.0, 0.0
        if lo > hi:
            lo, hi = hi, lo
        joints_payload.append(
            {
                "name": joint.name,
                "type": joint.joint_type,
                "parent": joint.parent,
                "child": joint.child,
                "origin": {"xyz": list(joint.origin.xyz), "rpy": list(joint.origin.rpy)},
                "axis": list(joint.axis),
                "slider": joint.is_slider_controllable,
                "lower": round(lo, 6),
                "upper": round(hi, 6),
                "effort": joint.limit.effort if joint.limit else None,
                "velocity": joint.limit.velocity if joint.limit else None,
                "damping": joint.dynamics.damping,
                "friction": joint.dynamics.friction,
            }
        )

    return {
        "version": __version__,
        "robot_name": robot.name,
        "root_links": list(topo.root_links) if topo.root_links else list(robot.links.keys())[:1],
        "end_effector_link": ee_link,
        "dof_count": robot.dof_count,
        "total_mass_kg": round(fk0.total_mass, 6),
        "reach": reach.to_dict(),
        "links": links_payload,
        "joints": joints_payload,
        "cameras": [cam.to_dict() for cam in robot.cameras],
        "audit": audit.to_dict(),
    }


_STUDIO_HTML_TEMPLATE = """\
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width, initial-scale=1"/>
<title>__PAGE_TITLE__</title>
<style>
  :root {
    --bg-deep: #070b12;
    --glass: rgba(14, 21, 35, 0.84);
    --glass-border: rgba(99, 138, 198, 0.22);
    --text-main: #e6edf7;
    --text-dim: #8b9bb4;
    --cyan: #22d3ee;
    --blue: #3b82f6;
    --amber: #f59e0b;
    --emerald: #10b981;
    --rose: #f43f5e;
    --violet: #a855f7;
    --mono: "JetBrains Mono", "SFMono-Regular", Consolas, "Liberation Mono", Menlo, monospace;
    --sans: Inter, -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  html, body {
    width: 100%; height: 100%; overflow: hidden;
    background: radial-gradient(circle at 50% 35%, #10192b 0%, #070b12 72%);
    color: var(--text-main);
    font-family: var(--sans);
    user-select: none;
  }
  #viewport {
    position: fixed; inset: 0;
    width: 100vw; height: 100vh;
    display: block; cursor: grab;
  }
  #viewport:active { cursor: grabbing; }

  .topbar {
    position: fixed; top: 14px; left: 16px; right: 16px;
    height: 52px; padding: 0 18px;
    display: flex; align-items: center; justify-content: space-between;
    background: var(--glass);
    border: 1px solid var(--glass-border);
    border-radius: 12px;
    backdrop-filter: blur(14px);
    z-index: 20;
    box-shadow: 0 10px 30px rgba(0,0,0,0.45);
  }
  .brand {
    display: flex; align-items: center; gap: 12px;
  }
  .brand-badge {
    background: linear-gradient(135deg, #0ea5e9, #6366f1);
    color: #fff; font-family: var(--mono); font-weight: 700;
    font-size: 12px; padding: 4px 9px; border-radius: 6px;
    letter-spacing: 0.4px;
  }
  .robot-title {
    font-size: 15px; font-weight: 600; color: #f8fafc;
  }
  .robot-meta {
    font-family: var(--mono); font-size: 12px; color: var(--text-dim);
  }
  .toolbar {
    display: flex; align-items: center; gap: 8px; flex-wrap: wrap;
  }
  .btn {
    background: rgba(30, 42, 66, 0.78);
    color: var(--text-main);
    border: 1px solid rgba(110, 145, 196, 0.25);
    border-radius: 7px;
    padding: 6px 11px;
    font-size: 12px; font-family: var(--mono);
    cursor: pointer; transition: all 0.14s ease;
  }
  .btn:hover { border-color: var(--cyan); color: #fff; }
  .btn.active {
    background: rgba(34, 211, 238, 0.16);
    border-color: var(--cyan);
    color: var(--cyan);
  }
  .score-pill {
    font-family: var(--mono); font-weight: 700; font-size: 12px;
    padding: 6px 12px; border-radius: 999px; cursor: pointer;
    border: 1px solid rgba(16, 185, 129, 0.45);
    background: rgba(16, 185, 129, 0.14); color: #34d399;
  }
  .score-pill.warn {
    border-color: rgba(245, 158, 11, 0.5);
    background: rgba(245, 158, 11, 0.16); color: #fbbf24;
  }
  .score-pill.bad {
    border-color: rgba(244, 63, 94, 0.5);
    background: rgba(244, 63, 94, 0.16); color: #fb7185;
  }

  .panel-left {
    position: fixed; top: 80px; left: 16px; bottom: 16px;
    width: 320px;
    background: var(--glass);
    border: 1px solid var(--glass-border);
    border-radius: 12px;
    backdrop-filter: blur(14px);
    display: flex; flex-direction: column;
    z-index: 15;
    box-shadow: 0 12px 32px rgba(0,0,0,0.42);
  }
  .panel-header {
    padding: 13px 16px;
    border-bottom: 1px solid rgba(99, 138, 198, 0.16);
    display: flex; align-items: center; justify-content: space-between;
  }
  .panel-header h2 {
    font-size: 12px; font-weight: 700; text-transform: uppercase;
    letter-spacing: 0.9px; color: var(--cyan); font-family: var(--mono);
  }
  .sliders-scroll {
    flex: 1; overflow-y: auto; padding: 12px 15px;
    display: flex; flex-direction: column; gap: 11px;
  }
  .joint-card {
    background: rgba(9, 14, 25, 0.62);
    border: 1px solid rgba(99, 138, 198, 0.15);
    border-radius: 9px; padding: 10px 11px;
  }
  .joint-top {
    display: flex; justify-content: space-between; align-items: center;
    margin-bottom: 6px;
  }
  .joint-name {
    font-family: var(--mono); font-size: 12px; font-weight: 600; color: #f1f5f9;
  }
  .joint-val {
    font-family: var(--mono); font-size: 11.5px; color: var(--cyan);
  }
  .joint-sub {
    display: flex; justify-content: space-between;
    font-family: var(--mono); font-size: 10px; color: var(--text-dim);
    margin-top: 4px;
  }
  input[type=range] {
    width: 100%; accent-color: #22d3ee; cursor: pointer;
  }

  .panel-right {
    position: fixed; top: 80px; right: 16px;
    width: 340px; max-height: calc(100vh - 96px);
    display: flex; flex-direction: column; gap: 12px;
    z-index: 15;
  }
  .card {
    background: var(--glass);
    border: 1px solid var(--glass-border);
    border-radius: 12px;
    backdrop-filter: blur(14px);
    padding: 13px 15px;
    box-shadow: 0 12px 32px rgba(0,0,0,0.42);
  }
  .card h3 {
    font-family: var(--mono); font-size: 11.5px; font-weight: 700;
    text-transform: uppercase; letter-spacing: 0.8px;
    color: var(--cyan); margin-bottom: 9px;
  }
  .kv-grid {
    display: grid; grid-template-columns: 92px 1fr;
    gap: 5px 8px; font-family: var(--mono); font-size: 11.5px;
  }
  .kv-key { color: var(--text-dim); }
  .kv-val { color: #f8fafc; text-align: right; }
  .drawer {
    overflow-y: auto; max-height: 44vh;
    display: flex; flex-direction: column; gap: 8px;
  }
  .drawer.hidden { display: none; }
  .finding-item {
    background: rgba(9, 14, 25, 0.72);
    border-left: 3px solid var(--amber);
    border-radius: 6px; padding: 8px 10px;
    font-size: 11.5px; line-height: 1.42;
  }
  .finding-item.critical { border-left-color: var(--rose); }
  .finding-item.high { border-left-color: #fb923c; }
  .finding-item.medium { border-left-color: var(--amber); }
  .finding-item.low { border-left-color: var(--blue); }
  .finding-item.info { border-left-color: var(--text-dim); }
  .finding-head {
    display: flex; justify-content: space-between;
    font-family: var(--mono); font-size: 11px; font-weight: 700;
    margin-bottom: 3px;
  }
  .legend-bar {
    position: fixed; bottom: 16px; left: 352px;
    background: var(--glass);
    border: 1px solid var(--glass-border);
    border-radius: 9px; padding: 7px 13px;
    font-family: var(--mono); font-size: 11px; color: var(--text-dim);
    display: flex; gap: 14px; align-items: center; z-index: 12;
  }
  .dot { display: inline-block; width: 8px; height: 8px; border-radius: 50%; margin-right: 5px; }
  @media (max-width: 980px) {
    .panel-right, .legend-bar { display: none; }
  }
</style>
</head>
<body>
<canvas id="viewport"></canvas>

<header class="topbar">
  <div class="brand">
    <span class="brand-badge">URDF X-RAY</span>
    <div>
      <div class="robot-title" id="robotTitle">Robot</div>
      <div class="robot-meta" id="robotMeta">0 DoF</div>
    </div>
  </div>
  <div class="toolbar">
    <button class="btn active" id="btnXray" title="Toggle X-Ray translucent links & Inertia CoM spheres">X-Ray CoM</button>
    <button class="btn active" id="btnAxes" title="Toggle RGB XYZ Joint Coordinate Triads">XYZ Axes</button>
    <button class="btn active" id="btnFrustum" title="Toggle Wrist-Camera 3D FOV Frustum">Cam Frustum</button>
    <button class="btn active" id="btnComProj" title="Toggle Global CoM Ground Stability Projection">CoM Plumb</button>
    <button class="btn" id="btnAnim" title="Animate smooth sinusoidal joint trajectory">Sine Sweep</button>
    <button class="btn" id="btnCamReset" title="Reset 3D Orbit Camera">Reset View</button>
    <div class="score-pill" id="scorePill" title="Toggle Physics Linter Scorecard Drawer">100/100 A+</div>
  </div>
</header>

<aside class="panel-left">
  <div class="panel-header">
    <h2>Joint Sliders</h2>
    <div style="display:flex;gap:6px;">
      <button class="btn" id="btnDemoPose" style="padding:4px 8px;font-size:11px;">Pose</button>
      <button class="btn" id="btnZeroPose" style="padding:4px 8px;font-size:11px;">Zero</button>
    </div>
  </div>
  <div class="sliders-scroll" id="slidersContainer"></div>
</aside>

<aside class="panel-right">
  <div class="card">
    <h3>End-Effector &amp; CoM Telemetry</h3>
    <div class="kv-grid">
      <span class="kv-key">EE Link</span><span class="kv-val" id="eeLinkName">-</span>
      <span class="kv-key">EE XYZ (m)</span><span class="kv-val" id="eeXyz">0.000, 0.000, 0.000</span>
      <span class="kv-key">EE RPY (°)</span><span class="kv-val" id="eeRpyDeg">0.0, 0.0, 0.0</span>
      <span class="kv-key">EE RPY (rad)</span><span class="kv-val" id="eeRpyRad">0.000, 0.000, 0.000</span>
      <span class="kv-key">Total Mass</span><span class="kv-val" id="totalMass">0.000 kg</span>
      <span class="kv-key">Global CoM</span><span class="kv-val" id="globalCom">0.000, 0.000, 0.000</span>
      <span class="kv-key">Max Reach</span><span class="kv-val" id="maxReach">0.000 m</span>
    </div>
  </div>

  <div class="card" id="linterCard">
    <h3 style="display:flex;justify-content:space-between;align-items:center;">
      <span>Physics Linter Scorecard</span>
      <span id="findingCount" style="color:var(--text-dim);font-size:11px;">0 issues</span>
    </h3>
    <div class="drawer" id="findingsDrawer"></div>
  </div>
</aside>

<div class="legend-bar">
  <span><i class="dot" style="background:#f43f5e"></i>+X</span>
  <span><i class="dot" style="background:#22c55e"></i>+Y</span>
  <span><i class="dot" style="background:#38bdf8"></i>+Z</span>
  <span><i class="dot" style="background:#f59e0b"></i>Inertia CoM</span>
  <span><i class="dot" style="background:#22d3ee"></i>Camera FOV</span>
  <span>Drag: Orbit &middot; Shift+Drag: Pan &middot; Wheel: Zoom</span>
</div>

<script id="urdf-model-data" type="application/json">__MODEL_JSON__</script>
<script>
(() => {
  "use strict";
  const MODEL = JSON.parse(document.getElementById("urdf-model-data").textContent);
  const canvas = document.getElementById("viewport");
  const ctx = canvas.getContext("2d");

  const state = {
    q: {},
    xray: true,
    showAxes: true,
    showFrustum: true,
    showComProj: true,
    animate: false,
    drawerOpen: true,
    azim: 0.72,
    elev: 0.44,
    dist: 0.88,
    target: [0.08, 0.0, 0.20],
    dragging: false,
    panMode: false,
    lastX: 0,
    lastY: 0,
    animT: 0
  };

  for (const j of MODEL.joints) {
    state.q[j.name] = 0.0;
  }
  const maxR = (MODEL.reach && MODEL.reach.max_reach_m) ? MODEL.reach.max_reach_m : 0.45;
  state.dist = Math.max(0.45, maxR * 2.05);
  state.target = [maxR * 0.16, 0.0, maxR * 0.42];

  // --- Pure SE(3) Math ---
  function mat4Identity() {
    return [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1];
  }
  function mat4Mul(a, b) {
    const out = new Array(16).fill(0);
    for (let r = 0; r < 4; r++) {
      for (let c = 0; c < 4; c++) {
        out[r*4 + c] =
          a[r*4 + 0]*b[0*4 + c] +
          a[r*4 + 1]*b[1*4 + c] +
          a[r*4 + 2]*b[2*4 + c] +
          a[r*4 + 3]*b[3*4 + c];
      }
    }
    return out;
  }
  function rpyToMat4(xyz, rpy) {
    const [cr, sr] = [Math.cos(rpy[0]), Math.sin(rpy[0])];
    const [cp, sp] = [Math.cos(rpy[1]), Math.sin(rpy[1])];
    const [cy, sy] = [Math.cos(rpy[2]), Math.sin(rpy[2])];
    return [
      cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr, xyz[0],
      sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr, xyz[1],
      -sp,   cp*sr,            cp*cr,            xyz[2],
      0,     0,                0,                1
    ];
  }
  function mat4ToRpy(m) {
    const sp = -m[8];
    let r, p, y;
    if (Math.abs(sp) < 0.999999) {
      p = Math.asin(Math.max(-1, Math.min(1, sp)));
      r = Math.atan2(m[9], m[10]);
      y = Math.atan2(m[4], m[0]);
    } else {
      p = sp > 0 ? Math.PI/2 : -Math.PI/2;
      y = 0;
      r = sp > 0 ? Math.atan2(m[1], m[5]) : Math.atan2(-m[1], m[5]);
    }
    return [r, p, y];
  }
  function axisRotMat4(axis, theta) {
    const n = Math.hypot(axis[0], axis[1], axis[2]);
    if (n < 1e-12 || Math.abs(theta) < 1e-15) return mat4Identity();
    const [ux, uy, uz] = [axis[0]/n, axis[1]/n, axis[2]/n];
    const c = Math.cos(theta), s = Math.sin(theta), v = 1 - c;
    return [
      ux*ux*v + c,    ux*uy*v - uz*s, ux*uz*v + uy*s, 0,
      uy*ux*v + uz*s, uy*uy*v + c,    uy*uz*v - ux*s, 0,
      uz*ux*v - uy*s, uz*uy*v + ux*s, uz*uz*v + c,    0,
      0, 0, 0, 1
    ];
  }
  function axisTransMat4(axis, d) {
    const n = Math.hypot(axis[0], axis[1], axis[2]);
    if (n < 1e-12) return mat4Identity();
    return [1,0,0,(axis[0]/n)*d, 0,1,0,(axis[1]/n)*d, 0,0,1,(axis[2]/n)*d, 0,0,0,1];
  }
  function transformPt(m, p) {
    return [
      m[0]*p[0] + m[1]*p[1] + m[2]*p[2] + m[3],
      m[4]*p[0] + m[5]*p[1] + m[6]*p[2] + m[7],
      m[8]*p[0] + m[9]*p[1] + m[10]*p[2] + m[11]
    ];
  }
  function transformDir(m, d) {
    return [
      m[0]*d[0] + m[1]*d[1] + m[2]*d[2],
      m[4]*d[0] + m[5]*d[1] + m[6]*d[2],
      m[8]*d[0] + m[9]*d[1] + m[10]*d[2]
    ];
  }

  // Adjacency map
  const outgoing = {};
  for (const lname of Object.keys(MODEL.links)) outgoing[lname] = [];
  for (const j of MODEL.joints) {
    if (outgoing[j.parent] && MODEL.links[j.child]) {
      outgoing[j.parent].push(j);
    }
  }

  function solveFK() {
    const linkT = {};
    const jointFrames = [];
    const queue = [];
    for (const r of MODEL.root_links) {
      if (MODEL.links[r] && !linkT[r]) {
        linkT[r] = mat4Identity();
        queue.push(r);
      }
    }
    let idx = 0;
    while (idx < queue.length) {
      const p = queue[idx++];
      const tp = linkT[p];
      for (const j of (outgoing[p] || [])) {
        if (linkT[j.child]) continue;
        const qVal = state.q[j.name] || 0;
        const tOrig = rpyToMat4(j.origin.xyz, j.origin.rpy);
        let tMot = mat4Identity();
        if (j.type === "revolute" || j.type === "continuous") {
          tMot = axisRotMat4(j.axis, qVal);
        } else if (j.type === "prismatic") {
          tMot = axisTransMat4(j.axis, qVal);
        }
        const tc = mat4Mul(tp, mat4Mul(tOrig, tMot));
        linkT[j.child] = tc;
        jointFrames.push({ joint: j, T: tc, parentPos: [tp[3], tp[7], tp[11]], pos: [tc[3], tc[7], tc[11]] });
        queue.push(j.child);
      }
    }
    for (const lname of Object.keys(MODEL.links)) {
      if (!linkT[lname]) linkT[lname] = mat4Identity();
    }

    let totalMass = 0;
    const gCom = [0, 0, 0];
    const linkComs = [];
    for (const [lname, lspec] of Object.entries(MODEL.links)) {
      if (lspec.inertial && lspec.inertial.mass > 0) {
        const cw = transformPt(linkT[lname], lspec.inertial.origin.xyz);
        const m = lspec.inertial.mass;
        totalMass += m;
        gCom[0] += m * cw[0];
        gCom[1] += m * cw[1];
        gCom[2] += m * cw[2];
        linkComs.push({ name: lname, mass: m, pos: cw, spd: lspec.inertial.inertia.is_spd });
      }
    }
    if (totalMass > 0) {
      gCom[0] /= totalMass; gCom[1] /= totalMass; gCom[2] /= totalMass;
    }
    return { linkT, jointFrames, totalMass, gCom, linkComs };
  }

  // --- Geometry Mesh Builders in Local Visual Frame ---
  function buildBoxFaces(sx, sy, sz) {
    const hx = sx/2, hy = sy/2, hz = sz/2;
    const v = [
      [-hx,-hy,-hz],[hx,-hy,-hz],[hx,hy,-hz],[-hx,hy,-hz],
      [-hx,-hy, hz],[hx,-hy, hz],[hx,hy, hz],[-hx,hy, hz]
    ];
    return [
      [v[0],v[3],v[2],v[1]], [v[4],v[5],v[6],v[7]],
      [v[0],v[1],v[5],v[4]], [v[2],v[3],v[7],v[6]],
      [v[1],v[2],v[6],v[5]], [v[0],v[4],v[7],v[3]]
    ];
  }
  function buildCylinderFaces(r, len, segs = 14) {
    const hz = len/2;
    const faces = [];
    const top = [], bot = [];
    for (let i = 0; i < segs; i++) {
      const a0 = (i / segs) * Math.PI * 2;
      const a1 = ((i + 1) / segs) * Math.PI * 2;
      const [x0, y0] = [r * Math.cos(a0), r * Math.sin(a0)];
      const [x1, y1] = [r * Math.cos(a1), r * Math.sin(a1)];
      faces.push([[x0,y0,-hz],[x1,y1,-hz],[x1,y1,hz],[x0,y0,hz]]);
      top.push([x0, y0, hz]);
      bot.unshift([x0, y0, -hz]);
    }
    faces.push(top);
    faces.push(bot);
    return faces;
  }
  function buildSphereFaces(r) {
    const faces = [];
    const lat = 6, lon = 10;
    for (let i = 0; i < lat; i++) {
      const p0 = -Math.PI/2 + (i/lat)*Math.PI;
      const p1 = -Math.PI/2 + ((i+1)/lat)*Math.PI;
      for (let j = 0; j < lon; j++) {
        const t0 = (j/lon)*Math.PI*2;
        const t1 = ((j+1)/lon)*Math.PI*2;
        const pt = (p, t) => [r*Math.cos(p)*Math.cos(t), r*Math.cos(p)*Math.sin(t), r*Math.sin(p)];
        faces.push([pt(p0,t0), pt(p0,t1), pt(p1,t1), pt(p1,t0)]);
      }
    }
    return faces;
  }

  // Precompute local faces per link visual
  const cachedVisuals = [];
  for (const [lname, lspec] of Object.entries(MODEL.links)) {
    for (const vis of lspec.visuals) {
      const g = vis.geometry;
      let faces;
      if (g.kind === "box" && g.size) {
        faces = buildBoxFaces(g.size[0], g.size[1], g.size[2]);
      } else if (g.kind === "cylinder") {
        faces = buildCylinderFaces(g.radius || 0.03, g.length || 0.08);
      } else if (g.kind === "sphere") {
        faces = buildSphereFaces(g.radius || 0.03);
      } else {
        faces = buildBoxFaces(0.06, 0.05, 0.06);
      }
      cachedVisuals.push({
        linkName: lname,
        tVis: rpyToMat4(vis.origin.xyz, vis.origin.rpy),
        rgba: vis.rgba || [0.56, 0.64, 0.74, 1.0],
        faces
      });
    }
  }

  // --- Camera Projection ---
  function makeCamera() {
    const W = canvas.width, H = canvas.height;
    const ce = Math.cos(state.elev), se = Math.sin(state.elev);
    const ca = Math.cos(state.azim), sa = Math.sin(state.azim);
    const pos = [
      state.target[0] + state.dist * ce * ca,
      state.target[1] + state.dist * ce * sa,
      state.target[2] + state.dist * se
    ];
    let fx = state.target[0] - pos[0], fy = state.target[1] - pos[1], fz = state.target[2] - pos[2];
    const fn = Math.hypot(fx, fy, fz) || 1;
    fx /= fn; fy /= fn; fz /= fn;
    // right = normalize(cross(fwd, [0,0,1]))
    let rx = fy * 1 - fz * 0, ry = fz * 0 - fx * 1, rz = 0;
    const rn = Math.hypot(rx, ry, rz) || 1;
    rx /= rn; ry /= rn; rz /= rn;
    // up = cross(right, fwd)
    const ux = ry*fz - rz*fy, uy = rz*fx - rx*fz, uz = rx*fy - ry*fx;
    const focal = Math.min(W, H) * 0.96;

    return {
      pos,
      project(pt) {
        const dx = pt[0] - pos[0], dy = pt[1] - pos[1], dz = pt[2] - pos[2];
        const zc = dx*fx + dy*fy + dz*fz;
        if (zc <= 0.015) return null;
        const xc = dx*rx + dy*ry + dz*rz;
        const yc = dx*ux + dy*uy + dz*uz;
        const s = focal / zc;
        return [W * 0.5 + xc * s, H * 0.5 - yc * s, zc];
      }
    };
  }

  function drawLine3D(cam, a, b, stroke, width = 1.5, dash = []) {
    const pa = cam.project(a), pb = cam.project(b);
    if (!pa || !pb) return;
    ctx.save();
    ctx.beginPath();
    ctx.setLineDash(dash);
    ctx.strokeStyle = stroke;
    ctx.lineWidth = width;
    ctx.moveTo(pa[0], pa[1]);
    ctx.lineTo(pb[0], pb[1]);
    ctx.stroke();
    ctx.restore();
  }

  function renderFrame() {
    const fk = solveFK();
    updateTelemetryUI(fk);

    const W = canvas.width, H = canvas.height;
    ctx.clearRect(0, 0, W, H);
    const cam = makeCamera();

    // 1. Metric Ground Grid (10 cm cells)
    const gridExtent = 0.6;
    const step = 0.1;
    for (let g = -gridExtent; g <= gridExtent + 1e-6; g += step) {
      const major = Math.abs(g) < 1e-6;
      const col = major ? "rgba(100, 145, 215, 0.30)" : "rgba(65, 95, 145, 0.14)";
      drawLine3D(cam, [g, -gridExtent, 0], [g, gridExtent, 0], col, major ? 1.4 : 1);
      drawLine3D(cam, [-gridExtent, g, 0], [gridExtent, g, 0], col, major ? 1.4 : 1);
    }

    // 2. Depth-Sorted Solid/X-Ray Link Polygons
    const renderFaces = [];
    const lightDir = [0.48, -0.36, 0.80];
    for (const item of cachedVisuals) {
      const tWorld = mat4Mul(fk.linkT[item.linkName], item.tVis);
      for (const localPoly of item.faces) {
        const worldPts = localPoly.map(p => transformPt(tWorld, p));
        const projPts = [];
        let zSum = 0;
        let clipped = false;
        for (const wp of worldPts) {
          const pp = cam.project(wp);
          if (!pp) { clipped = true; break; }
          projPts.push(pp);
          zSum += pp[2];
        }
        if (clipped) continue;
        // Face normal shading
        const e1 = [worldPts[1][0]-worldPts[0][0], worldPts[1][1]-worldPts[0][1], worldPts[1][2]-worldPts[0][2]];
        const e2 = [worldPts[2][0]-worldPts[0][0], worldPts[2][1]-worldPts[0][1], worldPts[2][2]-worldPts[0][2]];
        const nx = e1[1]*e2[2] - e1[2]*e2[1];
        const ny = e1[2]*e2[0] - e1[0]*e2[2];
        const nz = e1[0]*e2[1] - e1[1]*e2[0];
        const nn = Math.hypot(nx, ny, nz) || 1;
        const ndotl = Math.abs((nx/nn)*lightDir[0] + (ny/nn)*lightDir[1] + (nz/nn)*lightDir[2]);
        const shade = 0.48 + 0.52 * ndotl;
        renderFaces.push({
          proj: projPts,
          depth: zSum / projPts.length,
          rgba: item.rgba,
          shade
        });
      }
    }
    renderFaces.sort((a, b) => b.depth - a.depth);

    const alpha = state.xray ? 0.28 : 0.94;
    for (const f of renderFaces) {
      const r = Math.min(255, Math.round(f.rgba[0] * 255 * f.shade));
      const g = Math.min(255, Math.round(f.rgba[1] * 255 * f.shade));
      const b = Math.min(255, Math.round(f.rgba[2] * 255 * f.shade));
      ctx.beginPath();
      ctx.moveTo(f.proj[0][0], f.proj[0][1]);
      for (let i = 1; i < f.proj.length; i++) ctx.lineTo(f.proj[i][0], f.proj[i][1]);
      ctx.closePath();
      ctx.fillStyle = `rgba(${r},${g},${b},${alpha})`;
      ctx.fill();
      ctx.strokeStyle = state.xray ? "rgba(148, 197, 255, 0.32)" : "rgba(15, 23, 42, 0.55)";
      ctx.lineWidth = state.xray ? 0.9 : 0.7;
      ctx.stroke();
    }

    // 3. Kinematic Skeleton Bones + X-Ray Link Inertia CoM Spheres
    if (state.xray) {
      for (const jf of fk.jointFrames) {
        drawLine3D(cam, jf.parentPos, jf.pos, "rgba(56, 189, 248, 0.72)", 2.0, [4, 3]);
      }
      for (const com of fk.linkComs) {
        const pc = cam.project(com.pos);
        if (!pc) continue;
        const radiusPx = Math.max(4.5, Math.min(16, (Math.cbrt(com.mass) * 10.5) / Math.max(0.35, pc[2])));
        const grad = ctx.createRadialGradient(pc[0]-radiusPx*0.3, pc[1]-radiusPx*0.3, 1, pc[0], pc[1], radiusPx);
        if (com.spd) {
          grad.addColorStop(0, "#fef08a");
          grad.addColorStop(0.55, "#f59e0b");
          grad.addColorStop(1, "rgba(180, 83, 9, 0.85)");
        } else {
          grad.addColorStop(0, "#fecdd3");
          grad.addColorStop(0.55, "#f43f5e");
          grad.addColorStop(1, "rgba(159, 18, 57, 0.9)");
        }
        ctx.beginPath();
        ctx.arc(pc[0], pc[1], radiusPx, 0, Math.PI * 2);
        ctx.fillStyle = grad;
        ctx.fill();
      }
    }

    // 4. Wrist-Camera 3D FOV Frustum Cones
    if (state.showFrustum) {
      for (const cspec of MODEL.cameras) {
        const tLink = fk.linkT[cspec.link_name];
        if (!tLink) continue;
        const tCam = mat4Mul(tLink, rpyToMat4(cspec.origin.xyz, cspec.origin.rpy));
        const orig = [tCam[3], tCam[7], tCam[11]];
        const th = Math.tan(Math.max(0.1, Math.min(2.6, cspec.horizontal_fov_rad)) * 0.5);
        const tv = th / Math.max(0.25, cspec.aspect_ratio || 1.333);
        const dn = cspec.near_clip || 0.04;
        const df = cspec.far_clip || 0.35;
        let nearL, farL, fwdTip;
        if (cspec.optical_forward_axis === "+z") {
          nearL = [[-dn*th,-dn*tv,dn],[dn*th,-dn*tv,dn],[dn*th,dn*tv,dn],[-dn*th,dn*tv,dn]];
          farL  = [[-df*th,-df*tv,df],[df*th,-df*tv,df],[df*th,df*tv,df],[-df*th,df*tv,df]];
          fwdTip = transformPt(tCam, [0, 0, df]);
        } else {
          nearL = [[dn,dn*th,dn*tv],[dn,-dn*th,dn*tv],[dn,-dn*th,-dn*tv],[dn,dn*th,-dn*tv]];
          farL  = [[df,df*th,df*tv],[df,-df*th,df*tv],[df,-df*th,-df*tv],[df,df*th,-df*tv]];
          fwdTip = transformPt(tCam, [df, 0, 0]);
        }
        const nearW = nearL.map(p => transformPt(tCam, p));
        const farW = farL.map(p => transformPt(tCam, p));

        // Translucent frustum side faces
        for (let i = 0; i < 4; i++) {
          const j = (i + 1) % 4;
          const p0 = cam.project(orig), p1 = cam.project(farW[i]), p2 = cam.project(farW[j]);
          if (p0 && p1 && p2) {
            ctx.beginPath();
            ctx.moveTo(p0[0], p0[1]);
            ctx.lineTo(p1[0], p1[1]);
            ctx.lineTo(p2[0], p2[1]);
            ctx.closePath();
            ctx.fillStyle = "rgba(34, 211, 238, 0.11)";
            ctx.fill();
          }
          drawLine3D(cam, orig, farW[i], "rgba(34, 211, 238, 0.85)", 1.5);
          drawLine3D(cam, nearW[i], nearW[j], "rgba(168, 85, 247, 0.75)", 1.2);
          drawLine3D(cam, farW[i], farW[j], "rgba(34, 211, 238, 0.92)", 1.7);
        }
        // Far plane translucent tint + crosshair
        const fp = farW.map(p => cam.project(p));
        if (fp.every(Boolean)) {
          ctx.beginPath();
          ctx.moveTo(fp[0][0], fp[0][1]);
          for (let k = 1; k < 4; k++) ctx.lineTo(fp[k][0], fp[k][1]);
          ctx.closePath();
          ctx.fillStyle = "rgba(56, 189, 248, 0.08)";
          ctx.fill();
        }
        drawLine3D(cam, orig, fwdTip, "rgba(250, 204, 21, 0.75)", 1.2, [4, 4]);
      }
    }

    // 5. RGB XYZ Joint Coordinate Triads
    if (state.showAxes) {
      const len = 0.042;
      // World origin triad
      drawLine3D(cam, [0,0,0], [len*1.3,0,0], "#f43f5e", 2.2);
      drawLine3D(cam, [0,0,0], [0,len*1.3,0], "#22c55e", 2.2);
      drawLine3D(cam, [0,0,0], [0,0,len*1.3], "#38bdf8", 2.2);

      for (const jf of fk.jointFrames) {
        const o = jf.pos;
        const ax = transformDir(jf.T, [len, 0, 0]);
        const ay = transformDir(jf.T, [0, len, 0]);
        const az = transformDir(jf.T, [0, 0, len]);
        drawLine3D(cam, o, [o[0]+ax[0], o[1]+ax[1], o[2]+ax[2]], "#f43f5e", 1.9);
        drawLine3D(cam, o, [o[0]+ay[0], o[1]+ay[1], o[2]+ay[2]], "#22c55e", 1.9);
        drawLine3D(cam, o, [o[0]+az[0], o[1]+az[1], o[2]+az[2]], "#38bdf8", 1.9);
      }
    }

    // 6. Global CoM Ground-Projection Stability Dot
    if (state.showComProj && fk.totalMass > 0) {
      const g3 = fk.gCom;
      const g0 = [g3[0], g3[1], 0.0];
      drawLine3D(cam, g3, g0, "rgba(16, 185, 129, 0.85)", 1.6, [5, 4]);
      const p0 = cam.project(g0);
      if (p0) {
        ctx.beginPath();
        ctx.arc(p0[0], p0[1], 9, 0, Math.PI * 2);
        ctx.strokeStyle = "rgba(16, 185, 129, 0.7)";
        ctx.lineWidth = 1.6;
        ctx.stroke();
        ctx.beginPath();
        ctx.arc(p0[0], p0[1], 4, 0, Math.PI * 2);
        ctx.fillStyle = "#10b981";
        ctx.fill();
      }
    }
  }

  // --- UI Construction & Telemetry ---
  document.getElementById("robotTitle").textContent = MODEL.robot_name;
  document.getElementById("robotMeta").textContent =
    `${MODEL.dof_count} DoF · ${Object.keys(MODEL.links).length} links · ${MODEL.cameras.length} cam`;
  document.getElementById("eeLinkName").textContent = MODEL.end_effector_link || "-";
  document.getElementById("maxReach").textContent = `${(MODEL.reach.max_reach_m || 0).toFixed(3)} m`;

  const scorePill = document.getElementById("scorePill");
  scorePill.textContent = `Physics ${MODEL.audit.score}/100 (${MODEL.audit.grade})`;
  if (MODEL.audit.score < 70) scorePill.classList.add("bad");
  else if (MODEL.audit.score < 90) scorePill.classList.add("warn");

  const findingsDrawer = document.getElementById("findingsDrawer");
  const findings = MODEL.audit.findings || [];
  document.getElementById("findingCount").textContent =
    findings.length === 0 ? "All 10 rules clean" : `${findings.length} finding(s)`;
  if (findings.length === 0) {
    const ok = document.createElement("div");
    ok.className = "finding-item info";
    ok.style.borderLeftColor = "#10b981";
    ok.textContent = "SPD inertia tensors, rigid-body triangle inequalities, collision meshes, and joint limits passed 100/100.";
    findingsDrawer.appendChild(ok);
  } else {
    for (const f of findings) {
      const div = document.createElement("div");
      div.className = `finding-item ${f.severity}`;
      const head = document.createElement("div");
      head.className = "finding-head";
      head.innerHTML = `<span>${f.rule_id} · ${f.severity.toUpperCase()}</span><span>${f.target}</span>`;
      const body = document.createElement("div");
      body.textContent = f.message;
      div.appendChild(head);
      div.appendChild(body);
      findingsDrawer.appendChild(div);
    }
  }

  const slidersContainer = document.getElementById("slidersContainer");
  const sliderInputs = {};
  const sliderLabels = {};
  const movable = MODEL.joints.filter(j => j.slider);
  if (movable.length === 0) {
    const empty = document.createElement("div");
    empty.style.color = "var(--text-dim)";
    empty.style.fontSize = "12px";
    empty.textContent = "No movable revolute/prismatic joints in this URDF.";
    slidersContainer.appendChild(empty);
  } else {
    for (const j of movable) {
      const card = document.createElement("div");
      card.className = "joint-card";
      const unit = j.type === "prismatic" ? "m" : "rad";
      const top = document.createElement("div");
      top.className = "joint-top";
      const nameEl = document.createElement("span");
      nameEl.className = "joint-name";
      nameEl.textContent = j.name;
      const valEl = document.createElement("span");
      valEl.className = "joint-val";
      valEl.textContent = `0.000 ${unit}`;
      top.appendChild(nameEl);
      top.appendChild(valEl);

      const input = document.createElement("input");
      input.type = "range";
      input.min = String(j.lower);
      input.max = String(j.upper);
      input.step = "0.005";
      input.value = "0";
      input.addEventListener("input", () => {
        state.q[j.name] = parseFloat(input.value);
        valEl.textContent = `${state.q[j.name].toFixed(3)} ${unit}`;
        renderFrame();
      });

      const sub = document.createElement("div");
      sub.className = "joint-sub";
      sub.innerHTML = `<span>${j.lower.toFixed(2)}</span><span>${j.type}</span><span>${j.upper.toFixed(2)}</span>`;

      card.appendChild(top);
      card.appendChild(input);
      card.appendChild(sub);
      slidersContainer.appendChild(card);
      sliderInputs[j.name] = input;
      sliderLabels[j.name] = { el: valEl, unit };
    }
  }

  function syncSliders() {
    for (const j of movable) {
      const v = state.q[j.name] || 0;
      if (sliderInputs[j.name]) sliderInputs[j.name].value = String(v);
      if (sliderLabels[j.name]) {
        sliderLabels[j.name].el.textContent = `${v.toFixed(3)} ${sliderLabels[j.name].unit}`;
      }
    }
  }

  function updateTelemetryUI(fk) {
    document.getElementById("totalMass").textContent = `${fk.totalMass.toFixed(3)} kg`;
    document.getElementById("globalCom").textContent =
      `${fk.gCom[0].toFixed(3)}, ${fk.gCom[1].toFixed(3)}, ${fk.gCom[2].toFixed(3)}`;
    const ee = MODEL.end_effector_link;
    if (ee && fk.linkT[ee]) {
      const m = fk.linkT[ee];
      const rpy = mat4ToRpy(m);
      const deg = rpy.map(v => (v * 180 / Math.PI).toFixed(1));
      document.getElementById("eeXyz").textContent =
        `${m[3].toFixed(3)}, ${m[7].toFixed(3)}, ${m[11].toFixed(3)}`;
      document.getElementById("eeRpyDeg").textContent = `${deg[0]}°, ${deg[1]}°, ${deg[2]}°`;
      document.getElementById("eeRpyRad").textContent =
        `${rpy[0].toFixed(3)}, ${rpy[1].toFixed(3)}, ${rpy[2].toFixed(3)}`;
    }
  }

  // Toolbar toggles
  function bindToggle(id, prop) {
    const btn = document.getElementById(id);
    btn.addEventListener("click", () => {
      state[prop] = !state[prop];
      btn.classList.toggle("active", state[prop]);
      renderFrame();
    });
  }
  bindToggle("btnXray", "xray");
  bindToggle("btnAxes", "showAxes");
  bindToggle("btnFrustum", "showFrustum");
  bindToggle("btnComProj", "showComProj");

  document.getElementById("scorePill").addEventListener("click", () => {
    findingsDrawer.classList.toggle("hidden");
  });

  document.getElementById("btnZeroPose").addEventListener("click", () => {
    state.animate = false;
    document.getElementById("btnAnim").classList.remove("active");
    for (const j of movable) state.q[j.name] = 0;
    syncSliders();
    renderFrame();
  });

  document.getElementById("btnDemoPose").addEventListener("click", () => {
    const demoTargets = [0.42, -0.55, 0.85, 0.35, -0.40, 0.50];
    movable.forEach((j, idx) => {
      const target = demoTargets[idx % demoTargets.length];
      state.q[j.name] = Math.max(j.lower, Math.min(j.upper, target));
    });
    syncSliders();
    renderFrame();
  });

  document.getElementById("btnCamReset").addEventListener("click", () => {
    state.azim = 0.72;
    state.elev = 0.44;
    state.dist = Math.max(0.45, maxR * 2.05);
    state.target = [maxR * 0.16, 0.0, maxR * 0.42];
    renderFrame();
  });

  document.getElementById("btnAnim").addEventListener("click", (e) => {
    state.animate = !state.animate;
    e.currentTarget.classList.toggle("active", state.animate);
    if (state.animate) requestAnimationFrame(tickAnim);
  });

  function tickAnim() {
    if (!state.animate) return;
    state.animT += 0.028;
    movable.forEach((j, idx) => {
      const mid = 0.5 * (j.lower + j.upper);
      const amp = 0.32 * (j.upper - j.lower);
      state.q[j.name] = mid + amp * Math.sin(state.animT + idx * 0.85);
    });
    syncSliders();
    renderFrame();
    requestAnimationFrame(tickAnim);
  }

  // Orbit / Pan / Zoom mouse handlers
  canvas.addEventListener("mousedown", (e) => {
    state.dragging = true;
    state.panMode = e.shiftKey || e.button === 2;
    state.lastX = e.clientX;
    state.lastY = e.clientY;
  });
  window.addEventListener("mouseup", () => { state.dragging = false; });
  canvas.addEventListener("contextmenu", (e) => e.preventDefault());
  window.addEventListener("mousemove", (e) => {
    if (!state.dragging) return;
    const dx = e.clientX - state.lastX;
    const dy = e.clientY - state.lastY;
    state.lastX = e.clientX;
    state.lastY = e.clientY;
    if (state.panMode) {
      const scale = state.dist * 0.0018;
      state.target[0] += (-Math.sin(state.azim) * dx) * scale;
      state.target[1] += (Math.cos(state.azim) * dx) * scale;
      state.target[2] += dy * scale;
    } else {
      state.azim -= dx * 0.0075;
      state.elev = Math.max(-1.45, Math.min(1.45, state.elev + dy * 0.0075));
    }
    renderFrame();
  });
  canvas.addEventListener("wheel", (e) => {
    e.preventDefault();
    const factor = e.deltaY > 0 ? 1.09 : 0.91;
    state.dist = Math.max(0.18, Math.min(6.0, state.dist * factor));
    renderFrame();
  }, { passive: false });

  function resize() {
    canvas.width = window.innerWidth;
    canvas.height = window.innerHeight;
    renderFrame();
  }
  window.addEventListener("resize", resize);
  // Apply an expressive initial showcase pose when slider bounds allow
  if (movable.length >= 3) {
    const initVals = [0.32, -0.38, 0.68, 0.24, 0.0, 0.35];
    movable.forEach((j, idx) => {
      const v = initVals[idx % initVals.length];
      if (v >= j.lower && v <= j.upper) state.q[j.name] = v;
    });
    syncSliders();
  }
  resize();
})();
</script>
</body>
</html>
"""


def render_studio_html(robot: RobotModel, title: str | None = None) -> str:
    """Render standalone single-file HTML5 3D URDF Studio viewer."""
    payload = build_studio_payload(robot)
    safe_title = html.escape(title or f"URDF X-Ray Studio — {robot.name}")
    safe_json = json.dumps(payload, separators=(",", ":")).replace("<", "\\u003c")
    return _STUDIO_HTML_TEMPLATE.replace("__PAGE_TITLE__", safe_title).replace(
        "__MODEL_JSON__", safe_json
    )


def export_studio_html(robot: RobotModel, output_path: str | Path) -> Path:
    """Write standalone single-file 3D viewer HTML to disk."""
    dest = Path(output_path)
    dest.parent.mkdir(parents=True, exist_ok=True)
    html_content = render_studio_html(robot)
    dest.write_text(html_content, encoding="utf-8")
    return dest


def create_studio_server(
    robot: RobotModel,
    host: str = "127.0.0.1",
    port: int = 8765,
) -> ReusableThreadingHTTPServer:
    """Create a configured HTTP server serving the 3D URDF Studio on localhost."""
    payload_bytes = json.dumps(build_studio_payload(robot), indent=2).encode("utf-8")
    html_bytes = render_studio_html(robot).encode("utf-8")

    class StudioRequestHandler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:  # noqa: N802
            path = self.path.split("?", 1)[0]
            if path in {"/", "/index.html"}:
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html_bytes)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(html_bytes)
            elif path == "/api/model":
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(payload_bytes)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(payload_bytes)
            else:
                msg = b"Not Found"
                self.send_response(404)
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.send_header("Content-Length", str(len(msg)))
                self.end_headers()
                self.wfile.write(msg)

        def log_message(self, format: str, *args: object) -> None:  # noqa: A002
            return

    return ReusableThreadingHTTPServer((host, port), StudioRequestHandler)


def serve_studio(
    robot: RobotModel,
    host: str = "127.0.0.1",
    port: int = 8765,
    open_browser: bool = False,
) -> None:
    """Start interactive 3D URDF Studio server until Ctrl+C."""
    server = create_studio_server(robot, host=host, port=port)
    raw_host = server.server_address[0]
    actual_host = (
        raw_host.decode("utf-8", errors="replace")
        if isinstance(raw_host, bytes | bytearray)
        else str(raw_host)
    )
    actual_port = int(server.server_address[1])
    url = f"http://{actual_host}:{actual_port}"
    print(f"URDF X-Ray 3D Studio serving '{robot.name}' at {url} (Ctrl+C to stop)")
    if open_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
