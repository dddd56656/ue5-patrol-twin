"""Self-contained zero-CDN offline interactive HTML + inline isometric SVG viewer.

Plots the patrol_office room, interior dividers, bridge deck & extruded piers,
color-coded beacons, Geo-Fence polygons, collision-free patrol trajectory, live
scrubbable LiDAR rays, defect pins (crack/spalling/corrosion/rebar_exposed),
and a live client-side ROS 2 <-> UE5 coordinate converter table.
"""

from __future__ import annotations

import html
import json
import math
from pathlib import Path
from typing import Any, Dict, Optional

from .bridge import run_dry_run
from .coords import (
    PoseROS,
    matrix4_max_abs_diff,
    ros_pose_to_matrix4,
    ros_to_ue_euler_deg,
    ros_to_ue_matrix4,
    ros_to_ue_point,
    ros_to_ue_pose,
    ue_to_ros_matrix4,
    ue_to_ros_pose,
)
from .world_twin import PatrolFollower, TwinWorld


def _safe_json_for_script(obj: Any) -> str:
    """Serialize JSON safely for embedding inside an HTML <script> block."""
    raw = json.dumps(obj, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    return raw.replace("</", "<\\/").replace("<!--", "<\\!--").replace("\u2028", "\\u2028").replace("\u2029", "\\u2029")


def _compute_coord_audit_rows(world: TwinWorld) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    for wp in world.waypoints:
        p_ros = PoseROS.from_xyz_rpy(wp.x, wp.y, 0.0, 0.0, 0.0, wp.yaw_rad)
        p_ue = ros_to_ue_pose(p_ros)
        p_back = ue_to_ros_pose(p_ue)
        m_ros = ros_pose_to_matrix4(p_ros)
        m_err = matrix4_max_abs_diff(m_ros, ue_to_ros_matrix4(ros_to_ue_matrix4(m_ros)))
        r_ue, p_ue_deg, y_ue = ros_to_ue_euler_deg(0.0, 0.0, wp.yaw_rad)
        rows.append({
            "kind": "waypoint",
            "id": wp.name,
            "ros_m": [round(p_ros.x, 3), round(p_ros.y, 3), round(p_ros.z, 3)],
            "ros_rpy_deg": [0.0, 0.0, round(math.degrees(wp.yaw_rad), 2)],
            "ue_cm": [round(p_ue.x, 1), round(p_ue.y, 1), round(p_ue.z, 1)],
            "ue_rot_deg": [round(r_ue, 2), round(p_ue_deg, 2), round(y_ue, 2)],
            "ue_quat": [round(p_ue.qx, 4), round(p_ue.qy, 4), round(p_ue.qz, 4), round(p_ue.qw, 4)],
            "rt_err": max(
                abs(p_ros.x - p_back.x),
                abs(p_ros.y - p_back.y),
                abs(p_ros.z - p_back.z),
                m_err,
            ),
        })
    for d in world.defects:
        p_ros = PoseROS.from_xyz_rpy(d.x, d.y, d.z)
        p_ue = ros_to_ue_pose(p_ros)
        p_back = ue_to_ros_pose(p_ue)
        rows.append({
            "kind": "defect",
            "id": d.defect_key,
            "ros_m": [round(d.x, 3), round(d.y, 3), round(d.z, 3)],
            "ros_rpy_deg": [0.0, 0.0, 0.0],
            "ue_cm": [round(p_ue.x, 1), round(p_ue.y, 1), round(p_ue.z, 1)],
            "ue_rot_deg": [0.0, 0.0, 0.0],
            "ue_quat": [0.0, 0.0, 0.0, 1.0],
            "rt_err": max(abs(d.x - p_back.x), abs(d.y - p_back.y), abs(d.z - p_back.z)),
        })
    return rows


def build_viewer_payload(world: Optional[TwinWorld] = None, num_beams: int = 48) -> Dict[str, Any]:
    """Run deterministic mission simulation & package all geometry for the HTML viewer."""
    w = world or TwinWorld.load()
    mission = PatrolFollower(w).run_mission(num_beams=num_beams)
    audit_rows = _compute_coord_audit_rows(w)
    max_rt_err = max((r["rt_err"] for r in audit_rows), default=0.0)
    dry_run = run_dry_run(w, num_beams=24)
    # Keep HTML lightweight while preserving every obstacle, pier, beacon, defect, and LiDAR ray
    sample_telemetry = {
        "schema_version": dry_run["schema_version"],
        "bridge": dry_run["bridge"],
        "coord_frame_meta": dry_run["coord_frame_meta"],
        "/odom": dry_run["/odom"],
        "/robot_status": dry_run["/robot_status"],
        "/twin/geofence": dry_run["/twin/geofence"],
        "/scan_summary": {
            "frame_id": dry_run["/scan"]["header"]["frame_id"],
            "beams": len(dry_run["/scan"]["ranges"]),
            "sample_ranges_m": dry_run["/scan"]["ranges"][:8],
        },
    }
    return {
        "world_name": w.world_name,
        "source_path": w.source_path or "builtin_fallback",
        "disclaimer": w.disclaimer,
        "room": {
            "width_m": w.room_width_m,
            "height_m": w.room_height_m,
            "wall_thickness_m": w.wall_thickness_m,
        },
        "boxes": [b.to_dict() for b in w.boxes],
        "cylinders": [c.to_dict() for c in w.cylinders],
        "floor_lines": [
            {
                "name": fl.name,
                "x_start": fl.x_start,
                "x_end": fl.x_end,
                "y": fl.y,
                "width": fl.width,
                "color_rgb": list(fl.color_rgb),
            }
            for fl in w.floor_lines
        ],
        "waypoints": [
            {
                "name": wp.name,
                "x": wp.x,
                "y": wp.y,
                "yaw_rad": wp.yaw_rad,
                "expected_target": wp.expected_target,
                "ue_cm": [round(v, 1) for v in ros_to_ue_point(wp.x, wp.y, 0.0)],
            }
            for wp in w.waypoints
        ],
        "geofence_zones": [z.to_dict() for z in w.geofence_zones],
        "defects": [d.to_dict() for d in w.defects],
        "mission": {
            "completed": mission["completed"],
            "sample_count": mission["sample_count"],
            "visited_beacons": mission["visited_beacons"],
            "total_distance_m": mission["total_distance_m"],
            "sim_elapsed_sec": mission["sim_elapsed_sec"],
            "home_error_m": mission["home_error_m"],
            "min_clearance_m": mission["min_clearance_m"],
            "collisions": mission["collisions"],
            "geofence_alerts": mission["geofence_alerts"],
            "final_battery_percent": mission["final_battery_percent"],
            "samples": mission["samples"],
        },
        "coord_audit_rows": audit_rows,
        "max_round_trip_error": max_rt_err,
        "sample_telemetry": sample_telemetry,
    }


def render_html_string(world: Optional[TwinWorld] = None, num_beams: int = 48) -> str:
    """Render the self-contained zero-CDN offline HTML + inline isometric SVG document."""
    payload = build_viewer_payload(world, num_beams=num_beams)
    data_json = _safe_json_for_script(payload)
    m = payload["mission"]
    title_esc = html.escape(f"UE5 <-> ROS 2 Digital Twin · {payload['world_name']}")
    disclaimer_esc = html.escape(payload["disclaimer"])
    source_esc = html.escape(str(payload["source_path"]))
    rt_err_str = f"{payload['max_round_trip_error']:.2e}"
    gf_label = "CLEAN (0 Alerts)" if m["geofence_alerts"] == 0 else f"{m['geofence_alerts']} ALERTS"

    return f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>{title_esc}</title>
<style>
  :root {{
    --bg: #070d19;
    --panel: #0e1729;
    --panel-2: #132038;
    --border: #243552;
    --text: #e2e8f0;
    --muted: #94a3b8;
    --cyan: #22d3ee;
    --sky: #38bdf8;
    --emerald: #10b981;
    --amber: #f59e0b;
    --rose: #f43f5e;
    --violet: #a78bfa;
  }}
  * {{ box-sizing: border-box; }}
  body {{
    margin: 0;
    background: var(--bg);
    color: var(--text);
    font-family: ui-sans-serif, system-ui, -apple-system, "Segoe UI", Roboto, sans-serif;
    line-height: 1.45;
  }}
  header {{
    display: flex;
    flex-wrap: wrap;
    justify-content: space-between;
    align-items: center;
    gap: 12px;
    padding: 14px 22px;
    background: linear-gradient(90deg, #0a1426, #10203a);
    border-bottom: 1px solid var(--border);
  }}
  .brand h1 {{ margin: 0; font-size: 18px; color: #f8fafc; letter-spacing: .2px; }}
  .brand p {{ margin: 2px 0 0; font-size: 12px; color: var(--muted); }}
  .badge-warn {{
    background: #451a03;
    border: 1px solid var(--amber);
    color: #fde68a;
    padding: 4px 10px;
    border-radius: 999px;
    font-size: 11px;
    font-weight: 600;
  }}
  main {{ max-width: 1500px; margin: 0 auto; padding: 16px 20px 32px; }}
  .disclaimer {{
    margin-bottom: 14px;
    padding: 9px 13px;
    border-left: 4px solid var(--amber);
    background: #1c1917;
    color: #fde68a;
    border-radius: 6px;
    font-size: 12px;
  }}
  .kpis {{
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(175px, 1fr));
    gap: 10px;
    margin-bottom: 14px;
  }}
  .kpi {{
    background: var(--panel);
    border: 1px solid var(--border);
    border-top: 3px solid var(--cyan);
    border-radius: 8px;
    padding: 10px 13px;
  }}
  .kpi .lbl {{ font-size: 11px; color: var(--muted); text-transform: uppercase; letter-spacing: .4px; }}
  .kpi .val {{ font-size: 20px; font-weight: 700; margin-top: 3px; color: #f8fafc; }}
  .kpi .sub {{ font-size: 11px; color: var(--muted); margin-top: 2px; }}
  .grid-main {{
    display: grid;
    grid-template-columns: 1.55fr 1fr;
    gap: 14px;
    margin-bottom: 14px;
  }}
  .grid-2 {{
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 14px;
    margin-bottom: 14px;
  }}
  @media (max-width: 1100px) {{
    .grid-main, .grid-2 {{ grid-template-columns: 1fr; }}
  }}
  .card {{
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 14px;
  }}
  .card-head {{
    display: flex;
    flex-wrap: wrap;
    justify-content: space-between;
    align-items: center;
    gap: 8px;
    margin-bottom: 10px;
  }}
  .card-head h2 {{ margin: 0; font-size: 14px; color: #f8fafc; }}
  .controls {{ display: flex; flex-wrap: wrap; gap: 6px; align-items: center; font-size: 12px; }}
  button {{
    background: var(--panel-2);
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 5px 10px;
    font-size: 12px;
    cursor: pointer;
  }}
  button:hover {{ border-color: var(--cyan); color: #fff; }}
  button.active {{ background: #0c4a6e; border-color: var(--sky); color: #fff; font-weight: 600; }}
  label.tog {{
    display: inline-flex;
    align-items: center;
    gap: 4px;
    background: var(--panel-2);
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 3px 8px;
    font-size: 11px;
    cursor: pointer;
  }}
  svg#twin-svg {{
    width: 100%;
    height: 490px;
    display: block;
    background: radial-gradient(circle at 42% 38%, #10203a, #060b14);
    border: 1px solid var(--border);
    border-radius: 8px;
  }}
  .scrubber {{
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: 10px;
    margin-top: 10px;
    padding: 8px 10px;
    background: var(--panel-2);
    border-radius: 6px;
    font-size: 12px;
  }}
  .scrubber input[type=range] {{ flex: 1; min-width: 180px; accent-color: var(--cyan); }}
  .mono {{ font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; font-size: 11px; }}
  .legend {{ display: flex; flex-wrap: wrap; gap: 10px; margin-top: 8px; font-size: 11px; color: var(--muted); }}
  .dot {{ display: inline-block; width: 9px; height: 9px; border-radius: 50%; margin-right: 4px; vertical-align: middle; }}
  .conv-grid {{ display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; margin-bottom: 10px; }}
  .conv-field {{ display: flex; flex-direction: column; gap: 3px; font-size: 11px; color: var(--muted); }}
  .conv-field input {{
    background: var(--bg);
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 5px;
    padding: 5px 7px;
    font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
    font-size: 12px;
  }}
  .conv-out {{
    background: #081020;
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 9px 11px;
    margin-bottom: 10px;
  }}
  table {{ width: 100%; border-collapse: collapse; font-size: 11.5px; }}
  th, td {{
    padding: 6px 8px;
    border-bottom: 1px solid #1e293b;
    text-align: left;
    vertical-align: top;
  }}
  th {{ color: var(--sky); font-weight: 600; background: #0b1426; position: sticky; top: 0; }}
  .table-wrap {{ max-height: 280px; overflow: auto; border: 1px solid var(--border); border-radius: 6px; }}
  .pill {{
    display: inline-block;
    padding: 1px 6px;
    border-radius: 999px;
    font-size: 10px;
    font-weight: 600;
  }}
  .pill-crit {{ background: #4c0519; color: #fda4af; border: 1px solid #f43f5e; }}
  .pill-mod {{ background: #451a03; color: #fde68a; border: 1px solid #f59e0b; }}
  .pill-low {{ background: #0c4a6e; color: #bae6fd; border: 1px solid #38bdf8; }}
  .detail-box {{
    margin-top: 10px;
    padding: 10px;
    border-radius: 6px;
    background: #081020;
    border: 1px solid var(--border);
    font-size: 12px;
  }}
  pre {{
    margin: 0;
    background: #070d18;
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 10px;
    max-height: 260px;
    overflow: auto;
    color: #cbd5e1;
  }}
</style>
</head>
<body>
<header>
  <div class="brand">
    <h1>Patrol Digital Twin · Offline Isometric Viewer (Zero-CDN)</h1>
    <p>UE5 (cm, LH, Z-up) &harr; ROS 2 REP-103 (m, RH, Z-up ENU) &middot; Scene source: <span class="mono">{source_esc}</span></p>
  </div>
  <span class="badge-warn">Synthetic Educational Demo &middot; No UE5 Editor Required</span>
</header>

<main>
  <div class="disclaimer"><strong>Disclaimer:</strong> {disclaimer_esc}</div>

  <section class="kpis">
    <div class="kpi"><div class="lbl">Waypoints &amp; Beacons</div><div class="val">{len(payload['waypoints'])} / {len(m['visited_beacons'])}</div><div class="sub">Visited: {html.escape(', '.join(m['visited_beacons']))}</div></div>
    <div class="kpi" style="border-top-color:var(--sky)"><div class="lbl">Trajectory Distance</div><div class="val">{m['total_distance_m']:.2f} m</div><div class="sub">{m['sim_elapsed_sec']:.1f}s &middot; Battery {m['final_battery_percent']:.1f}%</div></div>
    <div class="kpi" style="border-top-color:var(--emerald)"><div class="lbl">Safety &amp; Clearance</div><div class="val">{m['min_clearance_m']:.3f} m</div><div class="sub">Collisions: {m['collisions']} &middot; Home err: {m['home_error_m']:.3f} m</div></div>
    <div class="kpi" style="border-top-color:var(--emerald)"><div class="lbl">Geo-Fence Audit</div><div class="val">{html.escape(gf_label)}</div><div class="sub">{len(payload['geofence_zones'])} configured zones</div></div>
    <div class="kpi" style="border-top-color:var(--rose)"><div class="lbl">Defect Overlays</div><div class="val">{len(payload['defects'])}</div><div class="sub">crack / spalling / corrosion / rebar</div></div>
    <div class="kpi" style="border-top-color:var(--violet)"><div class="lbl">Coord Round-Trip Err</div><div class="val">{rt_err_str}</div><div class="sub">SE(3) &amp; pose max |&Delta;|</div></div>
  </section>

  <section class="grid-main">
    <div class="card">
      <div class="card-head">
        <h2>Digital Twin Viewport (Inline SVG)</h2>
        <div class="controls">
          <button id="btn-iso" class="active" type="button">Isometric 3D</button>
          <button id="btn-top" type="button">Top-Down 2D</button>
          <label class="tog"><input type="checkbox" id="chk-walls" checked>Walls</label>
          <label class="tog"><input type="checkbox" id="chk-piers" checked>Piers</label>
          <label class="tog"><input type="checkbox" id="chk-fence" checked>Geo-Fence</label>
          <label class="tog"><input type="checkbox" id="chk-traj" checked>Trajectory</label>
          <label class="tog"><input type="checkbox" id="chk-lidar" checked>LiDAR Rays</label>
          <label class="tog"><input type="checkbox" id="chk-defects" checked>Defects</label>
        </div>
      </div>
      <svg id="twin-svg" viewBox="0 0 980 560" role="img" aria-label="Patrol office and bridge pier digital twin scene"></svg>
      <div class="scrubber">
        <button id="btn-play" type="button">Play</button>
        <input id="step-slider" type="range" min="0" max="{max(0, len(m['samples']) - 1)}" value="0">
        <span id="step-readout" class="mono">t=0.00s | wp=0 | ROS(-3.50,-2.50) | UE(-350,250)</span>
      </div>
      <div class="legend">
        <span><i class="dot" style="background:#38bdf8"></i>Patrol Trajectory / Robot</span>
        <span><i class="dot" style="background:#22d3ee"></i>2D LiDAR Rays</span>
        <span><i class="dot" style="background:#10b981"></i>Allowed Geo-Fence</span>
        <span><i class="dot" style="background:#f59e0b"></i>Restricted Buffer / Spalling / Corrosion</span>
        <span><i class="dot" style="background:#f43f5e"></i>Crack / Rebar Exposed</span>
      </div>
    </div>

    <div class="card">
      <div class="card-head">
        <h2>Live Coordinate Converter (ROS 2 &harr; UE5)</h2>
        <div class="controls">
          <button id="btn-dir-ros" class="active" type="button">ROS &rarr; UE5</button>
          <button id="btn-dir-ue" type="button">UE5 &rarr; ROS</button>
        </div>
      </div>
      <div class="conv-grid">
        <div class="conv-field"><label for="in-x" id="lbl-x">X (m)</label><input id="in-x" type="number" step="0.1" value="-3.5"></div>
        <div class="conv-field"><label for="in-y" id="lbl-y">Y (m, +Left)</label><input id="in-y" type="number" step="0.1" value="-2.5"></div>
        <div class="conv-field"><label for="in-z" id="lbl-z">Z (m, +Up)</label><input id="in-z" type="number" step="0.1" value="0.0"></div>
        <div class="conv-field"><label for="in-r">Roll (deg)</label><input id="in-r" type="number" step="1" value="0"></div>
        <div class="conv-field"><label for="in-p">Pitch (deg)</label><input id="in-p" type="number" step="1" value="10"></div>
        <div class="conv-field"><label for="in-yaw">Yaw (deg)</label><input id="in-yaw" type="number" step="5" value="90"></div>
      </div>
      <div id="conv-output" class="conv-out mono"></div>
      <div class="detail-box" id="defect-detail">
        <strong>Selected Defect Pin:</strong> Click any defect pin inside the SVG viewport to inspect ROS/UE5 coordinates and SCD2 metrics.
      </div>
      <h2 style="font-size:13px;margin:12px 0 6px;color:#f8fafc;">Waypoint &amp; Defect Conversion Table</h2>
      <div class="table-wrap" style="max-height:190px">
        <table>
          <thead><tr><th>ID</th><th>ROS 2 (m, RH)</th><th>UE5 (cm, LH)</th><th>Rot (deg)</th></tr></thead>
          <tbody id="coord-tbody"></tbody>
        </table>
      </div>
    </div>
  </section>

  <section class="grid-2">
    <div class="card">
      <div class="card-head"><h2>Defect Findings Register (civil-twin-inspector Schema)</h2></div>
      <div class="table-wrap">
        <table>
          <thead><tr><th>Key</th><th>Asset</th><th>Type</th><th>State</th><th>Width / Len (mm)</th><th>UE5 (cm)</th></tr></thead>
          <tbody id="defect-tbody"></tbody>
        </table>
      </div>
    </div>
    <div class="card">
      <div class="card-head"><h2>Mock rclUE/Colosseum Telemetry Packet Sample</h2></div>
      <pre id="telemetry-pre" class="mono"></pre>
    </div>
  </section>
</main>

<script>
const TWIN = {data_json};

const DEFECT_COLORS = {{
  crack: "#f43f5e",
  rebar_exposed: "#fb7185",
  spalling: "#f59e0b",
  corrosion: "#eab308",
  seepage: "#38bdf8"
}};

let viewMode = "iso";
let stepIdx = 0;
let playTimer = null;
let convDir = "ros";

const svgEl = document.getElementById("twin-svg");
const SVG_TAG = (tag, attrs) => {{
  const el = document.createElementNS(svgEl.namespaceURI, tag);
  for (const [k, v] of Object.entries(attrs || {{}})) el.setAttribute(k, String(v));
  return el;
}};

function project(x, y, z) {{
  if (viewMode === "top") {{
    const s = 56;
    return [410 + x * s, 280 - y * s];
  }}
  // Isometric 3D projection: center around x=2.2, y=0
  const cx = x - 2.0;
  const cy = y;
  const sx = 465 + (cx * 0.866 - cy * 0.72) * 52;
  const sy = 315 + (cx * 0.42 + cy * 0.50) * 44 - z * 58;
  return [sx, sy];
}}

function ptsStr(pts) {{
  return pts.map(p => p[0].toFixed(1) + "," + p[1].toFixed(1)).join(" ");
}}

function rgbCss(rgb, alpha) {{
  if (alpha === undefined) return "rgb(" + rgb[0] + "," + rgb[1] + "," + rgb[2] + ")";
  return "rgba(" + rgb[0] + "," + rgb[1] + "," + rgb[2] + "," + alpha + ")";
}}

function shadeRgb(rgb, factor) {{
  return [
    Math.max(0, Math.min(255, Math.round(rgb[0] * factor))),
    Math.max(0, Math.min(255, Math.round(rgb[1] * factor))),
    Math.max(0, Math.min(255, Math.round(rgb[2] * factor)))
  ];
}}

function drawBox(parent, b) {{
  const x0 = b.cx - b.sx / 2, x1 = b.cx + b.sx / 2;
  const y0 = b.cy - b.sy / 2, y1 = b.cy + b.sy / 2;
  const z0 = b.cz - b.sz / 2, z1 = b.cz + b.sz / 2;
  if (viewMode === "top") {{
    const p = [project(x0, y0, z1), project(x1, y0, z1), project(x1, y1, z1), project(x0, y1, z1)];
    parent.appendChild(SVG_TAG("polygon", {{
      points: ptsStr(p),
      fill: rgbCss(b.color_rgb, b.name === "bridge_deck_slab" ? 0.35 : 0.82),
      stroke: "#0f172a",
      "stroke-width": 1
    }}));
    return;
  }}
  const top = [project(x0,y0,z1), project(x1,y0,z1), project(x1,y1,z1), project(x0,y1,z1)];
  const faceS = [project(x0,y0,z0), project(x1,y0,z0), project(x1,y0,z1), project(x0,y0,z1)];
  const faceW = [project(x0,y0,z0), project(x0,y1,z0), project(x0,y1,z1), project(x0,y0,z1)];
  const faceE = [project(x1,y0,z0), project(x1,y1,z0), project(x1,y1,z1), project(x1,y0,z1)];
  const faceN = [project(x0,y1,z0), project(x1,y1,z0), project(x1,y1,z1), project(x0,y1,z1)];
  const alpha = b.name === "bridge_deck_slab" ? 0.48 : 0.90;
  parent.appendChild(SVG_TAG("polygon", {{ points: ptsStr(faceW), fill: rgbCss(shadeRgb(b.color_rgb, 0.72), alpha), stroke: "#1e293b", "stroke-width": 0.7 }}));
  parent.appendChild(SVG_TAG("polygon", {{ points: ptsStr(faceN), fill: rgbCss(shadeRgb(b.color_rgb, 0.65), alpha), stroke: "#1e293b", "stroke-width": 0.7 }}));
  parent.appendChild(SVG_TAG("polygon", {{ points: ptsStr(faceS), fill: rgbCss(shadeRgb(b.color_rgb, 0.80), alpha), stroke: "#1e293b", "stroke-width": 0.7 }}));
  parent.appendChild(SVG_TAG("polygon", {{ points: ptsStr(faceE), fill: rgbCss(shadeRgb(b.color_rgb, 0.86), alpha), stroke: "#1e293b", "stroke-width": 0.7 }}));
  parent.appendChild(SVG_TAG("polygon", {{ points: ptsStr(top), fill: rgbCss(shadeRgb(b.color_rgb, 1.06), alpha), stroke: "#334155", "stroke-width": 0.8 }}));
}}

function drawCylinder(parent, c) {{
  const z0 = c.cz - c.height / 2, z1 = c.cz + c.height / 2;
  const segs = 18;
  if (viewMode === "top") {{
    const p = project(c.cx, c.cy, z1);
    parent.appendChild(SVG_TAG("circle", {{
      cx: p[0].toFixed(1), cy: p[1].toFixed(1), r: (c.radius * 56).toFixed(1),
      fill: rgbCss(c.color_rgb, 0.92), stroke: "#e2e8f0", "stroke-width": 1
    }}));
  }} else {{
    const bot = [], top = [];
    for (let i = 0; i < segs; i++) {{
      const a = (i / segs) * Math.PI * 2;
      const px = c.cx + c.radius * Math.cos(a);
      const py = c.cy + c.radius * Math.sin(a);
      bot.push(project(px, py, z0));
      top.push(project(px, py, z1));
    }}
    const minBx = Math.min(...bot.map(p => p[0])), maxBx = Math.max(...bot.map(p => p[0]));
    const leftBot = bot.reduce((a, b) => (b[0] < a[0] ? b : a));
    const rightBot = bot.reduce((a, b) => (b[0] > a[0] ? b : a));
    const leftTop = top.reduce((a, b) => (b[0] < a[0] ? b : a));
    const rightTop = top.reduce((a, b) => (b[0] > a[0] ? b : a));
    const hull = [leftTop, leftBot, ...bot.filter(p => p[0] > minBx && p[0] < maxBx && p[1] >= Math.min(leftBot[1], rightBot[1]) - 6), rightBot, rightTop];
    parent.appendChild(SVG_TAG("polygon", {{
      points: ptsStr(hull), fill: rgbCss(shadeRgb(c.color_rgb, 0.80), 0.94), stroke: "#0f172a", "stroke-width": 0.6
    }}));
    parent.appendChild(SVG_TAG("polygon", {{
      points: ptsStr(top), fill: rgbCss(shadeRgb(c.color_rgb, 1.08), 0.96), stroke: "#f8fafc", "stroke-width": 0.7
    }}));
  }}
  if (c.kind === "bridge_pier" || c.kind === "beacon") {{
    const lp = project(c.cx, c.cy, z1 + 0.16);
    const txt = SVG_TAG("text", {{
      x: lp[0].toFixed(1), y: lp[1].toFixed(1),
      fill: "#f8fafc", "font-size": 10, "font-weight": 600, "text-anchor": "middle"
    }});
    txt.textContent = c.label || c.name;
    parent.appendChild(txt);
  }}
}}

function showDefectDetail(d) {{
  const box = document.getElementById("defect-detail");
  box.innerHTML = "";
  const title = document.createElement("div");
  title.innerHTML = "<strong></strong>";
  title.firstChild.textContent = d.defect_key + " (" + d.defect_type + " / " + d.state + ")";
  const meta = document.createElement("div");
  meta.className = "mono";
  meta.style.marginTop = "4px";
  meta.textContent =
    "Asset=" + d.asset_id +
    " | Tier=" + d.severity_tier +
    " | W=" + d.max_width_mm + "mm L=" + d.length_mm + "mm" +
    " | ROS(" + d.pos_ros_m.join(",") + ")m" +
    " | UE5(" + d.pos_ue_cm.join(",") + ")cm";
  const note = document.createElement("div");
  note.style.marginTop = "4px";
  note.style.color = "#cbd5e1";
  note.textContent = d.notes;
  box.appendChild(title);
  box.appendChild(meta);
  box.appendChild(note);
}}

function renderScene() {{
  while (svgEl.firstChild) svgEl.removeChild(svgEl.firstChild);

  const gGrid = SVG_TAG("g", {{}});
  const rw = TWIN.room.width_m / 2, rh = TWIN.room.height_m / 2;
  // Office floor slab
  gGrid.appendChild(SVG_TAG("polygon", {{
    points: ptsStr([project(-rw,-rh,0), project(rw,-rh,0), project(rw,rh,0), project(-rw,rh,0)]),
    fill: "#0f1e36", stroke: "#334155", "stroke-width": 1.2
  }}));
  // Subtle 1m grid
  for (let gx = -4; gx <= 4; gx++) {{
    const a = project(gx, -rh, 0), b = project(gx, rh, 0);
    gGrid.appendChild(SVG_TAG("line", {{ x1: a[0], y1: a[1], x2: b[0], y2: b[1], stroke: "#1b2d48", "stroke-width": 0.7 }}));
  }}
  for (let gy = -3; gy <= 3; gy++) {{
    const a = project(-rw, gy, 0), b = project(rw, gy, 0);
    gGrid.appendChild(SVG_TAG("line", {{ x1: a[0], y1: a[1], x2: b[0], y2: b[1], stroke: "#1b2d48", "stroke-width": 0.7 }}));
  }}
  // Floor guide stripe
  for (const fl of TWIN.floor_lines) {{
    const a = project(fl.x_start, fl.y, 0.01), b = project(fl.x_end, fl.y, 0.01);
    gGrid.appendChild(SVG_TAG("line", {{ x1: a[0], y1: a[1], x2: b[0], y2: b[1], stroke: "#94a3b8", "stroke-width": 3, "stroke-dasharray": "6,4" }}));
  }}
  // Origin axes (ROS 2 +X red, +Y green, +Z blue)
  const o = project(0, 0, 0), axX = project(1.1, 0, 0), axY = project(0, 1.1, 0), axZ = project(0, 0, 1.1);
  gGrid.appendChild(SVG_TAG("line", {{ x1: o[0], y1: o[1], x2: axX[0], y2: axX[1], stroke: "#ef4444", "stroke-width": 2 }}));
  gGrid.appendChild(SVG_TAG("line", {{ x1: o[0], y1: o[1], x2: axY[0], y2: axY[1], stroke: "#22c55e", "stroke-width": 2 }}));
  gGrid.appendChild(SVG_TAG("line", {{ x1: o[0], y1: o[1], x2: axZ[0], y2: axZ[1], stroke: "#3b82f6", "stroke-width": 2 }}));
  svgEl.appendChild(gGrid);

  if (document.getElementById("chk-fence").checked) {{
    const gFence = SVG_TAG("g", {{}});
    for (const z of TWIN.geofence_zones) {{
      const pts = z.polygon.map(p => project(p[0], p[1], 0.02));
      gFence.appendChild(SVG_TAG("polygon", {{
        points: ptsStr(pts),
        fill: z.allow_entry ? "rgba(16,185,129,0.06)" : "rgba(245,158,11,0.22)",
        stroke: z.allow_entry ? "#10b981" : "#f59e0b",
        "stroke-width": z.allow_entry ? 1.3 : 1.8,
        "stroke-dasharray": z.allow_entry ? "6,4" : "3,2"
      }}));
    }}
    svgEl.appendChild(gFence);
  }}

  if (document.getElementById("chk-traj").checked && TWIN.mission.samples.length > 1) {{
    const gTraj = SVG_TAG("g", {{}});
    const pts = TWIN.mission.samples.map(s => project(s.x, s.y, 0.06));
    gTraj.appendChild(SVG_TAG("polyline", {{
      points: ptsStr(pts), fill: "none", stroke: "#38bdf8", "stroke-width": 2.1, "stroke-opacity": 0.85
    }}));
    for (const wp of TWIN.waypoints) {{
      const p = project(wp.x, wp.y, 0.08);
      gTraj.appendChild(SVG_TAG("circle", {{ cx: p[0], cy: p[1], r: 3.6, fill: "#e0f2fe", stroke: "#0284c7", "stroke-width": 1.2 }}));
    }}
    svgEl.appendChild(gTraj);
  }}

  const sample = TWIN.mission.samples[stepIdx] || TWIN.mission.samples[0];
  if (document.getElementById("chk-lidar").checked && sample) {{
    const gLidar = SVG_TAG("g", {{}});
    const orig = project(sample.x, sample.y, 0.15);
    for (const hit of sample.lidar_hits_xy) {{
      const hp = project(hit[0], hit[1], 0.15);
      gLidar.appendChild(SVG_TAG("line", {{
        x1: orig[0], y1: orig[1], x2: hp[0], y2: hp[1],
        stroke: "#22d3ee", "stroke-width": 0.7, "stroke-opacity": 0.40
      }}));
      gLidar.appendChild(SVG_TAG("circle", {{ cx: hp[0], cy: hp[1], r: 1.5, fill: "#67e8f9", opacity: 0.75 }}));
    }}
    svgEl.appendChild(gLidar);
  }}

  const showWalls = document.getElementById("chk-walls").checked;
  const showPiers = document.getElementById("chk-piers").checked;

  // Depth-sorted solids (back-to-front in isometric view)
  const items = [];
  if (showWalls) {{
    for (const b of TWIN.boxes) {{
      if (b.name === "bridge_deck_slab" && !showPiers) continue;
      items.push({{ depth: b.cx * 0.42 + b.cy * 0.50 + b.cz * 0.6, kind: "box", obj: b }});
    }}
  }}
  for (const c of TWIN.cylinders) {{
    if (c.kind === "bridge_pier" && !showPiers) continue;
    items.push({{ depth: c.cx * 0.42 + c.cy * 0.50 + c.cz * 0.15, kind: "cyl", obj: c }});
  }}
  items.sort((a, b) => a.depth - b.depth);
  const gSolids = SVG_TAG("g", {{}});
  for (const it of items) {{
    if (it.kind === "box") drawBox(gSolids, it.obj);
    else drawCylinder(gSolids, it.obj);
  }}
  svgEl.appendChild(gSolids);

  // Active robot marker
  if (sample) {{
    const rp = project(sample.x, sample.y, 0.12);
    const nose = project(sample.x + Math.cos(sample.yaw) * 0.38, sample.y + Math.sin(sample.yaw) * 0.38, 0.12);
    const gBot = SVG_TAG("g", {{}});
    gBot.appendChild(SVG_TAG("circle", {{ cx: rp[0], cy: rp[1], r: 8, fill: "#0284c7", stroke: "#e0f2fe", "stroke-width": 2 }}));
    gBot.appendChild(SVG_TAG("line", {{ x1: rp[0], y1: rp[1], x2: nose[0], y2: nose[1], stroke: "#fde047", "stroke-width": 2.4 }}));
    svgEl.appendChild(gBot);
    document.getElementById("step-readout").textContent =
      "t=" + sample.t.toFixed(2) + "s | wp=" + sample.wp_idx +
      " | bat=" + sample.battery_pct.toFixed(1) + "%" +
      " | ROS(" + sample.x.toFixed(2) + "," + sample.y.toFixed(2) + ")" +
      " | UE(" + sample.ue_cm[0].toFixed(0) + "," + sample.ue_cm[1].toFixed(0) + ")";
  }}

  // Defect pins (drawn on top & interactive)
  if (document.getElementById("chk-defects").checked) {{
    const gDef = SVG_TAG("g", {{}});
    for (const d of TWIN.defects) {{
      const p = project(d.x, d.y, d.z);
      const col = DEFECT_COLORS[d.defect_type] || "#f43f5e";
      const pin = SVG_TAG("g", {{ style: "cursor:pointer" }});
      pin.appendChild(SVG_TAG("circle", {{ cx: p[0], cy: p[1], r: 7.5, fill: col, fill_opacity: 0.28, stroke: col, "stroke-width": 1.8 }}));
      pin.appendChild(SVG_TAG("circle", {{ cx: p[0], cy: p[1], r: 3.1, fill: "#fff" }}));
      const lbl = SVG_TAG("text", {{
        x: p[0] + 10, y: p[1] + 3, fill: col, "font-size": 9.5, "font-weight": 700
      }});
      lbl.textContent = d.defect_key;
      pin.appendChild(lbl);
      pin.addEventListener("click", () => showDefectDetail(d));
      gDef.appendChild(pin);
    }}
    svgEl.appendChild(gDef);
  }}
}}

function eulerRosToQuat(rDeg, pDeg, yDeg) {{
  const r = rDeg * Math.PI / 180 / 2, p = pDeg * Math.PI / 180 / 2, y = yDeg * Math.PI / 180 / 2;
  const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y);
  return [
    sr*cp*cy - cr*sp*sy,
    cr*sp*cy + sr*cp*sy,
    cr*cp*sy - sr*sp*cy,
    cr*cp*cy + sr*sp*sy
  ];
}}

function updateConverter() {{
  const x = parseFloat(document.getElementById("in-x").value || "0");
  const y = parseFloat(document.getElementById("in-y").value || "0");
  const z = parseFloat(document.getElementById("in-z").value || "0");
  const r = parseFloat(document.getElementById("in-r").value || "0");
  const p = parseFloat(document.getElementById("in-p").value || "0");
  const yaw = parseFloat(document.getElementById("in-yaw").value || "0");
  const out = document.getElementById("conv-output");
  if (convDir === "ros") {{
    const qRos = eulerRosToQuat(r, p, yaw);
    const qUe = [-qRos[0], qRos[1], -qRos[2], qRos[3]];
    const ux = x * 100, uy = -y * 100, uz = z * 100;
    out.textContent =
      "UE5 Location (cm, LH): (" + ux.toFixed(2) + ", " + uy.toFixed(2) + ", " + uz.toFixed(2) + ")\\n" +
      "UE5 FRotator (deg)   : (Roll=" + r.toFixed(2) + ", Pitch=" + (-p).toFixed(2) + ", Yaw=" + (-yaw).toFixed(2) + ")\\n" +
      "UE5 FQuat (x,y,z,w)  : (" + qUe.map(v => v.toFixed(5)).join(", ") + ")";
  }} else {{
    const rx = x / 100, ry = -y / 100, rz = z / 100;
    const qRos = eulerRosToQuat(r, -p, -yaw);
    out.textContent =
      "ROS 2 Position (m, RH): (" + rx.toFixed(4) + ", " + ry.toFixed(4) + ", " + rz.toFixed(4) + ")\\n" +
      "ROS 2 RPY (deg)       : (Roll=" + r.toFixed(2) + ", Pitch=" + (-p).toFixed(2) + ", Yaw=" + (-yaw).toFixed(2) + ")\\n" +
      "ROS 2 Quat (x,y,z,w)  : (" + qRos.map(v => v.toFixed(5)).join(", ") + ")";
  }}
}}

function populateTables() {{
  const cBody = document.getElementById("coord-tbody");
  for (const r of TWIN.coord_audit_rows) {{
    const tr = document.createElement("tr");
    const cells = [
      r.id,
      "(" + r.ros_m.join(", ") + ")",
      "(" + r.ue_cm.join(", ") + ")",
      "(" + r.ue_rot_deg.join(", ") + ")"
    ];
    for (const c of cells) {{
      const td = document.createElement("td");
      td.className = "mono";
      td.textContent = c;
      tr.appendChild(td);
    }}
    cBody.appendChild(tr);
  }}

  const dBody = document.getElementById("defect-tbody");
  for (const d of TWIN.defects) {{
    const tr = document.createElement("tr");
    tr.style.cursor = "pointer";
    tr.addEventListener("click", () => showDefectDetail(d));
    const vals = [d.defect_key, d.asset_id, d.defect_type, d.state, d.max_width_mm + " / " + d.length_mm, "(" + d.pos_ue_cm.join(", ") + ")"];
    vals.forEach((v, idx) => {{
      const td = document.createElement("td");
      if (idx === 3) {{
        const span = document.createElement("span");
        span.className = "pill " + (v === "CRITICAL" ? "pill-crit" : (v === "MODERATE" ? "pill-mod" : "pill-low"));
        span.textContent = v;
        td.appendChild(span);
      }} else {{
        td.className = idx === 0 || idx === 5 ? "mono" : "";
        td.textContent = String(v);
      }}
      tr.appendChild(td);
    }});
    dBody.appendChild(tr);
  }}

  document.getElementById("telemetry-pre").textContent = JSON.stringify(TWIN.sample_telemetry, null, 2);
}}

document.getElementById("btn-iso").addEventListener("click", () => {{
  viewMode = "iso";
  document.getElementById("btn-iso").classList.add("active");
  document.getElementById("btn-top").classList.remove("active");
  renderScene();
}});
document.getElementById("btn-top").addEventListener("click", () => {{
  viewMode = "top";
  document.getElementById("btn-top").classList.add("active");
  document.getElementById("btn-iso").classList.remove("active");
  renderScene();
}});
for (const id of ["chk-walls","chk-piers","chk-fence","chk-traj","chk-lidar","chk-defects"]) {{
  document.getElementById(id).addEventListener("change", renderScene);
}}
const slider = document.getElementById("step-slider");
slider.addEventListener("input", () => {{ stepIdx = parseInt(slider.value, 10) || 0; renderScene(); }});
document.getElementById("btn-play").addEventListener("click", (e) => {{
  if (playTimer) {{
    clearInterval(playTimer); playTimer = null; e.target.textContent = "Play"; return;
  }}
  e.target.textContent = "Pause";
  playTimer = setInterval(() => {{
    stepIdx = (stepIdx + 1) % TWIN.mission.samples.length;
    slider.value = String(stepIdx);
    renderScene();
  }}, 140);
}});
document.getElementById("btn-dir-ros").addEventListener("click", () => {{
  convDir = "ros";
  document.getElementById("btn-dir-ros").classList.add("active");
  document.getElementById("btn-dir-ue").classList.remove("active");
  document.getElementById("lbl-x").textContent = "X (m)";
  document.getElementById("lbl-y").textContent = "Y (m, +Left)";
  document.getElementById("lbl-z").textContent = "Z (m, +Up)";
  updateConverter();
}});
document.getElementById("btn-dir-ue").addEventListener("click", () => {{
  convDir = "ue";
  document.getElementById("btn-dir-ue").classList.add("active");
  document.getElementById("btn-dir-ros").classList.remove("active");
  document.getElementById("lbl-x").textContent = "X (cm)";
  document.getElementById("lbl-y").textContent = "Y (cm, +Right)";
  document.getElementById("lbl-z").textContent = "Z (cm, +Up)";
  updateConverter();
}});
for (const id of ["in-x","in-y","in-z","in-r","in-p","in-yaw"]) {{
  document.getElementById(id).addEventListener("input", updateConverter);
}}

populateTables();
updateConverter();
if (TWIN.defects.length) showDefectDetail(TWIN.defects[0]);
renderScene();
</script>
</body>
</html>
"""


def write_html_viewer(
    output_path: str | Path,
    world: Optional[TwinWorld] = None,
    num_beams: int = 48,
) -> Path:
    """Write the offline HTML viewer to disk and return its resolved Path."""
    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    html_text = render_html_string(world=world, num_beams=num_beams)
    out.write_text(html_text, encoding="utf-8")
    return out.resolve()
