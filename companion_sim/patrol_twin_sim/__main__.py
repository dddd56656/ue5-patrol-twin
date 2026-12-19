"""CLI entrypoint for patrol_twin_sim:
  demo | convert | lidar-check | bridge-looptest | render-html
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
from typing import Any, Dict, List, Optional

from .bridge import run_dry_run, tcp_loopback_test, udp_loopback_test
from .coords import (
    PoseROS,
    PoseUE,
    matrix4_max_abs_diff,
    ros_pose_to_matrix4,
    ros_to_ue_euler_deg,
    ros_to_ue_matrix4,
    ros_to_ue_pose,
    ue_pose_to_matrix4,
    ue_to_ros_euler_rad,
    ue_to_ros_matrix4,
    ue_to_ros_pose,
)
from .svg_viewer import write_html_viewer
from .world_twin import PatrolFollower, TwinWorld


def _default_html_output() -> Path:
    return Path(__file__).resolve().parents[1] / "demo_output" / "twin_preview.html"


def _cmd_convert(args: argparse.Namespace) -> int:
    if args.source == "ros":
        r_rad, p_rad, y_rad = (math.radians(args.roll), math.radians(args.pitch), math.radians(args.yaw))
        p_ros = PoseROS.from_xyz_rpy(args.x, args.y, args.z, r_rad, p_rad, y_rad)
        p_ue = ros_to_ue_pose(p_ros)
        rt = ue_to_ros_pose(p_ue)
        m_ros = ros_pose_to_matrix4(p_ros)
        m_rt = ue_to_ros_matrix4(ros_to_ue_matrix4(m_ros))
        result: Dict[str, Any] = {
            "direction": "ros_to_ue5",
            "input_ros": p_ros.to_dict(),
            "output_ue5": p_ue.to_dict(),
            "output_ue5_rotator_deg": dict(zip(("roll", "pitch", "yaw"), ros_to_ue_euler_deg(r_rad, p_rad, y_rad))),
            "round_trip_pose_max_err": max(
                abs(p_ros.x - rt.x), abs(p_ros.y - rt.y), abs(p_ros.z - rt.z),
                abs(p_ros.qx - rt.qx), abs(p_ros.qy - rt.qy), abs(p_ros.qz - rt.qz), abs(p_ros.qw - rt.qw),
            ),
            "round_trip_matrix4_max_err": matrix4_max_abs_diff(m_ros, m_rt),
        }
    else:
        p_ue = PoseUE.from_xyz_rotator(args.x, args.y, args.z, args.roll, args.pitch, args.yaw)
        p_ros = ue_to_ros_pose(p_ue)
        rt = ros_to_ue_pose(p_ros)
        m_ue = ue_pose_to_matrix4(p_ue)
        m_rt = ros_to_ue_matrix4(ue_to_ros_matrix4(m_ue))
        r_rad, p_rad, y_rad = ue_to_ros_euler_rad(args.roll, args.pitch, args.yaw)
        result = {
            "direction": "ue5_to_ros",
            "input_ue5": p_ue.to_dict(),
            "output_ros": p_ros.to_dict(),
            "output_ros_rpy_rad": {"roll": r_rad, "pitch": p_rad, "yaw": y_rad},
            "round_trip_pose_max_err": max(
                abs(p_ue.x - rt.x), abs(p_ue.y - rt.y), abs(p_ue.z - rt.z),
                abs(p_ue.qx - rt.qx), abs(p_ue.qy - rt.qy), abs(p_ue.qz - rt.qz), abs(p_ue.qw - rt.qw),
            ),
            "round_trip_matrix4_max_err": matrix4_max_abs_diff(m_ue, m_rt),
        }

    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0


def _cmd_lidar_check(args: argparse.Namespace) -> int:
    world = TwinWorld.load(args.scene)
    scan_home = world.scan_2d(world.home_pose.x, world.home_pose.y, 0.0, num_beams=args.beams)
    scan_center = world.scan_2d(-3.0, -2.5, 0.0, num_beams=args.beams, use_robot_laser_offset=False)
    scan_3d_pier = world.scan_3d(5.9, 0.0, 0.0, num_azimuth=36, v_angles_deg=(-15.0, 0.0, 15.0, 30.0))

    finite_home = [r for r in scan_home.ranges if math.isfinite(r)]
    payload = {
        "world_name": world.world_name,
        "source_path": world.source_path,
        "scan_2d_home": {
            "beams": len(scan_home.ranges),
            "hits": len(finite_home),
            "min_range_m": round(min(finite_home), 4) if finite_home else None,
            "max_range_m": round(max(finite_home), 4) if finite_home else None,
            "front_sector_min_m": round(scan_home.min_range_in_sector(0.0, 0.45), 4),
            "unique_hits": sorted(h for h in set(scan_home.hit_names) if h),
        },
        "scan_2d_ref": {
            "unique_hits": sorted(h for h in set(scan_center.hit_names) if h),
            "south_wall_dist_m": round(scan_center.min_range_in_sector(-math.pi * 0.5, 0.02), 4),
            "west_wall_dist_m": round(scan_center.min_range_in_sector(-math.pi, 0.02), 4),
        },
        "scan_3d_bridge": scan_3d_pier.to_summary_dict(),
    }
    print(json.dumps(payload, indent=2, ensure_ascii=False))
    return 0


def _cmd_bridge_looptest(args: argparse.Namespace) -> int:
    world = TwinWorld.load(args.scene)
    if args.mode == "dry-run":
        result = run_dry_run(world, num_beams=args.beams)
        print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
        return 0
    if args.mode == "udp":
        result = udp_loopback_test(world)
    elif args.mode == "both":
        tcp_res = tcp_loopback_test(world)
        udp_res = udp_loopback_test(world)
        result = {"ok": bool(tcp_res["ok"] and udp_res["ok"]), "tcp": tcp_res, "udp": udp_res}
    else:
        result = tcp_loopback_test(world)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result.get("ok") else 1


def _cmd_render_html(args: argparse.Namespace) -> int:
    world = TwinWorld.load(args.scene)
    out = write_html_viewer(args.output or _default_html_output(), world=world, num_beams=args.beams)
    print(json.dumps({"ok": True, "output_html": str(out), "size_bytes": out.stat().st_size}, indent=2))
    return 0


def _cmd_demo(args: argparse.Namespace) -> int:
    world = TwinWorld.load(args.scene)
    mission = PatrolFollower(world).run_mission(num_beams=48)
    tcp_res = tcp_loopback_test(world)
    udp_res = udp_loopback_test(world)
    html_path = write_html_viewer(args.output or _default_html_output(), world=world, num_beams=48)

    p_ros = PoseROS.from_xyz_rpy(-3.5, -2.5, 0.0, 0.0, 0.0, math.pi * 0.5)
    p_ue = ros_to_ue_pose(p_ros)
    m_ros = ros_pose_to_matrix4(p_ros)
    m_err = matrix4_max_abs_diff(m_ros, ue_to_ros_matrix4(ros_to_ue_matrix4(m_ros)))

    report = {
        "overall_pass": (
            mission["completed"]
            and mission["all_beacons_visited"]
            and mission["collisions"] == 0
            and mission["geofence_alerts"] == 0
            and m_err < 1e-9
            and tcp_res["ok"]
            and udp_res["ok"]
        ),
        "world_name": world.world_name,
        "scene_source": world.source_path,
        "coord_check": {
            "sample_ros": p_ros.to_dict(),
            "sample_ue5": p_ue.to_dict(),
            "matrix4_round_trip_err": m_err,
        },
        "mission": {
            "completed": mission["completed"],
            "waypoints_total": mission["waypoints_total"],
            "visited_beacons": mission["visited_beacons"],
            "total_distance_m": mission["total_distance_m"],
            "min_clearance_m": mission["min_clearance_m"],
            "collisions": mission["collisions"],
            "geofence_alerts": mission["geofence_alerts"],
            "final_battery_percent": mission["final_battery_percent"],
        },
        "bridge_loopback": {"tcp_ok": tcp_res["ok"], "udp_ok": udp_res["ok"]},
        "defects_count": len(world.defects),
        "html_preview": str(html_path),
        "html_size_bytes": html_path.stat().st_size,
    }
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0 if report["overall_pass"] else 1


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="patrol-twin-sim",
        description="Zero-dependency UE5 <-> ROS 2 digital twin companion simulator.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_demo = sub.add_parser("demo", help="Run full simulation, loopback tests, and render HTML viewer.")
    p_demo.add_argument("--scene", default=None, help="Optional path to scene_layout.json.")
    p_demo.add_argument("--output", default=None, help="Optional output HTML path.")
    p_demo.set_defaults(func=_cmd_demo)

    p_conv = sub.add_parser("convert", help="Convert pose between ROS 2 (m, RH) and UE5 (cm, LH).")
    p_conv.add_argument("--from", dest="source", choices=("ros", "ue5"), default="ros")
    p_conv.add_argument("--x", type=float, default=-3.5)
    p_conv.add_argument("--y", type=float, default=-2.5)
    p_conv.add_argument("--z", type=float, default=0.0)
    p_conv.add_argument("--roll", type=float, default=0.0, help="Roll in degrees.")
    p_conv.add_argument("--pitch", type=float, default=0.0, help="Pitch in degrees.")
    p_conv.add_argument("--yaw", type=float, default=90.0, help="Yaw in degrees.")
    p_conv.set_defaults(func=_cmd_convert)

    p_lidar = sub.add_parser("lidar-check", help="Run 2D/3D raycast LiDAR checks.")
    p_lidar.add_argument("--scene", default=None)
    p_lidar.add_argument("--beams", type=int, default=360)
    p_lidar.set_defaults(func=_cmd_lidar_check)

    p_bridge = sub.add_parser("bridge-looptest", help="Run mock rclUE/Colosseum JSON-lines bridge checks.")
    p_bridge.add_argument("--mode", choices=("dry-run", "tcp", "udp", "both"), default="tcp")
    p_bridge.add_argument("--scene", default=None)
    p_bridge.add_argument("--beams", type=int, default=36)
    p_bridge.set_defaults(func=_cmd_bridge_looptest)

    p_html = sub.add_parser("render-html", help="Render offline zero-CDN isometric HTML viewer.")
    p_html.add_argument("--scene", default=None)
    p_html.add_argument("--output", default=None)
    p_html.add_argument("--beams", type=int, default=48)
    p_html.set_defaults(func=_cmd_render_html)

    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
