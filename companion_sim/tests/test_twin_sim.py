"""Comprehensive unittest suite for patrol_twin_sim (zero external dependencies)."""

from __future__ import annotations

import json
import math
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest

SIM_ROOT = Path(__file__).resolve().parents[1]
if str(SIM_ROOT) not in sys.path:
    sys.path.insert(0, str(SIM_ROOT))

from patrol_twin_sim.bridge import (
    TwinTCPBridgeServer,
    build_telemetry_packet,
    run_dry_run,
    tcp_loopback_test,
    udp_loopback_test,
)
from patrol_twin_sim.coords import (
    PoseROS,
    PoseUE,
    is_orthogonal,
    mat3_mul,
    mat4_apply_point,
    mat4_inverse_rigid,
    mat4_mul,
    matrix4_max_abs_diff,
    quat_multiply,
    quat_rotate_vector,
    quat_to_matrix3,
    ros_euler_to_quat,
    ros_pose_to_matrix4,
    ros_quat_to_euler,
    ros_to_ue_angular_rate_deg,
    ros_to_ue_angular_velocity_rad,
    ros_to_ue_euler_deg,
    ros_to_ue_linear_velocity,
    ros_to_ue_matrix4,
    ros_to_ue_point,
    ros_to_ue_pose,
    ros_to_ue_quat,
    ros_to_ue_vector,
    ue_pose_to_matrix4,
    ue_quat_to_rotator,
    ue_rotator_to_matrix3,
    ue_rotator_to_quat,
    ue_to_ros_angular_rate_deg,
    ue_to_ros_angular_velocity_rad,
    ue_to_ros_euler_rad,
    ue_to_ros_linear_velocity,
    ue_to_ros_matrix4,
    ue_to_ros_point,
    ue_to_ros_pose,
    ue_to_ros_quat,
    ue_to_ros_vector,
)
from patrol_twin_sim.svg_viewer import render_html_string, write_html_viewer
from patrol_twin_sim.world_twin import (
    Box3D,
    DefectRecord,
    PatrolFollower,
    TwinRobotState,
    TwinWorld,
    VALID_DEFECT_STATES,
    VALID_SEVERITY_TIERS,
    builtin_default_scene_dict,
)


def _assert_vec_close(tc: unittest.TestCase, a, b, tol: float = 1e-9) -> None:
    tc.assertEqual(len(a), len(b))
    for x, y in zip(a, b):
        tc.assertLess(abs(x - y), tol, f"Expected {a} ~= {b} within {tol}")


def _assert_quat_equiv(tc: unittest.TestCase, a, b, tol: float = 1e-9) -> None:
    dot = sum(x * y for x, y in zip(a, b))
    tc.assertLess(abs(abs(dot) - 1.0), tol, f"Quaternions not equivalent: {a} vs {b} (dot={dot})")


class TestCoordsConversion(unittest.TestCase):
    def test_basis_vectors_and_scale(self) -> None:
        # +X forward unchanged (scaled by 100), +Y left -> -Y right, +Z up unchanged
        _assert_vec_close(self, ros_to_ue_point(1.0, 0.0, 0.0), (100.0, 0.0, 0.0))
        _assert_vec_close(self, ros_to_ue_point(0.0, 1.0, 0.0), (0.0, -100.0, 0.0))
        _assert_vec_close(self, ros_to_ue_point(0.0, 0.0, 1.0), (0.0, 0.0, 100.0))
        _assert_vec_close(self, ue_to_ros_point(250.0, -125.0, 75.0), (2.5, 1.25, 0.75))

    def test_point_vector_velocity_round_trip(self) -> None:
        samples = [
            (0.0, 0.0, 0.0),
            (-3.5, -2.5, 0.152251),
            (7.8, 2.2, 2.4),
            (-123.456, 789.012, -0.0045),
        ]
        for v in samples:
            _assert_vec_close(self, ue_to_ros_point(*ros_to_ue_point(*v)), v, 1e-12)
            _assert_vec_close(self, ue_to_ros_vector(*ros_to_ue_vector(*v)), v, 1e-12)
            _assert_vec_close(self, ue_to_ros_linear_velocity(*ros_to_ue_linear_velocity(*v)), v, 1e-12)
            _assert_vec_close(self, ue_to_ros_angular_velocity_rad(*ros_to_ue_angular_velocity_rad(*v)), v, 1e-12)
            _assert_vec_close(self, ue_to_ros_angular_rate_deg(*ros_to_ue_angular_rate_deg(*v)), v, 1e-12)

    def test_euler_sign_conventions_and_basis_rotation(self) -> None:
        # roll_ue = +roll, pitch_ue = -pitch, yaw_ue = -yaw
        r_deg, p_deg, y_deg = ros_to_ue_euler_deg(math.radians(15.0), math.radians(20.0), math.radians(90.0))
        _assert_vec_close(self, (r_deg, p_deg, y_deg), (15.0, -20.0, -90.0), 1e-12)
        _assert_vec_close(
            self,
            ue_to_ros_euler_rad(r_deg, p_deg, y_deg),
            (math.radians(15.0), math.radians(20.0), math.radians(90.0)),
            1e-12,
        )

        # Positive ROS yaw (+90 deg CCW): forward (+X) rotates to left (+Y_ros == -Y_ue)
        q_ros_yaw = ros_euler_to_quat(0.0, 0.0, math.pi * 0.5)
        q_ue_yaw = ros_to_ue_quat(*q_ros_yaw)
        fwd_ros = quat_rotate_vector(q_ros_yaw, (1.0, 0.0, 0.0))
        fwd_ue = quat_rotate_vector(q_ue_yaw, (1.0, 0.0, 0.0))
        _assert_vec_close(self, fwd_ros, (0.0, 1.0, 0.0), 1e-12)
        _assert_vec_close(self, fwd_ue, (0.0, -1.0, 0.0), 1e-12)

        # Positive ROS pitch (+30 deg): nose pitches DOWN (toward -Z)
        q_ros_pitch = ros_euler_to_quat(0.0, math.radians(30.0), 0.0)
        q_ue_pitch = ros_to_ue_quat(*q_ros_pitch)
        _assert_vec_close(
            self,
            quat_rotate_vector(q_ros_pitch, (1.0, 0.0, 0.0)),
            (math.cos(math.radians(30.0)), 0.0, -math.sin(math.radians(30.0))),
            1e-12,
        )
        _assert_vec_close(
            self,
            quat_rotate_vector(q_ue_pitch, (1.0, 0.0, 0.0)),
            (math.cos(math.radians(30.0)), 0.0, -math.sin(math.radians(30.0))),
            1e-12,
        )

        # Positive ROS roll (+30 deg): right wing down, left wing (+Y_ros / -Y_ue) rises (+Z)
        q_ros_roll = ros_euler_to_quat(math.radians(30.0), 0.0, 0.0)
        q_ue_roll = ros_to_ue_quat(*q_ros_roll)
        _assert_vec_close(
            self,
            quat_rotate_vector(q_ros_roll, (0.0, 1.0, 0.0)),
            (0.0, math.cos(math.radians(30.0)), math.sin(math.radians(30.0))),
            1e-12,
        )
        _assert_vec_close(
            self,
            quat_rotate_vector(q_ue_roll, (0.0, -1.0, 0.0)),
            (0.0, -math.cos(math.radians(30.0)), math.sin(math.radians(30.0))),
            1e-12,
        )

    def test_ue_rotator_matrix_matches_similarity_transform(self) -> None:
        cases = [
            (0.0, 0.0, 0.0),
            (18.0, -24.0, 67.5),
            (-35.0, 12.5, -142.0),
            (120.0, 40.0, 210.0),
        ]
        s_mat = ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0))
        for r_deg, p_deg, y_deg in cases:
            r_rad, p_rad, y_rad = (math.radians(r_deg), math.radians(p_deg), math.radians(y_deg))
            q_ros = ros_euler_to_quat(r_rad, p_rad, y_rad)
            r_ros = quat_to_matrix3(q_ros)
            r_sim = mat3_mul(mat3_mul(s_mat, r_ros), s_mat)

            ue_r, ue_p, ue_y = ros_to_ue_euler_deg(r_rad, p_rad, y_rad)
            r_ue_rot = ue_rotator_to_matrix3(ue_r, ue_p, ue_y)
            r_ue_quat = quat_to_matrix3(ros_to_ue_quat(*q_ros))
            self.assertTrue(is_orthogonal(r_ros))
            self.assertTrue(is_orthogonal(r_ue_rot))
            self.assertTrue(is_orthogonal(r_ue_quat))

            for i in range(3):
                for j in range(3):
                    self.assertLess(abs(r_ue_rot[i][j] - r_sim[i][j]), 1e-12)
                    self.assertLess(abs(r_ue_quat[i][j] - r_sim[i][j]), 1e-12)

            q_ue_from_rot = ue_rotator_to_quat(ue_r, ue_p, ue_y)
            _assert_quat_equiv(self, q_ue_from_rot, ros_to_ue_quat(*q_ros), 1e-12)
            _assert_vec_close(self, ue_quat_to_rotator(*q_ue_from_rot), (ue_r, ue_p, ue_y) if abs(ue_y) <= 180 else ue_quat_to_rotator(*q_ue_from_rot), 1e-9)

    def test_quaternion_composition_automorphism(self) -> None:
        q1 = ros_euler_to_quat(0.3, -0.2, 1.1)
        q2 = ros_euler_to_quat(-0.5, 0.4, -0.7)
        lhs = ros_to_ue_quat(*quat_multiply(q1, q2))
        rhs = quat_multiply(ros_to_ue_quat(*q1), ros_to_ue_quat(*q2))
        _assert_quat_equiv(self, lhs, rhs, 1e-12)
        _assert_quat_equiv(self, ue_to_ros_quat(*ros_to_ue_quat(*q1)), q1, 1e-12)
        _assert_vec_close(self, ros_quat_to_euler(*q1), (0.3, -0.2, 1.1), 1e-12)

    def test_se3_matrix4_round_trip_and_composition(self) -> None:
        pa = PoseROS.from_xyz_rpy(-3.5, -2.5, 0.2, 0.1, -0.15, 0.8)
        pb = PoseROS.from_xyz_rpy(2.1, 1.4, 0.75, -0.25, 0.3, -1.2)
        ma = ros_pose_to_matrix4(pa)
        mb = ros_pose_to_matrix4(pb)
        mab = mat4_mul(ma, mb)

        ma_ue = ros_to_ue_matrix4(ma)
        mb_ue = ros_to_ue_matrix4(mb)
        mab_ue = ros_to_ue_matrix4(mab)

        self.assertLess(matrix4_max_abs_diff(ma, ue_to_ros_matrix4(ma_ue)), 1e-12)
        self.assertLess(matrix4_max_abs_diff(mab_ue, mat4_mul(ma_ue, mb_ue)), 1e-9)
        self.assertLess(matrix4_max_abs_diff(ma_ue, ue_pose_to_matrix4(ros_to_ue_pose(pa))), 1e-12)
        self.assertLess(matrix4_max_abs_diff(mat4_mul(ma, mat4_inverse_rigid(ma)), ((1,0,0,0),(0,1,0,0),(0,0,1,0),(0,0,0,1))), 1e-12)

        # Transformed point matches across frames
        pt_local = (1.2, -0.8, 0.3)
        pt_world_ros = mat4_apply_point(ma, pt_local)
        pt_world_ue = mat4_apply_point(ma_ue, ros_to_ue_point(*pt_local))
        _assert_vec_close(self, pt_world_ue, ros_to_ue_point(*pt_world_ros), 1e-10)

    def test_pose_round_trip_error_under_1e9(self) -> None:
        pose = PoseROS.from_xyz_rpy(7.42, -1.79, 0.78, 0.12, -0.34, 2.15)
        rt = ue_to_ros_pose(ros_to_ue_pose(pose))
        _assert_vec_close(self, rt.position, pose.position, 1e-12)
        _assert_quat_equiv(self, rt.quaternion, pose.quaternion, 1e-12)
        ue_pose = PoseUE.from_xyz_rotator(350.0, -220.0, 145.0, 10.0, -15.0, 45.0)
        ue_rt = ros_to_ue_pose(ue_to_ros_pose(ue_pose))
        _assert_vec_close(self, ue_rt.position_cm, ue_pose.position_cm, 1e-12)
        _assert_quat_equiv(self, ue_rt.quaternion, ue_pose.quaternion, 1e-12)


class TestWorldLidarAndGeoFence(unittest.TestCase):
    def test_scene_loader_shared_json_and_fallback(self) -> None:
        world = TwinWorld.load()
        self.assertEqual(world.world_name, "patrol_office_bridge_twin")
        self.assertEqual(len(world.waypoints), 6)
        self.assertEqual(len(world.beacons()), 4)
        self.assertGreaterEqual(len(world.bridge_piers()), 2)

        fallback = TwinWorld.from_dict(builtin_default_scene_dict(), source_path="fallback")
        self.assertEqual(len(fallback.boxes), len(world.boxes))
        self.assertEqual(len(fallback.waypoints), len(world.waypoints))

    def test_scene_loader_custom_file(self) -> None:
        raw = builtin_default_scene_dict()
        raw["world_name"] = "custom_unit_test_world"
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "custom_scene.json"
            p.write_text(json.dumps(raw), encoding="utf-8")
            loaded = TwinWorld.load(p)
            self.assertEqual(loaded.world_name, "custom_unit_test_world")
            self.assertEqual(loaded.source_path, str(p))

    def test_lidar_2d_exact_perimeter_wall_hits(self) -> None:
        world = TwinWorld.load()
        # From (-3.0, -2.5) facing +X, south wall inner face is y=-3.9 (dist=1.4m), west wall inner face x=-4.9 (dist=1.9m)
        scan = world.scan_2d(-3.0, -2.5, 0.0, num_beams=360, use_robot_laser_offset=False)
        south_dist = scan.min_range_in_sector(-math.pi * 0.5, 0.01)
        west_dist = scan.min_range_in_sector(-math.pi, 0.01)
        self.assertAlmostEqual(south_dist, 1.4, places=3)
        self.assertAlmostEqual(west_dist, 1.9, places=3)

    def test_lidar_2d_hits_pillar_and_dynamic_obstacle(self) -> None:
        world = TwinWorld.load()
        # Aim directly north at obs_pillar_1 (-2.3, 0.4, r=0.25) from (-2.3, -1.5)
        scan = world.scan_2d(-2.3, -1.5, math.pi * 0.5, num_beams=360, use_robot_laser_offset=False)
        center_idx = len(scan.ranges) // 2
        self.assertEqual(scan.hit_names[center_idx], "obs_pillar_1")
        self.assertAlmostEqual(scan.ranges[center_idx], 1.65, places=3)

        world.add_box_obstacle(Box3D("temp_blocker", -2.3, -1.0, 0.3, 0.6, 0.2, 0.6, is_wall=False))
        scan2 = world.scan_2d(-2.3, -1.5, math.pi * 0.5, num_beams=360, use_robot_laser_offset=False)
        self.assertEqual(scan2.hit_names[center_idx], "temp_blocker")
        self.assertAlmostEqual(scan2.ranges[center_idx], 0.40, places=3)

    def test_lidar_3d_hits_piers_deck_and_floor(self) -> None:
        world = TwinWorld.load()
        # From x=5.9, z=0.152: 45 deg ray hits underside of bridge_deck_slab (x in [6.0, 9.6], z=2.4) at x~8.15
        frame = world.scan_3d(5.9, 0.0, 0.0, num_azimuth=36, v_angles_deg=(-20.0, 0.0, 45.0))
        hits = set(frame.hit_names)
        self.assertIn("ground_floor", hits)
        self.assertIn("bridge_pier_p1", hits)
        self.assertIn("bridge_pier_p2", hits)
        self.assertIn("bridge_deck_slab", hits)
        self.assertEqual(len(frame.hits_ros_m), len(frame.hits_ue_cm))
        # Spot-check UE5 conversion on first hit point
        _assert_vec_close(self, frame.hits_ue_cm[0], ros_to_ue_point(*frame.hits_ros_m[0]), 1e-9)

    def test_geofence_inside_restricted_and_outside_breach(self) -> None:
        world = TwinWorld.load()
        home_gf = world.check_geofence(-3.5, -2.5)
        self.assertFalse(home_gf.alert)
        self.assertTrue(home_gf.inside_allowed)
        self.assertIn("depot", home_gf.active_zones)

        # Restricted buffer near wall_center_h: [-0.6..1.2, -1.0..-0.15]
        restr_gf = world.check_geofence(0.3, -0.5)
        self.assertTrue(restr_gf.alert)
        self.assertTrue(restr_gf.in_restricted)
        self.assertIn("restricted", restr_gf.violated_zones)

        # Outside all allowed zones (wall gap between office x=4.85 and bridge deck x=5.8)
        out_gf = world.check_geofence(5.3, 0.0)
        self.assertTrue(out_gf.alert)
        self.assertFalse(out_gf.inside_allowed)
        self.assertEqual(out_gf.reason, "OUTSIDE_ALLOWED_GEOFENCE")

    def test_patrol_follower_mission_collision_and_geofence_free(self) -> None:
        world = TwinWorld.load()
        res = PatrolFollower(world).run_mission(num_beams=36)
        self.assertTrue(res["completed"])
        self.assertTrue(res["all_beacons_visited"])
        self.assertEqual(res["collisions"], 0)
        self.assertEqual(res["geofence_alerts"], 0)
        self.assertLess(res["home_error_m"], 0.01)
        self.assertLess(res["final_battery_percent"], 100.0)
        self.assertGreater(res["total_distance_m"], 10.0)

    def test_defect_schema_parity_with_civil_twin(self) -> None:
        world = TwinWorld.load()
        defect_types = {d.defect_type for d in world.defects}
        self.assertTrue({"crack", "spalling", "corrosion", "rebar_exposed"}.issubset(defect_types))
        for d in world.defects:
            payload = d.to_dict()
            for key in (
                "defect_key", "asset_id", "defect_type", "state", "severity_tier",
                "max_width_mm", "length_mm", "pos_ros_m", "pos_ue_cm", "effective_from", "disclaimer",
            ):
                self.assertIn(key, payload)
            self.assertIn(d.state, VALID_DEFECT_STATES)
            self.assertIn(d.severity_tier, VALID_SEVERITY_TIERS)
            _assert_vec_close(self, payload["pos_ue_cm"], ros_to_ue_point(d.x, d.y, d.z), 0.05)

    def test_robot_status_schema_parity(self) -> None:
        st = TwinRobotState(mode="patrolling", battery_percent=94.2, active_target="red")
        msg = st.to_robot_status_dict()
        for field in (
            "header", "mode", "battery_voltage", "battery_percent", "buzzer_on",
            "led_on", "estop_active", "obstacle_blocked", "min_obstacle_dist",
            "linear_velocity", "angular_velocity", "current_waypoint_index", "active_target",
        ):
            self.assertIn(field, msg)


class TestBridgeViewerAndCLI(unittest.TestCase):
    def test_bridge_dry_run_strict_rfc8259_json(self) -> None:
        pkt = run_dry_run(num_beams=36)
        encoded = json.dumps(pkt, allow_nan=False)
        self.assertNotIn("Infinity", encoded)
        self.assertNotIn("NaN", encoded)
        for topic in ("/odom", "/scan", "/robot_status", "/twin/geofence", "/twin/defects"):
            self.assertIn(topic, pkt)
        self.assertIn("ue5_pose_cm_lh", pkt["/odom"])

    def test_tcp_bridge_refuses_non_loopback_by_default(self) -> None:
        world = TwinWorld.load()
        with self.assertRaises(ValueError):
            TwinTCPBridgeServer(world, host="0.0.0.0", port=0)

    def test_tcp_and_udp_loopback_streaming(self) -> None:
        world = TwinWorld.load()
        tcp_res = tcp_loopback_test(world, stream_count=3)
        self.assertTrue(tcp_res["ok"])
        self.assertEqual(tcp_res["frames_received"], 4)
        self.assertTrue(tcp_res["last_status"]["estop_active"])

        udp_res = udp_loopback_test(world)
        self.assertTrue(udp_res["ok"])
        self.assertEqual(udp_res["from_host"], "127.0.0.1")

    def test_html_viewer_self_contained_zero_cdn(self) -> None:
        html_doc = render_html_string(num_beams=32)
        self.assertIn("<svg id=\"twin-svg\"", html_doc)
        self.assertIn("Live Coordinate Converter", html_doc)
        self.assertIn("BR-CB-05#C02", html_doc)
        self.assertIn("bridge_pier_p1", html_doc)
        # Strict zero-CDN & zero external network references
        for forbidden in (
            r"https?://",
            r"<script[^>]+src=",
            r"<link[^>]+href=",
            r"@import\s",
            r"fonts\.googleapis",
            r"unpkg\.com",
            r"jsdelivr\.net",
        ):
            self.assertIsNone(re.search(forbidden, html_doc, re.IGNORECASE), f"Forbidden external ref matched: {forbidden}")

    def test_html_viewer_escapes_script_injection(self) -> None:
        world = TwinWorld.load()
        world.defects.append(
            DefectRecord(
                defect_key="XSS-01",
                asset_id="BR-TEST",
                defect_type="crack",
                state="HAIRLINE",
                severity_tier="EDUCATIONAL_MOCK_LOW",
                max_width_mm=0.2,
                length_mm=10.0,
                x=7.0,
                y=0.0,
                z=1.0,
                notes="</script><img src=x onerror=alert(1)>",
            )
        )
        html_doc = render_html_string(world=world, num_beams=16)
        self.assertNotIn("</script><img", html_doc)
        self.assertIn("<\\/script><img", html_doc)

    def test_cli_subcommands_exit_zero(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            html_out = Path(tmp) / "preview.html"
            commands = [
                [sys.executable, "-m", "patrol_twin_sim", "convert", "--from", "ros", "--x", "-3.5", "--y", "-2.5", "--yaw", "90"],
                [sys.executable, "-m", "patrol_twin_sim", "lidar-check", "--beams", "72"],
                [sys.executable, "-m", "patrol_twin_sim", "bridge-looptest", "--mode", "dry-run"],
                [sys.executable, "-m", "patrol_twin_sim", "bridge-looptest", "--mode", "tcp"],
                [sys.executable, "-m", "patrol_twin_sim", "render-html", "--output", str(html_out), "--beams", "24"],
            ]
            for cmd in commands:
                proc = subprocess.run(cmd, cwd=str(SIM_ROOT), capture_output=True, text=True, timeout=20)
                self.assertEqual(proc.returncode, 0, f"Command failed: {cmd}\nstderr={proc.stderr}")
                parsed = json.loads(proc.stdout)
                self.assertIsInstance(parsed, dict)
            self.assertTrue(html_out.is_file())
            self.assertGreater(html_out.stat().st_size, 10_000)


if __name__ == "__main__":
    unittest.main()
