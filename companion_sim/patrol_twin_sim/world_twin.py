"""Deterministic patrol_office + exterior bridge-pier digital twin scene,
2D/3D multi-beam raycast LiDAR, Geo-Fence checker, A* planner, and odom/battery follower.

Zero external dependencies (pure Python 3.11+ stdlib).
Loads `../data/scene_layout.json` when available, with a built-in fallback mirroring
`patrol-bot-ros2` and `civil-twin-inspector` schemas identically.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import heapq
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

from .coords import (
    PoseROS,
    Vec3,
    normalize_angle_rad,
    ros_to_ue_point,
    ros_to_ue_pose,
    ros_to_ue_vector,
)

EDUCATIONAL_DISCLAIMER = (
    "Synthetic demonstration layout combining patrol-bot-ros2 patrol_office.sdf and "
    "civil-twin-inspector defect schema. NOT certified structural inspection data."
)

VALID_DEFECT_STATES = ("INTACT", "HAIRLINE", "MODERATE", "CRITICAL", "REPAIRED")
VALID_DEFECT_TYPES = ("crack", "spalling", "corrosion", "rebar_exposed", "seepage")
VALID_SEVERITY_TIERS = (
    "EDUCATIONAL_MOCK_NONE",
    "EDUCATIONAL_MOCK_LOW",
    "EDUCATIONAL_MOCK_MODERATE",
    "EDUCATIONAL_MOCK_HIGH",
    "EDUCATIONAL_MOCK_CRITICAL",
)

ColorRGB = Tuple[int, int, int]
Point2D = Tuple[float, float]


@dataclass(frozen=True)
class Box3D:
    """Axis-aligned 3D box (center + full extents, ROS 2 meters)."""

    name: str
    cx: float
    cy: float
    cz: float
    sx: float
    sy: float
    sz: float
    is_wall: bool = True
    color_rgb: ColorRGB = (166, 173, 184)

    @property
    def min_x(self) -> float:
        return self.cx - 0.5 * self.sx

    @property
    def max_x(self) -> float:
        return self.cx + 0.5 * self.sx

    @property
    def min_y(self) -> float:
        return self.cy - 0.5 * self.sy

    @property
    def max_y(self) -> float:
        return self.cy + 0.5 * self.sy

    @property
    def min_z(self) -> float:
        return self.cz - 0.5 * self.sz

    @property
    def max_z(self) -> float:
        return self.cz + 0.5 * self.sz

    def overlaps_z(self, z_low: float, z_high: float) -> bool:
        return self.max_z >= z_low and self.min_z <= z_high

    def distance_2d(self, x: float, y: float) -> float:
        dx = max(self.min_x - x, 0.0, x - self.max_x)
        dy = max(self.min_y - y, 0.0, y - self.max_y)
        return math.hypot(dx, dy)

    def ray_intersect_3d(self, origin: Vec3, direction: Vec3) -> Optional[float]:
        """Slab-method 3D ray vs AABB intersection distance t >= 0, or None."""
        tmin = 0.0
        tmax = float("inf")
        bounds = (
            (self.min_x, self.max_x),
            (self.min_y, self.max_y),
            (self.min_z, self.max_z),
        )
        for o, d, (bmin, bmax) in zip(origin, direction, bounds):
            if abs(d) < 1e-12:
                if o < bmin or o > bmax:
                    return None
            else:
                inv_d = 1.0 / d
                t1 = (bmin - o) * inv_d
                t2 = (bmax - o) * inv_d
                if t1 > t2:
                    t1, t2 = t2, t1
                tmin = max(tmin, t1)
                tmax = min(tmax, t2)
                if tmin > tmax:
                    return None
        return tmin if tmin >= 0.0 else None

    def to_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "cx": self.cx,
            "cy": self.cy,
            "cz": self.cz,
            "sx": self.sx,
            "sy": self.sy,
            "sz": self.sz,
            "is_wall": self.is_wall,
            "color_rgb": list(self.color_rgb),
        }


@dataclass(frozen=True)
class Cylinder3D:
    """Vertical Z-aligned cylinder (pillar, inspection beacon, or bridge pier)."""

    name: str
    cx: float
    cy: float
    cz: float
    radius: float
    height: float
    kind: str = "pillar"
    label: str = ""
    qr_payload: str = ""
    color_rgb: ColorRGB = (140, 112, 87)

    @property
    def min_z(self) -> float:
        return self.cz - 0.5 * self.height

    @property
    def max_z(self) -> float:
        return self.cz + 0.5 * self.height

    def overlaps_z(self, z_low: float, z_high: float) -> bool:
        return self.max_z >= z_low and self.min_z <= z_high

    def distance_2d(self, x: float, y: float) -> float:
        return max(0.0, math.hypot(x - self.cx, y - self.cy) - self.radius)

    def ray_intersect_3d(self, origin: Vec3, direction: Vec3) -> Optional[float]:
        """Exact 3D ray vs height-bounded vertical cylinder (side + top/bottom caps)."""
        ox, oy, oz = origin
        dx, dy, dz = direction
        best: Optional[float] = None

        # Side surface
        fx = ox - self.cx
        fy = oy - self.cy
        a = dx * dx + dy * dy
        if a >= 1e-12:
            b = 2.0 * (fx * dx + fy * dy)
            c = fx * fx + fy * fy - self.radius * self.radius
            disc = b * b - 4.0 * a * c
            if disc >= 0.0:
                sqrt_d = math.sqrt(disc)
                for t in ((-b - sqrt_d) / (2.0 * a), (-b + sqrt_d) / (2.0 * a)):
                    if t >= 0.0:
                        zh = oz + t * dz
                        if self.min_z <= zh <= self.max_z:
                            best = t if best is None else min(best, t)

        # End caps
        if abs(dz) >= 1e-12:
            r2 = self.radius * self.radius
            for cap_z in (self.min_z, self.max_z):
                t = (cap_z - oz) / dz
                if t >= 0.0:
                    xh = ox + t * dx - self.cx
                    yh = oy + t * dy - self.cy
                    if xh * xh + yh * yh <= r2:
                        best = t if best is None else min(best, t)

        return best

    def to_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "cx": self.cx,
            "cy": self.cy,
            "cz": self.cz,
            "radius": self.radius,
            "height": self.height,
            "kind": self.kind,
            "label": self.label,
            "qr_payload": self.qr_payload,
            "color_rgb": list(self.color_rgb),
        }


@dataclass(frozen=True)
class FloorLine:
    """Painted floor guide stripe (ROS 2 meters)."""

    name: str
    x_start: float
    x_end: float
    y: float
    width: float = 0.06
    color_rgb: ColorRGB = (20, 20, 26)


@dataclass(frozen=True)
class PatrolWaypoint:
    """Inspection route waypoint aligned with patrol_route.yaml."""

    name: str
    x: float
    y: float
    yaw_rad: float = 0.0
    expected_target: str = ""
    dwell_sec: float = 2.0


@dataclass(frozen=True)
class GeoFenceZone:
    """Named polygonal Geo-Fence region (allow_entry=False marks restricted keep-out)."""

    zone_id: str
    name: str
    zone_type: str
    allow_entry: bool
    polygon: Tuple[Point2D, ...]

    def contains(self, x: float, y: float) -> bool:
        return point_in_polygon(x, y, self.polygon)

    def distance_to_boundary(self, x: float, y: float) -> float:
        return point_to_polygon_distance(x, y, self.polygon)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "zone_id": self.zone_id,
            "name": self.name,
            "zone_type": self.zone_type,
            "allow_entry": self.allow_entry,
            "polygon": [[p[0], p[1]] for p in self.polygon],
        }


@dataclass(frozen=True)
class DefectRecord:
    """Synthetic defect finding matching civil-twin-inspector SCD2 + crack_cv schema."""

    defect_key: str
    asset_id: str
    defect_type: str
    state: str
    severity_tier: str
    max_width_mm: float
    length_mm: float
    x: float
    y: float
    z: float
    normal: Vec3 = (-1.0, 0.0, 0.0)
    effective_from: str = "2026-10-14"
    source: str = "twin_mock_cv"
    notes: str = ""
    disclaimer: str = EDUCATIONAL_DISCLAIMER

    @property
    def pos_ros_m(self) -> Vec3:
        return (self.x, self.y, self.z)

    @property
    def pos_ue_cm(self) -> Vec3:
        return ros_to_ue_point(self.x, self.y, self.z)

    @property
    def normal_ue(self) -> Vec3:
        nx, ny, nz = ros_to_ue_vector(self.normal[0], self.normal[1], self.normal[2], scale=1.0)
        return (nx, ny, nz)

    def to_dict(self) -> Dict[str, Any]:
        ux, uy, uz = self.pos_ue_cm
        return {
            "defect_key": self.defect_key,
            "asset_id": self.asset_id,
            "defect_type": self.defect_type,
            "state": self.state,
            "severity_tier": self.severity_tier,
            "max_width_mm": self.max_width_mm,
            "length_mm": self.length_mm,
            "x": self.x,
            "y": self.y,
            "z": self.z,
            "pos_ros_m": [round(self.x, 4), round(self.y, 4), round(self.z, 4)],
            "pos_ue_cm": [round(ux, 2), round(uy, 2), round(uz, 2)],
            "normal": list(self.normal),
            "effective_from": self.effective_from,
            "source": self.source,
            "notes": self.notes,
            "disclaimer": self.disclaimer,
        }


@dataclass(frozen=True)
class GeoFenceStatus:
    """Result of evaluating robot (x, y) against all Geo-Fence zones."""

    x: float
    y: float
    inside_allowed: bool
    in_restricted: bool
    alert: bool
    margin_m: float
    active_zones: Tuple[str, ...]
    violated_zones: Tuple[str, ...]
    reason: str

    def to_dict(self) -> Dict[str, Any]:
        return {
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "inside_allowed": self.inside_allowed,
            "in_restricted": self.in_restricted,
            "alert": self.alert,
            "margin_m": round(self.margin_m, 4),
            "active_zones": list(self.active_zones),
            "violated_zones": list(self.violated_zones),
            "reason": self.reason,
        }


@dataclass
class LaserScanFrame:
    """Pure-Python equivalent of sensor_msgs/msg/LaserScan with twin UE5 projections."""

    stamp_sec: float
    frame_id: str
    angle_min: float
    angle_max: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: List[float]
    intensities: List[float]
    hit_names: List[str]
    hit_points_ros_m: List[Optional[Vec3]]
    hit_points_ue_cm: List[Optional[Vec3]]

    def min_range_in_sector(self, center_angle: float = 0.0, half_width_rad: float = 0.45) -> float:
        best = float("inf")
        for i, r in enumerate(self.ranges):
            ang = normalize_angle_rad(self.angle_min + i * self.angle_increment)
            if abs(normalize_angle_rad(ang - center_angle)) <= half_width_rad:
                if math.isfinite(r) and self.range_min <= r <= self.range_max and r < best:
                    best = r
        return best

    def to_ros_dict(self, strict_json: bool = True) -> Dict[str, Any]:
        """Serialize matching sensor_msgs/msg/LaserScan.

        When strict_json=True (RFC 8259), out-of-range infinities are encoded as None.
        """
        sec = int(math.floor(self.stamp_sec))
        nanosec = int(round((self.stamp_sec - sec) * 1e9))
        if nanosec >= 1_000_000_000:
            sec += 1
            nanosec -= 1_000_000_000
        json_ranges: List[Optional[float]] = []
        for r in self.ranges:
            if math.isfinite(r):
                json_ranges.append(round(r, 4))
            else:
                json_ranges.append(None if strict_json else r)
        return {
            "header": {
                "stamp": {"sec": sec, "nanosec": nanosec},
                "frame_id": self.frame_id,
            },
            "angle_min": round(self.angle_min, 6),
            "angle_max": round(self.angle_max, 6),
            "angle_increment": round(self.angle_increment, 6),
            "range_min": self.range_min,
            "range_max": self.range_max,
            "ranges": json_ranges,
            "intensities": [round(v, 1) for v in self.intensities],
        }


@dataclass
class Lidar3DFrame:
    """Multi-channel 3D LiDAR point cloud frame in both ROS (m) and UE5 (cm)."""

    stamp_sec: float
    frame_id: str
    origin_ros_m: Vec3
    origin_ue_cm: Vec3
    channels_deg: Tuple[float, ...]
    num_azimuth: int
    hits_ros_m: List[Vec3]
    hits_ue_cm: List[Vec3]
    hit_names: List[str]

    def to_summary_dict(self) -> Dict[str, Any]:
        unique_hits = sorted(set(self.hit_names))
        return {
            "frame_id": self.frame_id,
            "stamp_sec": round(self.stamp_sec, 4),
            "channels_deg": list(self.channels_deg),
            "num_azimuth": self.num_azimuth,
            "total_rays": self.num_azimuth * len(self.channels_deg),
            "hit_count": len(self.hits_ros_m),
            "unique_hit_objects": unique_hits,
        }


@dataclass
class RobotParams:
    """OriginBot-parity robot dimensions matching patrol-bot-ros2."""

    name: str = "patrol_bot"
    robot_radius_m: float = 0.14
    wheel_separation_m: float = 0.1078
    wheel_radius_m: float = 0.03425
    base_footprint_to_base_z_m: float = 0.05325
    laser_mount_xyz_m: Vec3 = (-0.0093963, -0.00079002, 0.099001)
    camera_mount_xyz_m: Vec3 = (0.10946, 0.0, 0.024159)
    imu_mount_xyz_m: Vec3 = (0.0, 0.0, 0.02)
    max_linear_vel: float = 0.35
    max_angular_vel: float = 1.20

    @property
    def laser_offset_from_footprint(self) -> Vec3:
        return (
            self.laser_mount_xyz_m[0],
            self.laser_mount_xyz_m[1],
            self.base_footprint_to_base_z_m + self.laser_mount_xyz_m[2],
        )


@dataclass
class TwinRobotState:
    """Live telemetry state aligned with patrol_interfaces/msg/RobotStatus.msg."""

    sim_time_sec: float = 0.0
    x: float = -3.5
    y: float = -2.5
    z: float = 0.0
    yaw: float = 0.0
    linear_velocity: float = 0.0
    angular_velocity: float = 0.0
    total_distance_m: float = 0.0
    battery_voltage: float = 12.6
    battery_percent: float = 100.0
    buzzer_on: bool = False
    led_on: bool = True
    estop_active: bool = False
    obstacle_blocked: bool = False
    min_obstacle_dist: float = 9.99
    current_waypoint_index: int = 0
    active_target: str = ""
    mode: str = "idle"
    geofence_inside: bool = True
    geofence_margin_m: float = 0.0

    @property
    def pose_ros(self) -> PoseROS:
        return PoseROS.from_xyz_rpy(self.x, self.y, self.z, 0.0, 0.0, self.yaw)

    @property
    def pose_ue(self) -> PoseUE:
        return ros_to_ue_pose(self.pose_ros)

    def to_robot_status_dict(self) -> Dict[str, Any]:
        sec = int(math.floor(self.sim_time_sec))
        nanosec = int(round((self.sim_time_sec - sec) * 1e9))
        if nanosec >= 1_000_000_000:
            sec += 1
            nanosec -= 1_000_000_000
        return {
            "header": {
                "stamp": {"sec": sec, "nanosec": nanosec},
                "frame_id": "base_footprint",
            },
            "mode": self.mode,
            "battery_voltage": round(self.battery_voltage, 3),
            "battery_percent": round(self.battery_percent, 2),
            "buzzer_on": self.buzzer_on,
            "led_on": self.led_on,
            "estop_active": self.estop_active,
            "obstacle_blocked": self.obstacle_blocked,
            "min_obstacle_dist": round(self.min_obstacle_dist, 4),
            "linear_velocity": round(self.linear_velocity, 4),
            "angular_velocity": round(self.angular_velocity, 4),
            "current_waypoint_index": self.current_waypoint_index,
            "active_target": self.active_target,
            # Twin extensions
            "geofence_inside": self.geofence_inside,
            "geofence_margin_m": round(self.geofence_margin_m, 4),
        }

    def to_odom_dict(self) -> Dict[str, Any]:
        sec = int(math.floor(self.sim_time_sec))
        nanosec = int(round((self.sim_time_sec - sec) * 1e9))
        if nanosec >= 1_000_000_000:
            sec += 1
            nanosec -= 1_000_000_000
        p_ros = self.pose_ros
        p_ue = self.pose_ue
        return {
            "header": {
                "stamp": {"sec": sec, "nanosec": nanosec},
                "frame_id": "odom",
            },
            "child_frame_id": "base_footprint",
            "pose": {
                "pose": {
                    "position": {"x": round(p_ros.x, 5), "y": round(p_ros.y, 5), "z": round(p_ros.z, 5)},
                    "orientation": {
                        "x": round(p_ros.qx, 7),
                        "y": round(p_ros.qy, 7),
                        "z": round(p_ros.qz, 7),
                        "w": round(p_ros.qw, 7),
                    },
                }
            },
            "twist": {
                "twist": {
                    "linear": {"x": round(self.linear_velocity, 5), "y": 0.0, "z": 0.0},
                    "angular": {"x": 0.0, "y": 0.0, "z": round(self.angular_velocity, 5)},
                }
            },
            "ue5_pose_cm_lh": p_ue.to_dict(),
        }


# ---------------------------------------------------------------------------
# Polygon geometry helpers
# ---------------------------------------------------------------------------

def point_in_polygon(x: float, y: float, polygon: Sequence[Point2D]) -> bool:
    """Ray-casting point-in-polygon check (treats boundary edges as inside)."""
    n = len(polygon)
    if n < 3:
        return False
    for i in range(n):
        if _point_to_segment_distance(x, y, polygon[i], polygon[(i + 1) % n]) <= 1e-9:
            return True
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = polygon[i]
        xj, yj = polygon[j]
        if (yi > y) != (yj > y):
            x_int = (xj - xi) * (y - yi) / (yj - yi + 1e-18) + xi
            if x < x_int:
                inside = not inside
        j = i
    return inside


def _point_to_segment_distance(px: float, py: float, a: Point2D, b: Point2D) -> float:
    vx = b[0] - a[0]
    vy = b[1] - a[1]
    wx = px - a[0]
    wy = py - a[1]
    seg_len2 = vx * vx + vy * vy
    if seg_len2 <= 1e-18:
        return math.hypot(px - a[0], py - a[1])
    t = max(0.0, min(1.0, (wx * vx + wy * vy) / seg_len2))
    proj_x = a[0] + t * vx
    proj_y = a[1] + t * vy
    return math.hypot(px - proj_x, py - proj_y)


def point_to_polygon_distance(x: float, y: float, polygon: Sequence[Point2D]) -> float:
    n = len(polygon)
    if n == 0:
        return float("inf")
    if n == 1:
        return math.hypot(x - polygon[0][0], y - polygon[0][1])
    return min(
        _point_to_segment_distance(x, y, polygon[i], polygon[(i + 1) % n])
        for i in range(n)
    )


# ---------------------------------------------------------------------------
# Scene loader & digital twin world
# ---------------------------------------------------------------------------

def default_scene_path() -> Path:
    """Return canonical path to ../data/scene_layout.json relative to companion_sim."""
    return Path(__file__).resolve().parents[2] / "data" / "scene_layout.json"


def builtin_default_scene_dict() -> Dict[str, Any]:
    """Fallback dict matching data/scene_layout.json, patrol-bot-ros2, and civil-twin-inspector."""
    return {
        "schema_version": "1.0",
        "world_name": "patrol_office_bridge_twin",
        "coordinate_frame": "ros_rep103_m_rh_zup",
        "synthetic": True,
        "educational_disclaimer": EDUCATIONAL_DISCLAIMER,
        "room": {"width_m": 10.0, "height_m": 8.0, "wall_thickness_m": 0.2},
        "home_pose": {"x": -3.5, "y": -2.5, "z": 0.0, "yaw_rad": 0.0},
        "robot": {
            "name": "patrol_bot",
            "robot_radius_m": 0.14,
            "wheel_separation_m": 0.1078,
            "wheel_radius_m": 0.03425,
            "base_footprint_to_base_z_m": 0.05325,
            "laser_mount_xyz_m": [-0.0093963, -0.00079002, 0.099001],
            "camera_mount_xyz_m": [0.10946, 0.0, 0.024159],
            "imu_mount_xyz_m": [0.0, 0.0, 0.02],
        },
        "boxes": [
            {"name": "wall_north", "cx": 0.0, "cy": 4.0, "cz": 0.5, "sx": 10.2, "sy": 0.2, "sz": 1.0, "is_wall": True, "color_rgb": [166, 173, 184]},
            {"name": "wall_south", "cx": 0.0, "cy": -4.0, "cz": 0.5, "sx": 10.2, "sy": 0.2, "sz": 1.0, "is_wall": True, "color_rgb": [166, 173, 184]},
            {"name": "wall_east", "cx": 5.0, "cy": 0.0, "cz": 0.5, "sx": 0.2, "sy": 8.2, "sz": 1.0, "is_wall": True, "color_rgb": [166, 173, 184]},
            {"name": "wall_west", "cx": -5.0, "cy": 0.0, "cz": 0.5, "sx": 0.2, "sy": 8.2, "sz": 1.0, "is_wall": True, "color_rgb": [166, 173, 184]},
            {"name": "wall_left_div", "cx": -1.2, "cy": 1.3, "cz": 0.5, "sx": 0.2, "sy": 2.4, "sz": 1.0, "is_wall": True, "color_rgb": [148, 158, 168]},
            {"name": "wall_right_div", "cx": 1.8, "cy": -1.2, "cz": 0.5, "sx": 0.2, "sy": 2.2, "sz": 1.0, "is_wall": True, "color_rgb": [148, 158, 168]},
            {"name": "wall_center_h", "cx": 0.3, "cy": 0.0, "cz": 0.5, "sx": 1.6, "sy": 0.2, "sz": 1.0, "is_wall": True, "color_rgb": [148, 158, 168]},
            {"name": "obs_box_1", "cx": 2.5, "cy": 2.2, "cz": 0.3, "sx": 0.6, "sy": 0.6, "sz": 0.6, "is_wall": False, "color_rgb": [140, 112, 87]},
            {"name": "obs_box_2", "cx": 3.6, "cy": -0.4, "cz": 0.3, "sx": 0.5, "sy": 0.8, "sz": 0.6, "is_wall": False, "color_rgb": [140, 112, 87]},
            {"name": "bridge_deck_slab", "cx": 7.8, "cy": 0.0, "cz": 2.6, "sx": 3.6, "sy": 7.2, "sz": 0.4, "is_wall": False, "color_rgb": [162, 161, 156]},
        ],
        "cylinders": [
            {"name": "obs_pillar_1", "cx": -2.3, "cy": 0.4, "cz": 0.4, "radius": 0.25, "height": 0.8, "kind": "pillar", "label": "pillar_1", "qr_payload": "", "color_rgb": [140, 112, 87]},
            {"name": "obs_pillar_2", "cx": 0.4, "cy": -2.0, "cz": 0.4, "radius": 0.25, "height": 0.8, "kind": "pillar", "label": "pillar_2", "qr_payload": "", "color_rgb": [140, 112, 87]},
            {"name": "beacon_red", "cx": -3.2, "cy": 2.8, "cz": 0.3, "radius": 0.18, "height": 0.6, "kind": "beacon", "label": "red", "qr_payload": "PATROL_STATION:RED:A1", "color_rgb": [242, 31, 31]},
            {"name": "beacon_green", "cx": 1.2, "cy": 3.1, "cz": 0.3, "radius": 0.18, "height": 0.6, "kind": "beacon", "label": "green", "qr_payload": "PATROL_STATION:GREEN:B2", "color_rgb": [31, 224, 46]},
            {"name": "beacon_yellow", "cx": 3.8, "cy": 1.2, "cz": 0.3, "radius": 0.18, "height": 0.6, "kind": "beacon", "label": "yellow", "qr_payload": "PATROL_STATION:YELLOW:C3", "color_rgb": [245, 219, 26]},
            {"name": "beacon_blue", "cx": 3.8, "cy": -3.0, "cz": 0.3, "radius": 0.18, "height": 0.6, "kind": "beacon", "label": "blue", "qr_payload": "PATROL_STATION:BLUE:D4", "color_rgb": [31, 71, 245]},
            {"name": "bridge_pier_p1", "cx": 7.8, "cy": 2.2, "cz": 1.2, "radius": 0.55, "height": 2.4, "kind": "bridge_pier", "label": "BR-CB-05-P1", "qr_payload": "ASSET:BR-CB-05:P1", "color_rgb": [172, 170, 163]},
            {"name": "bridge_pier_p2", "cx": 7.8, "cy": -2.2, "cz": 1.2, "radius": 0.55, "height": 2.4, "kind": "bridge_pier", "label": "BR-WH-01-P2", "qr_payload": "ASSET:BR-WH-01:P2", "color_rgb": [172, 170, 163]},
        ],
        "floor_lines": [
            {"name": "floor_guide_line", "x_start": -3.0, "x_end": 1.0, "y": -2.5, "width": 0.06, "color_rgb": [20, 20, 26]},
        ],
        "waypoints": [
            {"name": "wp_0_home", "x": -3.5, "y": -2.5, "yaw_rad": 0.0, "expected_target": "", "dwell_sec": 2.0},
            {"name": "wp_1_nw_red", "x": -3.2, "y": 1.9, "yaw_rad": 1.5708, "expected_target": "red", "dwell_sec": 2.0},
            {"name": "wp_2_nc_green", "x": 1.2, "y": 2.1, "yaw_rad": 1.5708, "expected_target": "green", "dwell_sec": 2.0},
            {"name": "wp_3_east_yellow", "x": 2.8, "y": 1.2, "yaw_rad": 0.0, "expected_target": "yellow", "dwell_sec": 2.0},
            {"name": "wp_4_se_blue", "x": 2.8, "y": -3.0, "yaw_rad": 0.0, "expected_target": "blue", "dwell_sec": 2.0},
            {"name": "wp_5_home_return", "x": -3.5, "y": -2.5, "yaw_rad": 0.0, "expected_target": "", "dwell_sec": 2.0},
        ],
        "geofence_zones": [
            {
                "zone_id": "depot",
                "name": "Home Charging & Patrol Depot",
                "zone_type": "depot",
                "allow_entry": True,
                "polygon": [[-4.8, -3.8], [-1.8, -3.8], [-1.8, -1.2], [-4.8, -1.2]],
            },
            {
                "zone_id": "restricted",
                "name": "Center Partition Safety Buffer",
                "zone_type": "restricted",
                "allow_entry": False,
                "polygon": [[-0.6, -1.0], [1.2, -1.0], [1.2, -0.15], [-0.6, -0.15]],
            },
            {
                "zone_id": "corridor",
                "name": "Main Indoor Patrol Perimeter",
                "zone_type": "corridor",
                "allow_entry": True,
                "polygon": [[-4.85, -3.85], [4.85, -3.85], [4.85, 3.85], [-4.85, 3.85]],
            },
            {
                "zone_id": "bridge_deck",
                "name": "Exterior Synthetic Bridge Pier Inspection Zone",
                "zone_type": "bridge_deck",
                "allow_entry": True,
                "polygon": [[5.8, -3.8], [9.8, -3.8], [9.8, 3.8], [5.8, 3.8]],
            },
        ],
        "defects": [
            {
                "defect_key": "BR-CB-05#C02",
                "asset_id": "BR-CB-05",
                "defect_type": "crack",
                "state": "CRITICAL",
                "severity_tier": "EDUCATIONAL_MOCK_CRITICAL",
                "max_width_mm": 1.84,
                "length_mm": 82.0,
                "x": 7.25,
                "y": 2.2,
                "z": 1.45,
                "normal": [-1.0, 0.0, 0.0],
                "effective_from": "2026-10-14",
                "notes": "Synthetic pier longitudinal crack progressing to CRITICAL (mirroring civil-twin-inspector SCD2 demo).",
            },
            {
                "defect_key": "BR-CB-05#SP01",
                "asset_id": "BR-CB-05",
                "defect_type": "spalling",
                "state": "MODERATE",
                "severity_tier": "EDUCATIONAL_MOCK_MODERATE",
                "max_width_mm": 38.0,
                "length_mm": 64.0,
                "x": 7.42,
                "y": 2.61,
                "z": 0.92,
                "normal": [-0.7071, 0.7071, 0.0],
                "effective_from": "2026-08-21",
                "notes": "Synthetic shallow concrete spalling patch on pier P1 splash zone.",
            },
            {
                "defect_key": "BR-WH-01#RB01",
                "asset_id": "BR-WH-01",
                "defect_type": "rebar_exposed",
                "state": "CRITICAL",
                "severity_tier": "EDUCATIONAL_MOCK_CRITICAL",
                "max_width_mm": 18.5,
                "length_mm": 140.0,
                "x": 7.25,
                "y": -2.2,
                "z": 1.65,
                "normal": [-1.0, 0.0, 0.0],
                "effective_from": "2026-09-05",
                "notes": "Synthetic exposed reinforcement bar marker on pier P2 face (demo only).",
            },
            {
                "defect_key": "TN-XN-04#S01",
                "asset_id": "TN-XN-04",
                "defect_type": "corrosion",
                "state": "MODERATE",
                "severity_tier": "EDUCATIONAL_MOCK_MODERATE",
                "max_width_mm": 0.55,
                "length_mm": 76.0,
                "x": 7.42,
                "y": -1.79,
                "z": 0.78,
                "normal": [-0.7071, 0.7071, 0.0],
                "effective_from": "2026-07-20",
                "notes": "Synthetic seepage/corrosion staining near pier P2 base.",
            },
            {
                "defect_key": "BR-YY-09#C01",
                "asset_id": "BR-YY-09",
                "defect_type": "crack",
                "state": "HAIRLINE",
                "severity_tier": "EDUCATIONAL_MOCK_LOW",
                "max_width_mm": 0.21,
                "length_mm": 36.4,
                "x": 6.0,
                "y": 0.0,
                "z": 2.42,
                "normal": [-1.0, 0.0, -0.2],
                "effective_from": "2026-04-16",
                "notes": "Synthetic shrinkage hairline crack on bridge deck edge (low priority).",
            },
        ],
    }


def _rgb(raw: Sequence[int] | None, fallback: ColorRGB) -> ColorRGB:
    if raw is None or len(raw) != 3:
        return fallback
    return (int(raw[0]), int(raw[1]), int(raw[2]))


@dataclass
class TwinWorld:
    """Complete deterministic patrol_office + bridge-pier digital twin scene."""

    world_name: str
    room_width_m: float
    room_height_m: float
    wall_thickness_m: float
    home_pose: PoseROS
    robot: RobotParams
    boxes: List[Box3D] = field(default_factory=list)
    cylinders: List[Cylinder3D] = field(default_factory=list)
    floor_lines: List[FloorLine] = field(default_factory=list)
    waypoints: List[PatrolWaypoint] = field(default_factory=list)
    geofence_zones: List[GeoFenceZone] = field(default_factory=list)
    defects: List[DefectRecord] = field(default_factory=list)
    source_path: Optional[str] = None
    disclaimer: str = EDUCATIONAL_DISCLAIMER

    @classmethod
    def from_dict(cls, data: Dict[str, Any], source_path: Optional[str] = None) -> "TwinWorld":
        room = data.get("room", {})
        home_raw = data.get("home_pose", {})
        robot_raw = data.get("robot", {})
        robot = RobotParams(
            name=str(robot_raw.get("name", "patrol_bot")),
            robot_radius_m=float(robot_raw.get("robot_radius_m", 0.14)),
            wheel_separation_m=float(robot_raw.get("wheel_separation_m", 0.1078)),
            wheel_radius_m=float(robot_raw.get("wheel_radius_m", 0.03425)),
            base_footprint_to_base_z_m=float(robot_raw.get("base_footprint_to_base_z_m", 0.05325)),
            laser_mount_xyz_m=tuple(float(v) for v in robot_raw.get("laser_mount_xyz_m", [-0.0093963, -0.00079002, 0.099001])),  # type: ignore[arg-type]
            camera_mount_xyz_m=tuple(float(v) for v in robot_raw.get("camera_mount_xyz_m", [0.10946, 0.0, 0.024159])),  # type: ignore[arg-type]
            imu_mount_xyz_m=tuple(float(v) for v in robot_raw.get("imu_mount_xyz_m", [0.0, 0.0, 0.02])),  # type: ignore[arg-type]
        )

        boxes = [
            Box3D(
                name=str(b["name"]),
                cx=float(b["cx"]),
                cy=float(b["cy"]),
                cz=float(b.get("cz", 0.5)),
                sx=float(b["sx"]),
                sy=float(b["sy"]),
                sz=float(b.get("sz", 1.0)),
                is_wall=bool(b.get("is_wall", True)),
                color_rgb=_rgb(b.get("color_rgb"), (166, 173, 184)),
            )
            for b in data.get("boxes", [])
        ]

        cylinders = [
            Cylinder3D(
                name=str(c["name"]),
                cx=float(c["cx"]),
                cy=float(c["cy"]),
                cz=float(c.get("cz", 0.5 * float(c.get("height", 0.8)))),
                radius=float(c["radius"]),
                height=float(c.get("height", 0.8)),
                kind=str(c.get("kind", "pillar")),
                label=str(c.get("label", "")),
                qr_payload=str(c.get("qr_payload", "")),
                color_rgb=_rgb(c.get("color_rgb"), (140, 112, 87)),
            )
            for c in data.get("cylinders", [])
        ]

        floor_lines = [
            FloorLine(
                name=str(fl["name"]),
                x_start=float(fl["x_start"]),
                x_end=float(fl["x_end"]),
                y=float(fl["y"]),
                width=float(fl.get("width", 0.06)),
                color_rgb=_rgb(fl.get("color_rgb"), (20, 20, 26)),
            )
            for fl in data.get("floor_lines", [])
        ]

        waypoints = [
            PatrolWaypoint(
                name=str(wp.get("name", f"wp_{i}")),
                x=float(wp["x"]),
                y=float(wp["y"]),
                yaw_rad=float(wp.get("yaw_rad", wp.get("yaw", 0.0))),
                expected_target=str(wp.get("expected_target", wp.get("target_label", ""))),
                dwell_sec=float(wp.get("dwell_sec", 2.0)),
            )
            for i, wp in enumerate(data.get("waypoints", []))
        ]

        geofence_zones = [
            GeoFenceZone(
                zone_id=str(z["zone_id"]),
                name=str(z.get("name", z["zone_id"])),
                zone_type=str(z.get("zone_type", "corridor")),
                allow_entry=bool(z.get("allow_entry", True)),
                polygon=tuple((float(p[0]), float(p[1])) for p in z.get("polygon", [])),
            )
            for z in data.get("geofence_zones", [])
        ]

        defects = [
            DefectRecord(
                defect_key=str(d["defect_key"]),
                asset_id=str(d["asset_id"]),
                defect_type=str(d.get("defect_type", d.get("kind", "crack"))),
                state=str(d.get("state", "MODERATE")),
                severity_tier=str(d.get("severity_tier", "EDUCATIONAL_MOCK_MODERATE")),
                max_width_mm=float(d.get("max_width_mm", 0.0)),
                length_mm=float(d.get("length_mm", 0.0)),
                x=float(d["x"]),
                y=float(d["y"]),
                z=float(d.get("z", 1.0)),
                normal=tuple(float(v) for v in d.get("normal", [-1.0, 0.0, 0.0])),  # type: ignore[arg-type]
                effective_from=str(d.get("effective_from", "2026-10-14")),
                source=str(d.get("source", "twin_mock_cv")),
                notes=str(d.get("notes", "")),
                disclaimer=str(data.get("educational_disclaimer", EDUCATIONAL_DISCLAIMER)),
            )
            for d in data.get("defects", [])
        ]

        home = PoseROS.from_xyz_rpy(
            x=float(home_raw.get("x", -3.5)),
            y=float(home_raw.get("y", -2.5)),
            z=float(home_raw.get("z", 0.0)),
            yaw=float(home_raw.get("yaw_rad", home_raw.get("yaw", 0.0))),
        )

        return cls(
            world_name=str(data.get("world_name", "patrol_office_bridge_twin")),
            room_width_m=float(room.get("width_m", 10.0)),
            room_height_m=float(room.get("height_m", 8.0)),
            wall_thickness_m=float(room.get("wall_thickness_m", 0.2)),
            home_pose=home,
            robot=robot,
            boxes=boxes,
            cylinders=cylinders,
            floor_lines=floor_lines,
            waypoints=waypoints,
            geofence_zones=geofence_zones,
            defects=defects,
            source_path=source_path,
            disclaimer=str(data.get("educational_disclaimer", EDUCATIONAL_DISCLAIMER)),
        )

    @classmethod
    def load(cls, scene_path: Optional[str | Path] = None) -> "TwinWorld":
        """Load scene_layout.json if present, otherwise return built-in fallback."""
        candidate = Path(scene_path) if scene_path is not None else default_scene_path()
        if candidate.is_file():
            raw = json.loads(candidate.read_text(encoding="utf-8"))
            return cls.from_dict(raw, source_path=str(candidate))
        return cls.from_dict(builtin_default_scene_dict(), source_path="builtin_fallback")

    def beacons(self) -> List[Cylinder3D]:
        return [c for c in self.cylinders if c.kind == "beacon"]

    def bridge_piers(self) -> List[Cylinder3D]:
        return [c for c in self.cylinders if c.kind == "bridge_pier"]

    def pillars(self) -> List[Cylinder3D]:
        return [c for c in self.cylinders if c.kind == "pillar"]

    def add_box_obstacle(self, box: Box3D) -> None:
        self.boxes.append(box)

    def remove_obstacle(self, name: str) -> bool:
        for lst in (self.boxes, self.cylinders):
            for idx, item in enumerate(lst):
                if item.name == name:
                    lst.pop(idx)
                    return True
        return False

    def min_clearance_2d(self, x: float, y: float, z_low: float = 0.0, z_high: float = 0.35) -> float:
        """Minimum planar distance to obstacles overlapping the robot height band."""
        best = float("inf")
        for box in self.boxes:
            if box.overlaps_z(z_low, z_high):
                best = min(best, box.distance_2d(x, y))
        for cyl in self.cylinders:
            if cyl.overlaps_z(z_low, z_high):
                best = min(best, cyl.distance_2d(x, y))
        return best

    def check_geofence(self, x: float, y: float) -> GeoFenceStatus:
        """Evaluate whether (x, y) is permitted by allowed zones and outside restricted zones."""
        active: List[str] = []
        violated: List[str] = []
        allowed_zones = [z for z in self.geofence_zones if z.allow_entry]
        restricted_zones = [z for z in self.geofence_zones if not z.allow_entry]

        inside_allowed = False if allowed_zones else True
        best_allowed_margin = -float("inf")
        for z in allowed_zones:
            d = z.distance_to_boundary(x, y)
            if z.contains(x, y):
                inside_allowed = True
                active.append(z.zone_id)
                best_allowed_margin = max(best_allowed_margin, d)
            else:
                best_allowed_margin = max(best_allowed_margin, -d)

        in_restricted = False
        min_restricted_margin = float("inf")
        for z in restricted_zones:
            d = z.distance_to_boundary(x, y)
            if z.contains(x, y):
                in_restricted = True
                violated.append(z.zone_id)
                min_restricted_margin = min(min_restricted_margin, -d)
            else:
                min_restricted_margin = min(min_restricted_margin, d)

        if not inside_allowed:
            violated.append("outside_allowed_perimeter")

        alert = in_restricted or (not inside_allowed)
        if not allowed_zones:
            margin = min_restricted_margin
        elif not restricted_zones:
            margin = best_allowed_margin
        else:
            margin = min(best_allowed_margin, min_restricted_margin)

        if in_restricted:
            reason = f"RESTRICTED_ZONE_BREACH:{','.join(z for z in violated if z != 'outside_allowed_perimeter')}"
        elif not inside_allowed:
            reason = "OUTSIDE_ALLOWED_GEOFENCE"
        else:
            reason = "OK"

        return GeoFenceStatus(
            x=x,
            y=y,
            inside_allowed=inside_allowed,
            in_restricted=in_restricted,
            alert=alert,
            margin_m=margin if math.isfinite(margin) else 0.0,
            active_zones=tuple(active),
            violated_zones=tuple(violated),
            reason=reason,
        )

    # -----------------------------------------------------------------------
    # 3D Raycast & 2D/3D LiDAR Simulation
    # -----------------------------------------------------------------------

    def raycast_3d(
        self,
        origin: Vec3,
        direction: Vec3,
        range_min: float = 0.08,
        range_max: float = 10.0,
        include_floor: bool = True,
    ) -> Tuple[float, str]:
        """Cast a 3D ray (normalized direction) returning (distance_m, hit_name)."""
        norm = math.sqrt(direction[0] ** 2 + direction[1] ** 2 + direction[2] ** 2)
        if norm < 1e-12:
            return range_max, ""
        d: Vec3 = (direction[0] / norm, direction[1] / norm, direction[2] / norm)

        best_t = range_max
        hit_name = ""

        for box in self.boxes:
            t = box.ray_intersect_3d(origin, d)
            if t is not None and range_min <= t < best_t:
                best_t = t
                hit_name = box.name

        for cyl in self.cylinders:
            t = cyl.ray_intersect_3d(origin, d)
            if t is not None and range_min <= t < best_t:
                best_t = t
                hit_name = cyl.name

        if include_floor and d[2] < -1e-9:
            t_floor = -origin[2] / d[2]
            if range_min <= t_floor < best_t:
                best_t = t_floor
                hit_name = "ground_floor"

        return best_t, hit_name

    def laser_origin_ros(self, x: float, y: float, yaw: float, z: float = 0.0) -> Vec3:
        ox, oy, oz = self.robot.laser_offset_from_footprint
        cy, sy = math.cos(yaw), math.sin(yaw)
        return (x + cy * ox - sy * oy, y + sy * ox + cy * oy, z + oz)

    def scan_2d(
        self,
        x: float,
        y: float,
        yaw: float,
        num_beams: int = 360,
        range_min: float = 0.08,
        range_max: float = 10.0,
        stamp_sec: float = 0.0,
        use_robot_laser_offset: bool = True,
        z_height: Optional[float] = None,
    ) -> LaserScanFrame:
        """Simulate a planar 360-degree LaserScan at laser_link height."""
        if use_robot_laser_offset:
            origin = self.laser_origin_ros(x, y, yaw)
        else:
            hz = self.robot.laser_offset_from_footprint[2] if z_height is None else z_height
            origin = (x, y, hz)

        angle_min = -math.pi
        angle_increment = (2.0 * math.pi) / num_beams
        angle_max = angle_min + (num_beams - 1) * angle_increment

        ranges: List[float] = []
        intensities: List[float] = []
        hit_names: List[str] = []
        pts_ros: List[Optional[Vec3]] = []
        pts_ue: List[Optional[Vec3]] = []

        for i in range(num_beams):
            beam_ang = angle_min + i * angle_increment
            world_ang = yaw + beam_ang
            dx = math.cos(world_ang)
            dy = math.sin(world_ang)
            dist, name = self.raycast_3d(
                origin,
                (dx, dy, 0.0),
                range_min=range_min,
                range_max=range_max,
                include_floor=False,
            )
            if name and dist < range_max:
                hx = origin[0] + dist * dx
                hy = origin[1] + dist * dy
                hz = origin[2]
                ranges.append(dist)
                intensities.append(100.0)
                hit_names.append(name)
                pts_ros.append((hx, hy, hz))
                pts_ue.append(ros_to_ue_point(hx, hy, hz))
            else:
                ranges.append(float("inf"))
                intensities.append(0.0)
                hit_names.append("")
                pts_ros.append(None)
                pts_ue.append(None)

        return LaserScanFrame(
            stamp_sec=stamp_sec,
            frame_id="laser_link",
            angle_min=angle_min,
            angle_max=angle_max,
            angle_increment=angle_increment,
            range_min=range_min,
            range_max=range_max,
            ranges=ranges,
            intensities=intensities,
            hit_names=hit_names,
            hit_points_ros_m=pts_ros,
            hit_points_ue_cm=pts_ue,
        )

    def scan_3d(
        self,
        x: float,
        y: float,
        yaw: float,
        num_azimuth: int = 72,
        v_angles_deg: Sequence[float] = (-15.0, -7.5, 0.0, 7.5, 15.0),
        range_min: float = 0.08,
        range_max: float = 12.0,
        stamp_sec: float = 0.0,
    ) -> Lidar3DFrame:
        """Simulate a multi-channel 3D LiDAR sweep hitting walls, piers, deck, and floor."""
        origin = self.laser_origin_ros(x, y, yaw)
        hits_ros: List[Vec3] = []
        hits_ue: List[Vec3] = []
        names: List[str] = []
        az_inc = (2.0 * math.pi) / num_azimuth

        for v_deg in v_angles_deg:
            el = math.radians(v_deg)
            ce, se = math.cos(el), math.sin(el)
            for i in range(num_azimuth):
                az = yaw - math.pi + i * az_inc
                d = (ce * math.cos(az), ce * math.sin(az), se)
                dist, name = self.raycast_3d(
                    origin, d, range_min=range_min, range_max=range_max, include_floor=True
                )
                if name and dist < range_max:
                    pt = (origin[0] + dist * d[0], origin[1] + dist * d[1], origin[2] + dist * d[2])
                    hits_ros.append(pt)
                    hits_ue.append(ros_to_ue_point(*pt))
                    names.append(name)

        return Lidar3DFrame(
            stamp_sec=stamp_sec,
            frame_id="laser_link",
            origin_ros_m=origin,
            origin_ue_cm=ros_to_ue_point(*origin),
            channels_deg=tuple(float(v) for v in v_angles_deg),
            num_azimuth=num_azimuth,
            hits_ros_m=hits_ros,
            hits_ue_cm=hits_ue,
            hit_names=names,
        )

    # -----------------------------------------------------------------------
    # Pure-Python A* Path Planning (collision-free & geo-fence compliant)
    # -----------------------------------------------------------------------

    def plan_path_astar(
        self,
        start: Point2D,
        goal: Point2D,
        resolution: float = 0.2,
        clearance_margin: float = 0.14,
    ) -> List[Point2D]:
        """Find a collision-free, geo-fence-compliant path inside the office room."""
        min_x = -0.5 * self.room_width_m + self.wall_thickness_m * 0.5
        max_x = 0.5 * self.room_width_m - self.wall_thickness_m * 0.5
        min_y = -0.5 * self.room_height_m + self.wall_thickness_m * 0.5
        max_y = 0.5 * self.room_height_m - self.wall_thickness_m * 0.5
        nx = int(round((max_x - min_x) / resolution)) + 1
        ny = int(round((max_y - min_y) / resolution)) + 1
        req_clr = self.robot.robot_radius_m + clearance_margin

        def to_cell(p: Point2D) -> Tuple[int, int]:
            ix = max(0, min(nx - 1, int(round((p[0] - min_x) / resolution))))
            iy = max(0, min(ny - 1, int(round((p[1] - min_y) / resolution))))
            return (ix, iy)

        def to_world(c: Tuple[int, int]) -> Point2D:
            return (min_x + c[0] * resolution, min_y + c[1] * resolution)

        def is_free(c: Tuple[int, int]) -> bool:
            wx, wy = to_world(c)
            if self.min_clearance_2d(wx, wy) < req_clr:
                return False
            gf = self.check_geofence(wx, wy)
            return not gf.alert

        s_cell = to_cell(start)
        g_cell = to_cell(goal)
        free_cache: Dict[Tuple[int, int], bool] = {s_cell: True, g_cell: True}

        def cell_free(c: Tuple[int, int]) -> bool:
            if c not in free_cache:
                free_cache[c] = is_free(c)
            return free_cache[c]

        open_heap: List[Tuple[float, float, Tuple[int, int]]] = [
            (math.hypot(g_cell[0] - s_cell[0], g_cell[1] - s_cell[1]), 0.0, s_cell)
        ]
        came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
        g_score: Dict[Tuple[int, int], float] = {s_cell: 0.0}
        moves = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, math.sqrt(2.0)), (1, -1, math.sqrt(2.0)),
            (-1, 1, math.sqrt(2.0)), (-1, -1, math.sqrt(2.0)),
        ]

        found = False
        while open_heap:
            _, cur_g, cur = heapq.heappop(open_heap)
            if cur == g_cell:
                found = True
                break
            if cur_g > g_score.get(cur, float("inf")) + 1e-9:
                continue
            cx, cy = cur
            for dx, dy, step_cost in moves:
                nxt = (cx + dx, cy + dy)
                if not (0 <= nxt[0] < nx and 0 <= nxt[1] < ny):
                    continue
                if not cell_free(nxt):
                    continue
                if dx != 0 and dy != 0:
                    if not (cell_free((cx + dx, cy)) and cell_free((cx, cy + dy))):
                        continue
                tentative = cur_g + step_cost
                if tentative < g_score.get(nxt, float("inf")):
                    came_from[nxt] = cur
                    g_score[nxt] = tentative
                    h = math.hypot(g_cell[0] - nxt[0], g_cell[1] - nxt[1])
                    heapq.heappush(open_heap, (tentative + h, tentative, nxt))

        if not found:
            raise RuntimeError(f"No collision-free path found from {start} to {goal}")

        path: List[Tuple[int, int]] = [g_cell]
        while path[-1] in came_from:
            path.append(came_from[path[-1]])
        path.reverse()
        world_pts = [to_world(c) for c in path]
        world_pts[0] = start
        world_pts[-1] = goal
        return world_pts


# ---------------------------------------------------------------------------
# Deterministic Patrol Kinematics & Battery Follower
# ---------------------------------------------------------------------------

class PatrolFollower:
    """Executes the full patrol route with diff-drive velocity limits, battery drain,
    Geo-Fence monitoring, and 2D LaserScan updates.
    """

    def __init__(self, world: TwinWorld, step_dt: float = 0.25) -> None:
        self.world = world
        self.step_dt = step_dt
        self.state = TwinRobotState(
            x=world.home_pose.x,
            y=world.home_pose.y,
            z=world.home_pose.z,
            yaw=world.home_pose.rpy[2],
        )

    def run_mission(self, num_beams: int = 72) -> Dict[str, Any]:
        """Execute all waypoints and return trajectory samples, telemetry, and metrics."""
        samples: List[Dict[str, Any]] = []
        min_clearance = float("inf")
        geofence_alerts = 0
        visited_beacons: List[str] = []
        speed_m_s = min(0.32, self.world.robot.max_linear_vel)

        wps = self.world.waypoints
        if not wps:
            return {
                "completed": True,
                "samples": [],
                "visited_beacons": [],
                "min_clearance_m": 0.0,
                "geofence_alerts": 0,
                "total_distance_m": 0.0,
                "final_state": self.state.to_robot_status_dict(),
            }

        self.state.mode = "patrolling"
        self.state.current_waypoint_index = 0
        self.state.active_target = wps[0].expected_target

        def record_sample(scan: LaserScanFrame) -> None:
            nonlocal min_clearance, geofence_alerts
            clr = self.world.min_clearance_2d(self.state.x, self.state.y)
            min_clearance = min(min_clearance, clr)
            gf = self.world.check_geofence(self.state.x, self.state.y)
            self.state.geofence_inside = not gf.alert
            self.state.geofence_margin_m = gf.margin_m
            if gf.alert:
                geofence_alerts += 1
            front_min = scan.min_range_in_sector(0.0, 0.45)
            self.state.min_obstacle_dist = front_min if math.isfinite(front_min) else scan.range_max
            self.state.obstacle_blocked = front_min < 0.20

            ux, uy, uz = ros_to_ue_point(self.state.x, self.state.y, self.state.z)
            samples.append({
                "t": round(self.state.sim_time_sec, 2),
                "x": round(self.state.x, 4),
                "y": round(self.state.y, 4),
                "yaw": round(self.state.yaw, 4),
                "ue_cm": [round(ux, 2), round(uy, 2), round(uz, 2)],
                "yaw_ue_deg": round(-math.degrees(self.state.yaw), 2),
                "mode": self.state.mode,
                "wp_idx": self.state.current_waypoint_index,
                "target": self.state.active_target,
                "battery_pct": round(self.state.battery_percent, 2),
                "clearance_m": round(clr, 4),
                "geofence_alert": gf.alert,
                "lidar_hits_xy": [
                    [round(p[0], 3), round(p[1], 3)]
                    for p in scan.hit_points_ros_m
                    if p is not None
                ],
            })

        # Initial sample at home
        record_sample(self.world.scan_2d(self.state.x, self.state.y, self.state.yaw, num_beams=num_beams, stamp_sec=self.state.sim_time_sec))

        for wp_idx in range(1, len(wps)):
            target_wp = wps[wp_idx]
            self.state.current_waypoint_index = wp_idx
            self.state.active_target = target_wp.expected_target
            self.state.mode = "patrolling"

            path = self.world.plan_path_astar((self.state.x, self.state.y), (target_wp.x, target_wp.y))
            for seg_pt in path[1:]:
                dx = seg_pt[0] - self.state.x
                dy = seg_pt[1] - self.state.y
                dist = math.hypot(dx, dy)
                if dist < 1e-6:
                    continue
                desired_yaw = math.atan2(dy, dx)
                yaw_diff = normalize_angle_rad(desired_yaw - self.state.yaw)
                self.state.angular_velocity = max(
                    -self.world.robot.max_angular_vel,
                    min(self.world.robot.max_angular_vel, yaw_diff / max(self.step_dt, 1e-3)),
                )
                self.state.yaw = desired_yaw
                self.state.linear_velocity = speed_m_s
                self.state.x = seg_pt[0]
                self.state.y = seg_pt[1]
                self.state.total_distance_m += dist
                dt = dist / speed_m_s
                self.state.sim_time_sec += dt
                # Synthetic battery discharge: ~0.45% per meter + gentle idle draw
                drain = 0.45 * dist + 0.02 * dt
                self.state.battery_percent = max(5.0, self.state.battery_percent - drain)
                self.state.battery_voltage = 11.1 + 1.5 * (self.state.battery_percent / 100.0)
                record_sample(
                    self.world.scan_2d(
                        self.state.x, self.state.y, self.state.yaw, num_beams=num_beams, stamp_sec=self.state.sim_time_sec
                    )
                )

            # Dwell / inspect at waypoint
            self.state.yaw = target_wp.yaw_rad
            self.state.linear_velocity = 0.0
            self.state.angular_velocity = 0.0
            if target_wp.expected_target:
                self.state.mode = "inspecting"
                if target_wp.expected_target not in visited_beacons:
                    visited_beacons.append(target_wp.expected_target)
            self.state.sim_time_sec += target_wp.dwell_sec
            record_sample(
                self.world.scan_2d(
                    self.state.x, self.state.y, self.state.yaw, num_beams=num_beams, stamp_sec=self.state.sim_time_sec
                )
            )

        self.state.mode = "idle"
        home_err = math.hypot(self.state.x - self.world.home_pose.x, self.state.y - self.world.home_pose.y)
        return {
            "completed": True,
            "samples": samples,
            "sample_count": len(samples),
            "waypoints_total": len(wps),
            "visited_beacons": visited_beacons,
            "all_beacons_visited": {"red", "green", "yellow", "blue"}.issubset(set(visited_beacons)),
            "total_distance_m": round(self.state.total_distance_m, 3),
            "sim_elapsed_sec": round(self.state.sim_time_sec, 2),
            "home_error_m": round(home_err, 4),
            "min_clearance_m": round(min_clearance if math.isfinite(min_clearance) else 0.0, 4),
            "collisions": sum(1 for s in samples if s["clearance_m"] < self.world.robot.robot_radius_m),
            "geofence_alerts": geofence_alerts,
            "final_battery_percent": round(self.state.battery_percent, 2),
            "final_state": self.state.to_robot_status_dict(),
        }
