"""Exact UE5 (cm, LH, Z-up) <-> ROS 2 REP-103 (m, RH, Z-up ENU) conversions.

Conventions verified mathematically via similarity transform S = diag(1, -1, 1):
  ROS 2 REP-103 (right-handed, meters, radians):
    +X forward, +Y left, +Z up
    +roll (X): right wing down (left wing up)
    +pitch (Y): nose down
    +yaw (Z): CCW (turn left, +X toward +Y)

  Unreal Engine 5 (left-handed, centimeters, degrees in FRotator):
    +X forward, +Y right (-Y_ros), +Z up
    +roll (X): right wing down  => roll_ue_deg  = +deg(roll_ros_rad)
    +pitch (Y): nose up         => pitch_ue_deg = -deg(pitch_ros_rad)
    +yaw (Z): CW (turn right)   => yaw_ue_deg   = -deg(yaw_ros_rad)

  Quaternion mapping (Hamilton x, y, z, w):
    f(qx, qy, qz, qw) = (-qx, +qy, -qz, +qw)
    This is both an exact ring automorphism f(q1*q2) == f(q1)*f(q2) and the exact
    rclUE/UE5 FQuat convention matching R_ue = S * R_ros * S.

  Homogeneous SE(3) 4x4 matrix mapping:
    D = diag(100, -100, 100, 1)
    M_ue  = D * M_ros * D^{-1}
    M_ros = D^{-1} * M_ue * D
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Tuple

DEFAULT_UE_SCALE = 100.0  # 1 m = 100 cm

Vec3 = Tuple[float, float, float]
QuatXYZW = Tuple[float, float, float, float]
Mat3 = Tuple[Vec3, Vec3, Vec3]
Mat4 = Tuple[
    Tuple[float, float, float, float],
    Tuple[float, float, float, float],
    Tuple[float, float, float, float],
    Tuple[float, float, float, float],
]


@dataclass(frozen=True)
class PoseROS:
    """Rigid 3D pose in ROS 2 REP-103 (meters, quaternion xyzw)."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0
    qw: float = 1.0

    @classmethod
    def from_xyz_rpy(
        cls,
        x: float = 0.0,
        y: float = 0.0,
        z: float = 0.0,
        roll: float = 0.0,
        pitch: float = 0.0,
        yaw: float = 0.0,
    ) -> "PoseROS":
        qx, qy, qz, qw = ros_euler_to_quat(roll, pitch, yaw)
        return cls(float(x), float(y), float(z), qx, qy, qz, qw)

    @property
    def position(self) -> Vec3:
        return (self.x, self.y, self.z)

    @property
    def quaternion(self) -> QuatXYZW:
        return quat_normalize((self.qx, self.qy, self.qz, self.qw))

    @property
    def rpy(self) -> Vec3:
        return ros_quat_to_euler(self.qx, self.qy, self.qz, self.qw)

    def to_dict(self) -> dict[str, object]:
        r, p, y = self.rpy
        return {
            "position_m": {"x": self.x, "y": self.y, "z": self.z},
            "orientation_xyzw": {"x": self.qx, "y": self.qy, "z": self.qz, "w": self.qw},
            "rpy_rad": {"roll": r, "pitch": p, "yaw": y},
        }


@dataclass(frozen=True)
class PoseUE:
    """Rigid 3D pose in UE5 world space (centimeters, FQuat xyzw, LH Z-up)."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0
    qw: float = 1.0

    @classmethod
    def from_xyz_rotator(
        cls,
        x_cm: float = 0.0,
        y_cm: float = 0.0,
        z_cm: float = 0.0,
        roll_deg: float = 0.0,
        pitch_deg: float = 0.0,
        yaw_deg: float = 0.0,
    ) -> "PoseUE":
        qx, qy, qz, qw = ue_rotator_to_quat(roll_deg, pitch_deg, yaw_deg)
        return cls(float(x_cm), float(y_cm), float(z_cm), qx, qy, qz, qw)

    @property
    def position_cm(self) -> Vec3:
        return (self.x, self.y, self.z)

    @property
    def quaternion(self) -> QuatXYZW:
        return quat_normalize((self.qx, self.qy, self.qz, self.qw))

    @property
    def rotator_deg(self) -> Vec3:
        return ue_quat_to_rotator(self.qx, self.qy, self.qz, self.qw)

    def to_dict(self) -> dict[str, object]:
        r, p, y = self.rotator_deg
        return {
            "location_cm": {"x": self.x, "y": self.y, "z": self.z},
            "quat_xyzw": {"x": self.qx, "y": self.qy, "z": self.qz, "w": self.qw},
            "rotator_deg": {"roll": r, "pitch": p, "yaw": y},
        }


# ---------------------------------------------------------------------------
# Low-level angle, quaternion, and linear algebra helpers (pure stdlib)
# ---------------------------------------------------------------------------

def normalize_angle_rad(angle_rad: float) -> float:
    """Wrap angle in radians to [-pi, pi)."""
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def quat_normalize(q: QuatXYZW) -> QuatXYZW:
    """Normalize quaternion (x, y, z, w) to unit length."""
    norm = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if norm < 1e-15:
        return (0.0, 0.0, 0.0, 1.0)
    inv = 1.0 / norm
    return (q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv)


def quat_conjugate(q: QuatXYZW) -> QuatXYZW:
    """Return quaternion conjugate (inverse for unit quaternion)."""
    return (-q[0], -q[1], -q[2], q[3])


def quat_multiply(a: QuatXYZW, b: QuatXYZW) -> QuatXYZW:
    """Hamilton product a * b for quaternions in (x, y, z, w) order."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quat_rotate_vector(q: QuatXYZW, v: Vec3) -> Vec3:
    """Rotate 3D vector v by unit quaternion q using SO(3) action q * (v, 0) * q*."""
    qn = quat_normalize(q)
    r = quat_multiply(quat_multiply(qn, (v[0], v[1], v[2], 0.0)), quat_conjugate(qn))
    return (r[0], r[1], r[2])


def ros_euler_to_quat(roll: float, pitch: float, yaw: float) -> QuatXYZW:
    """Convert ROS 2 ZYX Euler angles (roll X, pitch Y, yaw Z, rad) to unit (x, y, z, w)."""
    hr = 0.5 * roll
    hp = 0.5 * pitch
    hy = 0.5 * yaw
    cr, sr = math.cos(hr), math.sin(hr)
    cp, sp = math.cos(hp), math.sin(hp)
    cy, sy = math.cos(hy), math.sin(hy)
    return quat_normalize((
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ))


def ros_quat_to_euler(qx: float, qy: float, qz: float, qw: float) -> Vec3:
    """Convert ROS 2 unit quaternion (x, y, z, w) to ZYX Euler (roll, pitch, yaw) rad."""
    x, y, z, w = quat_normalize((qx, qy, qz, qw))
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (roll, pitch, yaw)


def ue_rotator_to_quat(roll_deg: float, pitch_deg: float, yaw_deg: float) -> QuatXYZW:
    """Convert UE5 FRotator (Roll, Pitch, Yaw in degrees) to UE5 FQuat (x, y, z, w).

    Exact match to UE5 FRotator::Quaternion() and to ros_to_ue_quat(ros_euler_to_quat(...)).
    """
    roll_rad, pitch_rad, yaw_rad = ue_to_ros_euler_rad(roll_deg, pitch_deg, yaw_deg)
    return ros_to_ue_quat(*ros_euler_to_quat(roll_rad, pitch_rad, yaw_rad))


def ue_quat_to_rotator(qx: float, qy: float, qz: float, qw: float) -> Vec3:
    """Convert UE5 FQuat (x, y, z, w) to UE5 FRotator (roll_deg, pitch_deg, yaw_deg)."""
    q_ros = ue_to_ros_quat(qx, qy, qz, qw)
    r, p, y = ros_quat_to_euler(*q_ros)
    return ros_to_ue_euler_deg(r, p, y)


def quat_to_matrix3(q: QuatXYZW) -> Mat3:
    """Convert unit quaternion (x, y, z, w) to 3x3 orthogonal SO(3) rotation matrix."""
    x, y, z, w = quat_normalize(q)
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
    )


def ue_rotator_to_matrix3(roll_deg: float, pitch_deg: float, yaw_deg: float) -> Mat3:
    """Build UE5 column-vector rotation matrix directly from FRotator degrees.

    Uses UE5's explicit intrinsic axes:
      Rz_ue(yaw):   +yaw rotates +X toward +Y (CW looking down +Z)
      Ry_ue(pitch): +pitch rotates +X toward +Z (nose up)
      Rx_ue(roll):  +roll rotates +Y toward -Z (right wing down)
    """
    r = math.radians(roll_deg)
    p = math.radians(pitch_deg)
    y = math.radians(yaw_deg)
    sr, cr = math.sin(r), math.cos(r)
    sp, cp = math.sin(p), math.cos(p)
    sy, cy = math.sin(y), math.cos(y)

    # Columns correspond to UE5 FRotationMatrix XAxis, YAxis, ZAxis
    return (
        (cp * cy, sr * sp * cy - cr * sy, -(cr * sp * cy + sr * sy)),
        (cp * sy, sr * sp * sy + cr * cy, cy * sr - cr * sp * sy),
        (sp, -sr * cp, cr * cp),
    )


def mat3_mul(a: Mat3, b: Mat3) -> Mat3:
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )  # type: ignore[return-value]


def mat3_transpose(m: Mat3) -> Mat3:
    return tuple(tuple(m[j][i] for j in range(3)) for i in range(3))  # type: ignore[return-value]


def mat3_det(m: Mat3) -> float:
    return (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )


def is_orthogonal(m: Mat3, tol: float = 1e-9) -> bool:
    """Return True if m^T m == I and det(m) == +1 within tol."""
    prod = mat3_mul(mat3_transpose(m), m)
    for i in range(3):
        for j in range(3):
            expected = 1.0 if i == j else 0.0
            if abs(prod[i][j] - expected) > tol:
                return False
    return abs(mat3_det(m) - 1.0) <= tol


def mat4_mul(a: Mat4, b: Mat4) -> Mat4:
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4))
        for i in range(4)
    )  # type: ignore[return-value]


def mat4_apply_point(m: Mat4, p: Vec3) -> Vec3:
    x, y, z = p
    return (
        m[0][0] * x + m[0][1] * y + m[0][2] * z + m[0][3],
        m[1][0] * x + m[1][1] * y + m[1][2] * z + m[1][3],
        m[2][0] * x + m[2][1] * y + m[2][2] * z + m[2][3],
    )


def mat4_inverse_rigid(m: Mat4) -> Mat4:
    """Exact inverse for a rigid SE(3) 4x4 matrix [[R, t], [0, 1]]."""
    r = (
        (m[0][0], m[0][1], m[0][2]),
        (m[1][0], m[1][1], m[1][2]),
        (m[2][0], m[2][1], m[2][2]),
    )
    rt = mat3_transpose(r)
    t = (m[0][3], m[1][3], m[2][3])
    t_inv = tuple(-sum(rt[i][k] * t[k] for k in range(3)) for i in range(3))
    return (
        (rt[0][0], rt[0][1], rt[0][2], t_inv[0]),
        (rt[1][0], rt[1][1], rt[1][2], t_inv[1]),
        (rt[2][0], rt[2][1], rt[2][2], t_inv[2]),
        (0.0, 0.0, 0.0, 1.0),
    )


def matrix4_max_abs_diff(a: Mat4, b: Mat4) -> float:
    return max(abs(a[i][j] - b[i][j]) for i in range(4) for j in range(4))


# ---------------------------------------------------------------------------
# Public ROS 2 <-> UE5 converters
# ---------------------------------------------------------------------------

def ros_to_ue_point(x: float, y: float, z: float, scale: float = DEFAULT_UE_SCALE) -> Vec3:
    """Convert ROS 2 point (m, RH ENU) to UE5 location (cm, LH Z-up)."""
    return (float(x) * scale, -float(y) * scale, float(z) * scale)


def ue_to_ros_point(x_cm: float, y_cm: float, z_cm: float, scale: float = DEFAULT_UE_SCALE) -> Vec3:
    """Convert UE5 location (cm, LH Z-up) to ROS 2 point (m, RH ENU)."""
    inv = 1.0 / scale
    return (float(x_cm) * inv, -float(y_cm) * inv, float(z_cm) * inv)


def ros_to_ue_vector(x: float, y: float, z: float, scale: float = DEFAULT_UE_SCALE) -> Vec3:
    """Convert ROS 2 free vector (m) to UE5 vector (cm)."""
    return ros_to_ue_point(x, y, z, scale=scale)


def ue_to_ros_vector(x_cm: float, y_cm: float, z_cm: float, scale: float = DEFAULT_UE_SCALE) -> Vec3:
    """Convert UE5 free vector (cm) to ROS 2 vector (m)."""
    return ue_to_ros_point(x_cm, y_cm, z_cm, scale=scale)


def ros_to_ue_linear_velocity(vx: float, vy: float, vz: float, scale: float = DEFAULT_UE_SCALE) -> Vec3:
    """Convert ROS 2 linear velocity (m/s) to UE5 linear velocity (cm/s)."""
    return ros_to_ue_vector(vx, vy, vz, scale=scale)


def ue_to_ros_linear_velocity(
    vx_cm_s: float, vy_cm_s: float, vz_cm_s: float, scale: float = DEFAULT_UE_SCALE
) -> Vec3:
    """Convert UE5 linear velocity (cm/s) to ROS 2 linear velocity (m/s)."""
    return ue_to_ros_vector(vx_cm_s, vy_cm_s, vz_cm_s, scale=scale)


def ros_to_ue_angular_velocity_rad(wx: float, wy: float, wz: float) -> Vec3:
    """Convert ROS 2 axial angular velocity (rad/s) into UE5 SO(3) matrix basis (rad/s).

    Because det(S) = -1 for reflection S = diag(1, -1, 1), skew(w_ue) = S * skew(w_ros) * S
    yields w_ue = (-wx, +wy, -wz).
    """
    return (-float(wx), float(wy), -float(wz))


def ue_to_ros_angular_velocity_rad(wx_ue: float, wy_ue: float, wz_ue: float) -> Vec3:
    """Inverse of ros_to_ue_angular_velocity_rad."""
    return (-float(wx_ue), float(wy_ue), -float(wz_ue))


def ros_to_ue_angular_rate_deg(wx_rad_s: float, wy_rad_s: float, wz_rad_s: float) -> Vec3:
    """Convert ROS 2 body Euler rates (rad/s) to UE5 FRotator rates (dRoll, dPitch, dYaw deg/s)."""
    return (
        math.degrees(float(wx_rad_s)),
        -math.degrees(float(wy_rad_s)),
        -math.degrees(float(wz_rad_s)),
    )


def ue_to_ros_angular_rate_deg(droll_deg_s: float, dpitch_deg_s: float, dyaw_deg_s: float) -> Vec3:
    """Convert UE5 FRotator rates (deg/s) back to ROS 2 Euler rates (rad/s)."""
    return (
        math.radians(float(droll_deg_s)),
        -math.radians(float(dpitch_deg_s)),
        -math.radians(float(dyaw_deg_s)),
    )


def ros_to_ue_euler_deg(roll_rad: float, pitch_rad: float, yaw_rad: float) -> Vec3:
    """Convert ROS 2 RPY (radians) to UE5 FRotator (roll_deg, pitch_deg, yaw_deg)."""
    return (
        math.degrees(float(roll_rad)),
        -math.degrees(float(pitch_rad)),
        -math.degrees(float(yaw_rad)),
    )


def ue_to_ros_euler_rad(roll_deg: float, pitch_deg: float, yaw_deg: float) -> Vec3:
    """Convert UE5 FRotator (roll_deg, pitch_deg, yaw_deg) to ROS 2 RPY (radians)."""
    return (
        math.radians(float(roll_deg)),
        -math.radians(float(pitch_deg)),
        -math.radians(float(yaw_deg)),
    )


def ros_to_ue_quat(qx: float, qy: float, qz: float, qw: float) -> QuatXYZW:
    """Convert ROS 2 quaternion (x, y, z, w) to UE5 FQuat (x, y, z, w).

    Applies f(x, y, z, w) = (-x, +y, -z, +w) — an exact quaternion automorphism matching
    R_ue = S * R_ros * S and rclUE's ROS2ConvertUtils quaternion conversion.
    """
    x, y, z, w = quat_normalize((float(qx), float(qy), float(qz), float(qw)))
    return (-x, y, -z, w)


def ue_to_ros_quat(qx: float, qy: float, qz: float, qw: float) -> QuatXYZW:
    """Convert UE5 FQuat (x, y, z, w) to ROS 2 quaternion (x, y, z, w)."""
    x, y, z, w = quat_normalize((float(qx), float(qy), float(qz), float(qw)))
    return (-x, y, -z, w)


def ros_to_ue_pose(pose: PoseROS, scale: float = DEFAULT_UE_SCALE) -> PoseUE:
    """Convert full PoseROS to PoseUE."""
    ux, uy, uz = ros_to_ue_point(pose.x, pose.y, pose.z, scale=scale)
    qx, qy, qz, qw = ros_to_ue_quat(pose.qx, pose.qy, pose.qz, pose.qw)
    return PoseUE(ux, uy, uz, qx, qy, qz, qw)


def ue_to_ros_pose(pose: PoseUE, scale: float = DEFAULT_UE_SCALE) -> PoseROS:
    """Convert full PoseUE to PoseROS."""
    rx, ry, rz = ue_to_ros_point(pose.x, pose.y, pose.z, scale=scale)
    qx, qy, qz, qw = ue_to_ros_quat(pose.qx, pose.qy, pose.qz, pose.qw)
    return PoseROS(rx, ry, rz, qx, qy, qz, qw)


def ros_pose_to_matrix4(pose: PoseROS) -> Mat4:
    """Convert PoseROS to 4x4 homogeneous SE(3) matrix in meters."""
    r = quat_to_matrix3(pose.quaternion)
    return (
        (r[0][0], r[0][1], r[0][2], pose.x),
        (r[1][0], r[1][1], r[1][2], pose.y),
        (r[2][0], r[2][1], r[2][2], pose.z),
        (0.0, 0.0, 0.0, 1.0),
    )


def ue_pose_to_matrix4(pose: PoseUE) -> Mat4:
    """Convert PoseUE to 4x4 homogeneous SE(3) matrix in centimeters."""
    r = quat_to_matrix3(pose.quaternion)
    return (
        (r[0][0], r[0][1], r[0][2], pose.x),
        (r[1][0], r[1][1], r[1][2], pose.y),
        (r[2][0], r[2][1], r[2][2], pose.z),
        (0.0, 0.0, 0.0, 1.0),
    )


def ros_to_ue_matrix4(m_ros: Mat4, scale: float = DEFAULT_UE_SCALE) -> Mat4:
    """Similarity-transform SE(3) 4x4 matrix from ROS 2 (m, RH) to UE5 (cm, LH).

    D = diag(scale, -scale, scale, 1), M_ue = D * M_ros * D^{-1}.
    """
    d = (scale, -scale, scale, 1.0)
    return tuple(
        tuple(m_ros[i][j] * d[i] / d[j] for j in range(4))
        for i in range(4)
    )  # type: ignore[return-value]


def ue_to_ros_matrix4(m_ue: Mat4, scale: float = DEFAULT_UE_SCALE) -> Mat4:
    """Similarity-transform SE(3) 4x4 matrix from UE5 (cm, LH) to ROS 2 (m, RH)."""
    inv_d = (1.0 / scale, -1.0 / scale, 1.0 / scale, 1.0)
    return tuple(
        tuple(m_ue[i][j] * inv_d[i] / inv_d[j] for j in range(4))
        for i in range(4)
    )  # type: ignore[return-value]
