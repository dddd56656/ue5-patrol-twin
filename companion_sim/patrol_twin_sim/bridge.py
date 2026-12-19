"""Pure-stdlib TCP/UDP JSON-lines mock rclUE/Colosseum telemetry bridge.

Defaults strictly to loopback (127.0.0.1) so tests and local dry-runs work safely
without UE5 Editor, ROS 2 DDS, or external network access.
"""

from __future__ import annotations

import json
import socket
import socketserver
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

from .coords import PoseROS, ros_to_ue_pose
from .world_twin import EDUCATIONAL_DISCLAIMER, LaserScanFrame, TwinRobotState, TwinWorld

LOOPBACK_HOSTS = frozenset({"127.0.0.1", "localhost", "::1"})


def _ensure_loopback(host: str, allow_non_loopback: bool = False) -> None:
    if not allow_non_loopback and host not in LOOPBACK_HOSTS:
        raise ValueError(
            f"Refusing non-loopback bind/connect host {host!r} without allow_non_loopback=True"
        )


def build_telemetry_packet(
    world: TwinWorld,
    state: TwinRobotState,
    scan: Optional[LaserScanFrame] = None,
    num_beams: int = 36,
    seq: int = 0,
) -> Dict[str, Any]:
    """Build a strict RFC 8259 JSON-serializable telemetry packet matching ROS 2 topics."""
    if scan is None:
        scan = world.scan_2d(
            state.x,
            state.y,
            state.yaw,
            num_beams=num_beams,
            stamp_sec=state.sim_time_sec,
        )
    front_min = scan.min_range_in_sector(0.0, 0.45)
    state.min_obstacle_dist = front_min if front_min < float("inf") else scan.range_max
    state.obstacle_blocked = front_min < 0.20

    gf = world.check_geofence(state.x, state.y)
    state.geofence_inside = not gf.alert
    state.geofence_margin_m = gf.margin_m

    return {
        "schema_version": "1.0",
        "bridge": "mock_rclUE_colosseum_jsonl",
        "seq": seq,
        "world_name": world.world_name,
        "coord_frame_meta": {
            "ros_frame": "map",
            "ros_convention": "REP-103 (m, RH, Z-up ENU)",
            "ue5_convention": "UE5 (cm, LH, Z-up: +X fwd, +Y right, +Z up)",
            "scale_ros_to_ue": 100.0,
        },
        "disclaimer": EDUCATIONAL_DISCLAIMER,
        "/odom": state.to_odom_dict(),
        "/scan": scan.to_ros_dict(strict_json=True),
        "/robot_status": state.to_robot_status_dict(),
        "/twin/geofence": gf.to_dict(),
        "/twin/defects": [d.to_dict() for d in world.defects],
    }


def run_dry_run(
    world: Optional[TwinWorld] = None,
    num_beams: int = 36,
) -> Dict[str, Any]:
    """Single-shot deterministic JSON dump matching /odom, /scan, /robot_status, and defects."""
    w = world or TwinWorld.load()
    st = TwinRobotState(
        sim_time_sec=1.25,
        x=w.home_pose.x,
        y=w.home_pose.y,
        z=w.home_pose.z,
        yaw=w.home_pose.rpy[2],
        mode="patrolling",
        active_target="red",
        current_waypoint_index=1,
    )
    pkt = build_telemetry_packet(w, st, num_beams=num_beams, seq=1)
    # Verify strict JSON round-trip (no NaN/Infinity)
    encoded = json.dumps(pkt, ensure_ascii=False, allow_nan=False)
    return json.loads(encoded)


class _ReusableTCPServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


class TwinTCPBridgeServer:
    """Thread-safe localhost JSON-lines TCP bridge mimicking rclUE/Colosseum IPC."""

    def __init__(
        self,
        world: TwinWorld,
        host: str = "127.0.0.1",
        port: int = 0,
        num_beams: int = 36,
        allow_non_loopback: bool = False,
    ) -> None:
        _ensure_loopback(host, allow_non_loopback=allow_non_loopback)
        self.world = world
        self.num_beams = num_beams
        self.state = TwinRobotState(
            x=world.home_pose.x,
            y=world.home_pose.y,
            z=world.home_pose.z,
            yaw=world.home_pose.rpy[2],
            mode="idle",
        )
        self._lock = threading.Lock()
        self._seq = 0
        self._server: Optional[_ReusableTCPServer] = None
        self._thread: Optional[threading.Thread] = None
        self._bind_host = host
        self._bind_port = port

    @property
    def address(self) -> Tuple[str, int]:
        if self._server is None:
            raise RuntimeError("Server is not started")
        host, port = self._server.server_address[:2]
        return (str(host), int(port))

    def _next_packet(self) -> Dict[str, Any]:
        with self._lock:
            self._seq += 1
            return build_telemetry_packet(
                self.world, self.state, num_beams=self.num_beams, seq=self._seq
            )

    def _handle_command(self, cmd: Dict[str, Any]) -> Dict[str, Any]:
        action = str(cmd.get("cmd", "")).lower()
        with self._lock:
            if action == "set_cmd_vel":
                vx = float(cmd.get("vx", 0.0))
                omega = float(cmd.get("omega", 0.0))
                if self.state.estop_active:
                    self.state.linear_velocity = 0.0
                    self.state.angular_velocity = 0.0
                    return {"ack": True, "cmd": action, "status": "blocked_by_estop"}
                self.state.linear_velocity = max(-0.35, min(0.35, vx))
                self.state.angular_velocity = max(-1.2, min(1.2, omega))
                self.state.mode = "teleop"
                dt = float(cmd.get("dt", 0.1))
                self.state.sim_time_sec += max(0.0, dt)
                self.state.x += self.state.linear_velocity * dt * _cos(self.state.yaw)
                self.state.y += self.state.linear_velocity * dt * _sin(self.state.yaw)
                self.state.yaw += self.state.angular_velocity * dt
                return {
                    "ack": True,
                    "cmd": action,
                    "ue5_pose": ros_to_ue_pose(
                        PoseROS.from_xyz_rpy(self.state.x, self.state.y, self.state.z, yaw=self.state.yaw)
                    ).to_dict(),
                }
            if action == "estop":
                active = bool(cmd.get("active", True))
                self.state.estop_active = active
                if active:
                    self.state.linear_velocity = 0.0
                    self.state.angular_velocity = 0.0
                    self.state.mode = "emergency_stop"
                else:
                    self.state.mode = "idle"
                return {"ack": True, "cmd": action, "estop_active": active}
            if action == "get_state":
                self._seq += 1
                return {
                    "ack": True,
                    "cmd": action,
                    "telemetry": build_telemetry_packet(
                        self.world, self.state, num_beams=self.num_beams, seq=self._seq
                    ),
                }
            if action == "stream":
                count = max(1, min(20, int(cmd.get("count", 3))))
                frames = []
                for _ in range(count):
                    self._seq += 1
                    self.state.sim_time_sec += 0.05
                    frames.append(
                        build_telemetry_packet(
                            self.world, self.state, num_beams=self.num_beams, seq=self._seq
                        )
                    )
                return {"ack": True, "cmd": action, "frames": frames}
            return {"ack": False, "cmd": action, "error": f"unknown command: {action!r}"}

    def start(self) -> "TwinTCPBridgeServer":
        bridge = self

        class Handler(socketserver.StreamRequestHandler):
            def handle(self) -> None:
                # Immediately push one initial telemetry JSON-line frame on connect
                hello = bridge._next_packet()
                self.wfile.write((json.dumps(hello, allow_nan=False) + "\n").encode("utf-8"))
                self.wfile.flush()
                while True:
                    raw = self.rfile.readline(65536)
                    if not raw:
                        break
                    line = raw.decode("utf-8", errors="replace").strip()
                    if not line:
                        continue
                    try:
                        payload = json.loads(line)
                    except json.JSONDecodeError as exc:
                        resp = {"ack": False, "error": f"invalid_json: {exc.msg}"}
                    else:
                        if isinstance(payload, dict) and payload.get("cmd") == "stream":
                            count = max(1, min(20, int(payload.get("count", 3))))
                            for _ in range(count):
                                pkt = bridge._next_packet()
                                self.wfile.write((json.dumps(pkt, allow_nan=False) + "\n").encode("utf-8"))
                            self.wfile.flush()
                            continue
                        resp = bridge._handle_command(payload) if isinstance(payload, dict) else {"ack": False, "error": "expected_object"}
                    self.wfile.write((json.dumps(resp, allow_nan=False) + "\n").encode("utf-8"))
                    self.wfile.flush()

        self._server = _ReusableTCPServer((self._bind_host, self._bind_port), Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def __enter__(self) -> "TwinTCPBridgeServer":
        return self.start()

    def __exit__(self, *_: object) -> None:
        self.stop()


def _cos(x: float) -> float:
    import math
    return math.cos(x)


def _sin(x: float) -> float:
    import math
    return math.sin(x)


def tcp_loopback_test(world: Optional[TwinWorld] = None, stream_count: int = 3) -> Dict[str, Any]:
    """Run an end-to-end localhost ephemeral-port TCP JSON-lines loopback verification."""
    w = world or TwinWorld.load()
    received_frames: List[Dict[str, Any]] = []
    acks: List[Dict[str, Any]] = []

    with TwinTCPBridgeServer(w, host="127.0.0.1", port=0, num_beams=36) as srv:
        host, port = srv.address
        with socket.create_connection((host, port), timeout=3.0) as sock:
            rfile = sock.makefile("r", encoding="utf-8")
            # 1. Initial telemetry frame pushed on connect
            received_frames.append(json.loads(rfile.readline()))

            # 2. Send velocity command
            sock.sendall((json.dumps({"cmd": "set_cmd_vel", "vx": 0.25, "omega": 0.1, "dt": 0.2}) + "\n").encode("utf-8"))
            acks.append(json.loads(rfile.readline()))

            # 3. Request telemetry stream
            sock.sendall((json.dumps({"cmd": "stream", "count": stream_count}) + "\n").encode("utf-8"))
            for _ in range(stream_count):
                received_frames.append(json.loads(rfile.readline()))

            # 4. Trigger e-stop & verify velocity blocked, then pull final state snapshot
            sock.sendall((json.dumps({"cmd": "estop", "active": True}) + "\n").encode("utf-8"))
            acks.append(json.loads(rfile.readline()))
            sock.sendall((json.dumps({"cmd": "set_cmd_vel", "vx": 0.3, "omega": 0.0}) + "\n").encode("utf-8"))
            acks.append(json.loads(rfile.readline()))
            sock.sendall((json.dumps({"cmd": "get_state"}) + "\n").encode("utf-8"))
            final_state_ack = json.loads(rfile.readline())
            rfile.close()

    final_pkt = final_state_ack.get("telemetry", received_frames[-1])
    return {
        "mode": "tcp",
        "ok": (
            len(received_frames) == 1 + stream_count
            and acks[0].get("ack") is True
            and acks[1].get("estop_active") is True
            and acks[2].get("status") == "blocked_by_estop"
            and final_state_ack.get("ack") is True
            and final_pkt["/robot_status"]["estop_active"] is True
        ),
        "frames_received": len(received_frames),
        "topics_present": sorted(k for k in received_frames[0].keys() if k.startswith("/")),
        "acks": acks,
        "last_status": final_pkt["/robot_status"],
        "last_ue5_pose": final_pkt["/odom"]["ue5_pose_cm_lh"],
    }


def udp_loopback_test(world: Optional[TwinWorld] = None) -> Dict[str, Any]:
    """Run an end-to-end localhost ephemeral-port UDP JSON telemetry loopback check."""
    w = world or TwinWorld.load()
    st = TwinRobotState(x=w.home_pose.x, y=w.home_pose.y, yaw=w.home_pose.rpy[2], mode="patrolling")
    pkt = build_telemetry_packet(w, st, num_beams=24, seq=1)
    payload = json.dumps(pkt, allow_nan=False).encode("utf-8")

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rx, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as tx:
        rx.bind(("127.0.0.1", 0))
        rx.settimeout(2.0)
        port = rx.getsockname()[1]
        tx.sendto(payload, ("127.0.0.1", port))
        data, addr = rx.recvfrom(65535)

    decoded = json.loads(data.decode("utf-8"))
    return {
        "mode": "udp",
        "ok": decoded.get("seq") == 1 and "/odom" in decoded and "/scan" in decoded and "/robot_status" in decoded,
        "bytes_transferred": len(data),
        "from_host": addr[0],
        "topics_present": sorted(k for k in decoded.keys() if k.startswith("/")),
    }
