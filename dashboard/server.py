import argparse
import asyncio
from collections import deque
from contextlib import asynccontextmanager
import json
import math
import os
from pathlib import Path
import select
import socket
import struct
import sys
import threading
import time
from typing import Any
import urllib.error
import urllib.request

from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
import numpy as np
import uvicorn

DASHBOARD_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = DASHBOARD_DIR.parent
BRIDGE_SRC = PROJECT_ROOT / "ros2_ws" / "src" / "rover2wd_bridge"
if str(BRIDGE_SRC) not in sys.path:
    sys.path.insert(0, str(BRIDGE_SRC))

from rover2wd_bridge.fallback_mapper import (
    CorrelativeScanMatcher2D,
    FallbackOccupancyMapper as BresenhamOccupancyMapper,
    FrontierExplorer2D,
    KeyframeSubmapSLAM,
    PoseEkfSE2,
    wrap_angle_pi,
)
from rover2wd_bridge.mock_rover_sim import MockRoverSim
from rover2wd_bridge.protocol_codec import (
    AUX_SENS_L0X_REAR,
    AUX_SENS_US_FRONT,
    AUX_SENS_US_REAR,
    CMD_FLAG_360_SCAN_SPIN,
    CMD_FLAG_ESTOP,
    CMD_FLAG_EXPLICIT_MODE,
    CMD_FLAG_ZERO_ODOM,
    MODE_ANIMAL,
    MODE_AUTO_MAP,
    MODE_BENCH_TEST,
    MODE_ESTOP,
    MODE_HIGH_SPEED_SCURVE,
    MODE_MANUAL,
    MODE_ROS2_NAV,
    MODE_SEMI_AUTO_ASSIST,
    MODE_TABLE,
    ROVER2WD_TOF_CELLS_4X4,
    ROVER2WD_TOF_CELLS_8X8,
    ROVER2WD_TOF_INVALID_MM,
    ROVER2WD_UDP_CMD_PORT,
    ROVER2WD_UDP_TELEM_PORT,
    STATUS_360_SPIN_ACTIVE,
    STATUS_ENC_DUAL,
    STATUS_ESPNOW_READY,
    STATUS_ESTOP_ACTIVE,
    STATUS_IMU_OK,
    STATUS_MAG_OK,
    STATUS_TOF_OK,
    STATUS_USE_MAG,
    TUNE_FLAG_I2C_1MHZ,
    TUNE_FLAG_INVERT_LEFT,
    TUNE_FLAG_INVERT_RIGHT,
    TUNE_FLAG_SINGLE_ENC,
    TUNE_FLAG_USE_MAG,
    PcToRoverCmd,
    PcToRoverTuning,
    RoverToAuxSensors,
    RoverToPcTelemetry,
    RoverToS3Telemetry,
    RoverToS3TofGrid,
    SerialPacketFramer,
    decode_packet,
    rover2wd_crc16,
)
from rover2wd_bridge.serial_transport import (
    find_preferred_rover_serial_port,
    list_rover_serial_ports,
    open_rover_serial,
)
from rover2wd_bridge.tof_processing import TofFrustumProjector, TofProjectionResult
from rover2wd_bridge.tof_3d_scanner import Tof3DScanner
from rover2wd_bridge.udp_bridge_node import FallbackReturnHomeController, tuning_json_to_packet

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import OccupancyGrid, Odometry
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Float32MultiArray, String, UInt8
    from std_srvs.srv import SetBool, Trigger
    RCLPY_AVAILABLE = True
except ImportError:
    RCLPY_AVAILABLE = False

try:
    from rclpy.action import ActionClient
    from nav2_msgs.action import NavigateToPose
    NAV2_ACTION_AVAILABLE = True
except ImportError:
    NAV2_ACTION_AVAILABLE = False

MAX_LINEAR_VEL_MPS = 0.95
MAX_ANGULAR_VEL_RADPS = 4.20
CMD_WATCHDOG_S = 0.50

MODE_NAMES: dict[int, str] = {
    MODE_MANUAL: "MANUAL",
    MODE_HIGH_SPEED_SCURVE: "HIGH_SPEED_SCURVE",
    MODE_SEMI_AUTO_ASSIST: "SEMI_AUTO_ASSIST",
    MODE_ROS2_NAV: "ROS2_NAV",
    MODE_BENCH_TEST: "BENCH_TEST",
    MODE_TABLE: "TABLE",
    MODE_AUTO_MAP: "AUTO_MAP",
    MODE_ANIMAL: "ANIMAL",
    MODE_ESTOP: "ESTOP",
}

MODE_NAME_TO_ID: dict[str, int] = {
    "MANUAL": MODE_MANUAL,
    "SCURVE": MODE_HIGH_SPEED_SCURVE,
    "HIGH_SPEED_SCURVE": MODE_HIGH_SPEED_SCURVE,
    "SEMI_AUTO": MODE_SEMI_AUTO_ASSIST,
    "SEMI_AUTO_ASSIST": MODE_SEMI_AUTO_ASSIST,
    "EYES_CLOSED": MODE_SEMI_AUTO_ASSIST,
    "ROS2_NAV": MODE_ROS2_NAV,
    "AUTO_NAV": MODE_ROS2_NAV,
    "BENCH_TEST": MODE_BENCH_TEST,
    "TABLE": MODE_TABLE,
    "AUTO_MAP": MODE_AUTO_MAP,
    "MAP": MODE_AUTO_MAP,
    "ANIMAL": MODE_ANIMAL,
    "PET": MODE_ANIMAL,
    "CREATURE": MODE_ANIMAL,
    "ESTOP": MODE_ESTOP,
}


def quat_to_rpy_rad(w: float, x: float, y: float, z: float) -> tuple[float, float, float]:
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi * 0.5, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (roll, pitch, yaw)


def rpy_to_quat(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(0.5 * roll), math.sin(0.5 * roll)
    cp, sp = math.cos(0.5 * pitch), math.sin(0.5 * pitch)
    cy, sy = math.cos(0.5 * yaw), math.sin(0.5 * yaw)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def parse_mode_value(raw_mode: Any) -> int:
    if isinstance(raw_mode, str):
        upper = raw_mode.strip().upper()
        if upper in MODE_NAME_TO_ID:
            return MODE_NAME_TO_ID[upper]
        return int(upper)
    val = int(raw_mode)
    if val not in MODE_NAMES:
        raise ValueError(f"Unsupported mode value: {val}")
    return val


def tuning_packet_to_dict(pkt: PcToRoverTuning) -> dict[str, Any]:
    return {
        "max_pwm_pct": pkt.max_pwm_pct,
        "left_trim_pct": pkt.left_trim_pct,
        "right_trim_pct": pkt.right_trim_pct,
        "scurve_kp": round(pkt.scurve_kp, 3),
        "tof_pitch_deg": round(pkt.tof_pitch_deg, 2),
        "wheel_separation_m": round(pkt.wheel_separation_m, 4),
        "encoder_slots": pkt.encoder_slots,
        "emergency_stop_mm": pkt.emergency_stop_mm,
        "use_magnetometer": bool(pkt.flags & TUNE_FLAG_USE_MAG),
        "single_encoder": bool(pkt.flags & TUNE_FLAG_SINGLE_ENC),
        "i2c_1mhz": bool(pkt.flags & TUNE_FLAG_I2C_1MHZ),
        "invert_left": bool(pkt.flags & TUNE_FLAG_INVERT_LEFT),
        "invert_right": bool(pkt.flags & TUNE_FLAG_INVERT_RIGHT),
    }


def collect_host_stats() -> dict[str, Any]:
    try:
        import psutil
        return {
            "cpu_percent": psutil.cpu_percent(interval=None),
            "memory_percent": psutil.virtual_memory().percent,
        }
    except Exception:
        return {}


class SharedDashboardState:
    def __init__(self, runtime_mode: str, rover_ip: str, serial_port: str | None = None) -> None:
        self.lock = threading.Lock()
        self.runtime_mode = runtime_mode
        self.rover_ip = rover_ip
        self.serial_port = serial_port
        self.connected = False
        self.seq = 0
        self.timestamp_ms = 0
        self.last_rx_monotonic = 0.0

        self.pose_x = 0.0
        self.pose_y = 0.0
        self.pose_yaw = 0.0
        self.linear_vel_mps = 0.0
        self.angular_vel_radps = 0.0
        self.accel_x_mps2 = 0.0
        self.accel_y_mps2 = 0.0
        self.gyro_z_radps = 0.0

        self.mode = MODE_MANUAL
        self.status_flags = 0
        self.wifi_channel = 1
        self.espnow_ready = False
        self.enc_left_ticks = 0
        self.enc_right_ticks = 0
        self.pwm_left_permille = 0
        self.pwm_right_permille = 0
        self.imu_roll_deg = 0.0
        self.imu_pitch_deg = 0.0
        self.imu_yaw_deg = 0.0
        self.imu_quat = (1.0, 0.0, 0.0, 0.0)
        self.surfel_count = 0
        self.battery_mv = 7800
        self.imu_addr = "0x68"
        self.mag_addr = "0x0D"

        self.tof_resolution = ROVER2WD_TOF_CELLS_8X8
        self.tof_mm: list[int] = [ROVER2WD_TOF_INVALID_MM] * ROVER2WD_TOF_CELLS_8X8
        self.left_clear_mm = ROVER2WD_TOF_INVALID_MM
        self.center_clear_mm = ROVER2WD_TOF_INVALID_MM
        self.right_clear_mm = ROVER2WD_TOF_INVALID_MM
        self.rear_mm = ROVER2WD_TOF_INVALID_MM
        self.side_left_mm = ROVER2WD_TOF_INVALID_MM
        self.side_right_mm = ROVER2WD_TOF_INVALID_MM
        self.aux_sensor_mask = 0
        self.aux_cliff_mask = 0

        self.breadcrumbs: deque[tuple[float, float]] = deque(maxlen=400)
        self.nav_goal: dict[str, Any] | None = None
        self.recovery_state: str = "IDLE"
        self.tuning = PcToRoverTuning()
        self.tof_yaw_deg = 0.0
        self.map_source = "fallback"

        self.slam_grid: dict[str, Any] | None = None
        self.fallback_grid: dict[str, Any] | None = None

    def maybe_append_breadcrumb_locked(self, x: float, y: float) -> None:
        if not self.breadcrumbs:
            self.breadcrumbs.append((round(x, 3), round(y, 3)))
            return
        lx, ly = self.breadcrumbs[-1]
        if math.hypot(x - lx, y - ly) >= 0.035:
            self.breadcrumbs.append((round(x, 3), round(y, 3)))

    def snapshot_telemetry(self) -> dict[str, Any]:
        with self.lock:
            now = time.monotonic()
            link_alive = self.connected and ((now - self.last_rx_monotonic) < 2.0)
            flags = self.status_flags
            grid_dim = 4 if self.tof_resolution == ROVER2WD_TOF_CELLS_4X4 else 8
            return {
                "type": "telemetry",
                "runtime_mode": self.runtime_mode,
                "rover_ip": self.rover_ip,
                "serial_port": self.serial_port,
                "connected": link_alive,
                "seq": self.seq,
                "timestamp_ms": self.timestamp_ms,
                "pose": {
                    "x": round(self.pose_x, 4),
                    "y": round(self.pose_y, 4),
                    "yaw": round(self.pose_yaw, 4),
                    "yaw_deg": round(math.degrees(self.pose_yaw), 2),
                },
                "velocity": {
                    "linear_mps": round(self.linear_vel_mps, 4),
                    "angular_radps": round(self.angular_vel_radps, 4),
                },
                "mode": self.mode,
                "mode_name": MODE_NAMES.get(self.mode, f"MODE_{self.mode}"),
                "status_flags": flags,
                "status": {
                    "tof_ok": bool(flags & STATUS_TOF_OK),
                    "imu_ok": bool(flags & STATUS_IMU_OK),
                    "mag_ok": bool(flags & STATUS_MAG_OK),
                    "use_mag": bool(flags & STATUS_USE_MAG),
                    "espnow_ready": self.espnow_ready,
                    "enc_dual": bool(flags & STATUS_ENC_DUAL),
                    "estop_active": bool(flags & STATUS_ESTOP_ACTIVE) or self.mode == MODE_ESTOP,
                    "spin_360_active": bool(flags & STATUS_360_SPIN_ACTIVE),
                },
                "wifi_channel": self.wifi_channel,
                "espnow_ready": self.espnow_ready,
                "encoders": {
                    "left_ticks": self.enc_left_ticks,
                    "right_ticks": self.enc_right_ticks,
                },
                "pwm": {
                    "left_permille": self.pwm_left_permille,
                    "right_permille": self.pwm_right_permille,
                },
                "imu_rpy_deg": {
                    "roll": round(self.imu_roll_deg, 2),
                    "pitch": round(self.imu_pitch_deg, 2),
                    "yaw": round(self.imu_yaw_deg, 2),
                },
                "imu_quat": {
                    "w": round(self.imu_quat[0], 5),
                    "x": round(self.imu_quat[1], 5),
                    "y": round(self.imu_quat[2], 5),
                    "z": round(self.imu_quat[3], 5),
                },
                "surfel_count": self.surfel_count,
                "battery_mv": self.battery_mv,
                "imu_addr": self.imu_addr,
                "mag_addr": self.mag_addr,
                "tof_resolution": self.tof_resolution,
                "tof_grid_dim": grid_dim,
                "tof_mm": list(self.tof_mm[: grid_dim * grid_dim]),
                "clearance_mm": {
                    "left": self.left_clear_mm,
                    "center": self.center_clear_mm,
                    "right": self.right_clear_mm,
                    "front_us": self.side_left_mm,
                    "rear": self.rear_mm,
                },
                "aux_sensors": {
                    "front_us_mm": self.side_left_mm,
                    "rear_mm": self.rear_mm,
                    "side_left_mm": self.side_left_mm,
                    "side_right_mm": self.side_right_mm,
                    "sensor_mask": self.aux_sensor_mask,
                    "cliff_mask": self.aux_cliff_mask,
                },
                "breadcrumbs": list(self.breadcrumbs),
                "nav_goal": dict(self.nav_goal) if self.nav_goal is not None else None,
                "recovery_state": self.recovery_state,
                "tuning": tuning_packet_to_dict(self.tuning),
                "tof_yaw_deg": round(float(self.tof_yaw_deg), 1),
                "map_source": self.map_source,
            }

    def snapshot_map(self) -> dict[str, Any]:
        with self.lock:
            requested = self.map_source
            slam_avail = self.slam_grid is not None
            if requested == "slam" and self.slam_grid is not None:
                chosen = dict(self.slam_grid)
                active_source = "slam"
            elif self.fallback_grid is not None:
                chosen = dict(self.fallback_grid)
                active_source = "fallback"
            else:
                chosen = {
                    "width": 200,
                    "height": 200,
                    "resolution": 0.04,
                    "origin": {"x": -4.0, "y": -4.0},
                    "stats": {"unknown": 40000, "free": 0, "occupied": 0},
                    "data": [-1] * 40000,
                }
                active_source = "fallback"

            chosen["type"] = "map"
            chosen["source"] = active_source
            chosen["requested_source"] = requested
            chosen["slam_available"] = slam_avail
            return chosen


class LanDiscoveryResponder:
    """Responds to UDP ROVER2WD_DISCOVER probes so mobile/web clients auto-connect."""

    def __init__(
        self,
        state: SharedDashboardState,
        http_port: int = 8080,
        discovery_port: int | None = 14552,
    ) -> None:
        self.state = state
        self.http_port = int(http_port)
        self.discovery_port = discovery_port
        self.bound_port: int | None = None
        self._sock: socket.socket | None = None

    def open(self) -> None:
        if self.discovery_port is None:
            return
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            sock.setblocking(False)
            sock.bind(("0.0.0.0", int(self.discovery_port)))
            self.bound_port = int(sock.getsockname()[1])
            self._sock = sock
        except OSError:
            try:
                sock.close()
            except Exception:
                pass
            self._sock = None
            self.bound_port = None

    def poll(self) -> None:
        if self._sock is None:
            return
        for _ in range(8):
            try:
                raw, addr = self._sock.recvfrom(256)
            except (BlockingIOError, OSError):
                break
            if not raw.startswith(b"ROVER2WD_DISCOVER"):
                continue
            with self.state.lock:
                rover_ip = self.state.rover_ip
                rover_connected = self.state.connected
                runtime_mode = self.state.runtime_mode
            reply = json.dumps(
                {
                    "service": "rover2wd_dashboard",
                    "http_port": self.http_port,
                    "vio_port": 8443,
                    "rover_ip": rover_ip,
                    "rover_connected": rover_connected,
                    "runtime_mode": runtime_mode,
                }
            ).encode("utf-8")
            try:
                self._sock.sendto(reply, addr)
            except OSError:
                pass

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            except Exception:
                pass
            self._sock = None
        self.bound_port = None


class StandaloneUdpRuntime:
    def __init__(
        self,
        state: SharedDashboardState,
        rover_ip: str,
        cmd_port: int = ROVER2WD_UDP_CMD_PORT,
        telem_port: int = ROVER2WD_UDP_TELEM_PORT,
        enable_sim: bool = False,
        enable_serial: bool = False,
        serial_port: str | None = None,
        serial_baud: int = 115200,
        auto_serial: bool = False,
    ) -> None:
        self.state = state
        self.enable_sim = enable_sim
        self.enable_serial = enable_serial
        self.serial_port_cfg = serial_port or "auto"
        self.serial_baud = int(serial_baud)
        self._auto_serial = bool(auto_serial and not enable_sim and not enable_serial)
        self._live_rover_ip = rover_ip
        self._base_cmd_port = int(cmd_port)
        self._base_telem_port = int(telem_port)
        self.rover_ip = "127.0.0.1" if enable_sim else rover_ip
        self.cmd_port = int(cmd_port)
        self.telem_port = int(telem_port)

        self.ekf = PoseEkfSE2()
        self.scan_matcher = CorrelativeScanMatcher2D()
        self.tof_yaw_deg = 0.0
        self.scanner_3d = Tof3DScanner(tof_yaw_deg=self.tof_yaw_deg)
        self.frontier_explorer = FrontierExplorer2D()
        self.kf_slam = KeyframeSubmapSLAM(
            distance_interval_m=0.75,
            yaw_interval_rad=0.90,
            settle_sec=0.08 if enable_sim else 0.50,
            sweep_target_rad=math.pi * (0.85 if enable_sim else 1.15),
            sweep_w_radps=2.30 if enable_sim else 1.05,
            sweep_timeout_sec=2.1 if enable_sim else 4.8,
        )
        self._pose_history: deque[tuple[float, float, float, float]] = deque(maxlen=40)
        self._kf_3d_frames: list[tuple[tuple[int, ...], int, float, float, float, float, float, float, float]] = []
        self._last_nonkf_3d_pose: tuple[float, float, float] | None = None
        self._last_rover_mode: int | None = None
        self._last_rover_estop: bool = False
        self._auto_map_dwell_until = 0.0
        self._auto_map_complete = False
        self.projector = TofFrustumProjector(mount_yaw_deg=self.tof_yaw_deg)
        self._serial_pause_until = 0.0
        self.mapper = BresenhamOccupancyMapper(
            resolution_m=0.04,
            width_cells=200,
            height_cells=200,
            origin_x_m=-4.0,
            origin_y_m=-4.0,
            log_odds_hit=0.85,
            log_odds_miss=-0.35,
            log_odds_min=-4.0,
            log_odds_max=4.0,
        )
        self.goal_ctrl = FallbackReturnHomeController(mapper=self.mapper)

        self._io_lock = threading.Lock()
        self._cmd_lock = threading.Lock()
        self._cmd_seq = 0
        self._desired_mode = MODE_MANUAL
        self._estop_latched = False
        self._pending_spin_pulse = 0
        self._pending_zero_odom_pulse = 0
        self._pending_mode_burst = 0
        self._pending_tuning_resend = 0
        self._trailing_stop_packets = 0
        self._was_driving = False
        self._explicit_mode_ts = 0.0
        self._explicit_tuning_ts = 0.0
        self._last_handshake_ts = 0.0
        self._open_monotonic = time.monotonic()
        self._manual_vel = (0.0, 0.0)
        self._manual_permille = (0, 0)
        self._semi_auto_permille = (0, 0)
        self._last_drive_input_ts = 0.0
        self._last_pkt_ts_ms: int | None = None
        self._last_integ_pose: tuple[float, float, float] | None = None
        self._stationary_skip_counter: int = 0
        self._prev_rover_spin_active = False
        self._latest_proj: TofProjectionResult | None = None
        self._scan_integrate_counter = 0

        self._rx_sock: socket.socket | None = None
        self._tx_sock: socket.socket | None = None
        self._serial_conn: Any = None
        self._serial_framer = SerialPacketFramer()
        self._http_framer = SerialPacketFramer()
        self._http_rx_queue: deque[Any] = deque(maxlen=64)
        self._http_cmd_queue: deque[bytes] = deque(maxlen=8)
        self._http_link_ip: str | None = None
        self._http_link_role: str = ""
        self._last_udp_rx_mono: float = 0.0
        self._s3_telem: RoverToS3Telemetry | None = None
        self._s3_grid: RoverToS3TofGrid | None = None
        self._s3_last_telem_seq: int | None = None
        self._s3_last_grid_seq: int | None = None
        self._pc_last_telem_seq: int | None = None
        self._enc_left_state: list[int | None] = [None, 0]
        self._enc_right_state: list[int | None] = [None, 0]
        self._resolved_target_ip: str | None = None
        self._last_resolve_try: float = 0.0
        self.sim: MockRoverSim | None = None

    def _open_serial_port(self, requested_port: str | None = None) -> tuple[bool, str]:
        target = (requested_port or self.serial_port_cfg or "auto").strip()
        if target.lower() in ("", "auto"):
            target = find_preferred_rover_serial_port() or ""
        if not target:
            return False, "No USB-UART rover serial port found"
        try:
            self._serial_conn = open_rover_serial(target, self.serial_baud)
            self._serial_framer.reset()
            with self.state.lock:
                self.state.serial_port = target
                self.state.runtime_mode = "serial_live"
            return True, f"Serial connected on {target}"
        except Exception as exc:
            self._serial_conn = None
            return False, f"Failed opening {target}: {exc}"

    def open(self) -> None:
        self._open_monotonic = time.monotonic()
        if not self.enable_sim:
            try:
                socket.inet_aton(self._live_rover_ip)
                self._http_link_ip = self._live_rover_ip
            except OSError:
                self._http_link_ip = None

        rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        rx.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        bind_host = "127.0.0.1" if self.enable_sim else "0.0.0.0"
        rx.bind((bind_host, self.telem_port))
        rx.setblocking(False)
        self.telem_port = rx.getsockname()[1]
        self._rx_sock = rx

        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        tx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        tx.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        tx.setblocking(False)
        self._tx_sock = tx
        self._resolved_target_ip = None
        self._last_resolve_try = 0.0

        if self.enable_serial:
            self._open_serial_port()

        if self.enable_sim:
            self.sim = MockRoverSim(
                cmd_host="127.0.0.1",
                cmd_port=self.cmd_port,
                telem_host="127.0.0.1",
                telem_port=self.telem_port,
                physics_rate_hz=60.0,
                telem_rate_hz=25.0,
            )
            self.cmd_port = self.sim.cmd_port
            self.sim.start()

        self._refresh_fallback_grid_state()

    def close(self) -> None:
        if self.sim is not None:
            self.sim.stop()
            self.sim = None
        if self._serial_conn is not None:
            try:
                self._serial_conn.close()
            except Exception:
                pass
            self._serial_conn = None
        self._serial_framer.reset()
        self._http_framer.reset()
        self._http_rx_queue.clear()
        self._http_cmd_queue.clear()
        self._http_link_ip = None
        self._http_link_role = ""
        self._last_udp_rx_mono = 0.0
        self._s3_telem = None
        self._s3_grid = None
        self._s3_last_telem_seq = None
        self._s3_last_grid_seq = None
        self._pc_last_telem_seq = None
        self._enc_left_state = [None, 0]
        self._enc_right_state = [None, 0]
        for sock in (self._rx_sock, self._tx_sock):
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
        self._rx_sock = None
        self._tx_sock = None

    def _send_packet(self, payload: bytes) -> None:
        if self._serial_conn is not None:
            try:
                self._serial_conn.write(payload)
                return
            except Exception:
                try:
                    self._serial_conn.close()
                except Exception:
                    pass
                self._serial_conn = None
                with self.state.lock:
                    self.state.connected = False
                return
        self._send_udp(payload)
        if (
            not self.enable_sim
            and self._http_link_ip
            and (time.monotonic() - self._last_udp_rx_mono) >= 0.9
        ):
            self._http_cmd_queue.append(payload)

    def ingest_http_bytes(self, raw: bytes, source_ip: str, role: str = "") -> int:
        if not raw:
            return 0
        pkts = self._http_framer.feed(raw)
        if pkts:
            with self._io_lock:
                if not self.enable_sim and source_ip:
                    self._http_link_ip = source_ip
                    self._http_link_role = role or self._http_link_role
                    self.rover_ip = source_ip
                    self._live_rover_ip = source_ip
                    self._resolved_target_ip = source_ip
                for pkt in pkts:
                    self._http_rx_queue.append(pkt)
        return len(pkts)

    @staticmethod
    def _unwrap_enc_lo(pair: list[int | None], val_lo: int) -> int:
        prev = pair[0]
        total = int(pair[1] or 0)
        if prev is not None:
            delta = ((int(val_lo) - prev + 0x8000) & 0xFFFF) - 0x8000
            total += delta
        pair[0] = int(val_lo)
        pair[1] = total
        return total

    def _build_pc_from_s3(self, s3_t: RoverToS3Telemetry, now: float) -> RoverToPcTelemetry:
        g = self._s3_grid
        yaw_rad = wrap_angle_pi(math.radians(s3_t.yaw_cdeg * 0.01))
        roll_rad = math.radians(g.roll_cdeg * 0.01) if g is not None else 0.0
        pitch_rad = math.radians(g.pitch_cdeg * 0.01) if g is not None else 0.0
        qw, qx, qy, qz = rpy_to_quat(roll_rad, pitch_rad, yaw_rad)
        enc_l = self._unwrap_enc_lo(self._enc_left_state, g.enc_left_ticks_lo) if g is not None else int(self._enc_left_state[1] or 0)
        enc_r = self._unwrap_enc_lo(self._enc_right_state, g.enc_right_ticks_lo) if g is not None else int(self._enc_right_state[1] or 0)
        ang_radps = math.radians(s3_t.angular_vel_dps10 * 0.1)
        tof_res = (g.resolution if g.resolution in (16, 64) else 64) if g is not None else 64
        tof_cells = g.tof_mm() if g is not None else [ROVER2WD_TOF_INVALID_MM] * 64
        return RoverToPcTelemetry(
            seq=s3_t.seq,
            timestamp_ms=int(now * 1000.0) & 0xFFFFFFFF,
            mode=s3_t.mode,
            status_flags=s3_t.status_flags,
            wifi_channel=s3_t.wifi_channel,
            tof_resolution=tof_res,
            odom_x_m=s3_t.x_mm * 0.001,
            odom_y_m=s3_t.y_mm * 0.001,
            odom_yaw_rad=yaw_rad,
            linear_vel_mps=s3_t.linear_vel_mms * 0.001,
            angular_vel_radps=ang_radps,
            enc_left_ticks=enc_l,
            enc_right_ticks=enc_r,
            pwm_left_permille=0,
            pwm_right_permille=0,
            quat_w=qw,
            quat_x=qx,
            quat_y=qy,
            quat_z=qz,
            gyro_x_radps=0.0,
            gyro_y_radps=0.0,
            gyro_z_radps=ang_radps,
            accel_x_mps2=0.0,
            accel_y_mps2=0.0,
            accel_z_mps2=9.80665,
            battery_mv=s3_t.battery_mv,
            imu_i2c_addr=g.imu_i2c_addr if g is not None else 0,
            mag_i2c_addr=g.mag_i2c_addr if g is not None else 0,
            tof_mm=tof_cells,
        )

    def _resolve_dest_ip(self) -> str:
        host = self.rover_ip
        try:
            socket.inet_aton(host)
            return host
        except OSError:
            pass
        now = time.monotonic()
        if (now - self._last_resolve_try) >= 3.0:
            self._last_resolve_try = now
            try:
                self._resolved_target_ip = socket.gethostbyname(host)
            except OSError:
                self._resolved_target_ip = None
        return self._resolved_target_ip or "255.255.255.255"

    def _send_udp(self, payload: bytes) -> None:
        sock = self._rx_sock if (not self.enable_sim and self._rx_sock is not None) else self._tx_sock
        if sock is None:
            return
        try:
            sock.sendto(payload, (self._resolve_dest_ip(), self.cmd_port))
        except OSError:
            pass

    def _refresh_fallback_grid_state(self) -> None:
        grid_data = self.mapper.get_occupancy_grid()
        unknown_cnt, free_cnt, occ_cnt = self.mapper.count_cell_states()
        with self.state.lock:
            self.state.fallback_grid = {
                "width": self.mapper.width_cells,
                "height": self.mapper.height_cells,
                "resolution": self.mapper.resolution_m,
                "origin": {"x": self.mapper.origin_x_m, "y": self.mapper.origin_y_m},
                "stats": {"unknown": unknown_cnt, "free": free_cnt, "occupied": occ_cnt},
                "data": grid_data,
            }

    def release_serial(self, pause_seconds: float = 90.0) -> None:
        with self._io_lock:
            self._serial_pause_until = time.monotonic() + max(1.0, float(pause_seconds))
            if self._serial_conn is not None:
                try:
                    self._serial_conn.close()
                except Exception:
                    pass
                self._serial_conn = None
            with self.state.lock:
                self.state.serial_port = None
                if self.state.runtime_mode == "serial_live":
                    self.state.connected = False

    def poll_rx(self) -> None:
        with self._io_lock:
            self._poll_rx_locked()

    def _poll_rx_locked(self) -> None:
        now = time.monotonic()
        if (
            self._auto_serial
            and not self.enable_sim
            and self._serial_conn is None
            and now >= self._serial_pause_until
            and (now - self._open_monotonic) >= 2.0
            and (self.state.last_rx_monotonic == 0.0 or (now - self.state.last_rx_monotonic) > 2.5)
        ):
            if find_preferred_rover_serial_port():
                self.enable_serial = True
                self._open_serial_port()
            elif self.enable_serial:
                self.enable_serial = False
                with self.state.lock:
                    self.state.serial_port = None
                    self.state.runtime_mode = "udp_live"

        if (
            self.enable_serial
            and self._serial_conn is None
            and now >= self._serial_pause_until
            and (now - self._last_handshake_ts) >= 1.5
        ):
            self._open_serial_port()

        latest_pkt: RoverToPcTelemetry | None = None
        latest_aux: tuple[int, int, int, int, int] | None = None
        sender_ip: str | None = None
        s3_updated = False
        from_http_only = False

        def _accept_decoded(pkt_obj: Any, src_ip: str | None, is_udp: bool, is_http: bool) -> None:
            nonlocal latest_pkt, latest_aux, sender_ip, s3_updated, from_http_only
            if isinstance(pkt_obj, RoverToAuxSensors):
                latest_aux = (
                    pkt_obj.rear_mm,
                    pkt_obj.side_left_mm,
                    pkt_obj.side_right_mm,
                    pkt_obj.sensor_mask,
                    pkt_obj.cliff_mask,
                )
            elif isinstance(pkt_obj, RoverToS3TofGrid):
                self._s3_grid = pkt_obj
                s3_updated = True
                if src_ip:
                    sender_ip = src_ip
            elif isinstance(pkt_obj, RoverToS3Telemetry):
                self._s3_telem = pkt_obj
                s3_updated = True
                if src_ip:
                    sender_ip = src_ip
            elif isinstance(pkt_obj, RoverToPcTelemetry):
                latest_pkt = pkt_obj
                from_http_only = is_http and not is_udp
                if src_ip:
                    sender_ip = src_ip
            if is_udp:
                self._last_udp_rx_mono = now

        if self._rx_sock is not None:
            for _ in range(32):
                try:
                    raw, addr = self._rx_sock.recvfrom(1024)
                except BlockingIOError:
                    break
                except OSError:
                    break
                try:
                    decoded = decode_packet(raw, verify_crc=True)
                except ValueError:
                    continue
                _accept_decoded(decoded, addr[0], is_udp=True, is_http=False)

        if self._serial_conn is not None:
            try:
                n_avail = int(getattr(self._serial_conn, "in_waiting", 0) or 0)
                if n_avail > 0:
                    chunk = self._serial_conn.read(min(n_avail, 4096))
                    for pkt in self._serial_framer.feed(chunk):
                        _accept_decoded(pkt, None, is_udp=False, is_http=False)
            except Exception:
                try:
                    self._serial_conn.close()
                except Exception:
                    pass
                self._serial_conn = None

        while self._http_rx_queue:
            _accept_decoded(self._http_rx_queue.popleft(), self._http_link_ip, is_udp=False, is_http=True)

        if latest_pkt is None and s3_updated and self._s3_telem is not None:
            latest_pkt = self._build_pc_from_s3(self._s3_telem, now)
            from_http_only = (self._serial_conn is None) and ((now - self._last_udp_rx_mono) >= 0.9)

        if latest_aux is not None:
            with self.state.lock:
                self.state.rear_mm, self.state.side_left_mm, self.state.side_right_mm, self.state.aux_sensor_mask, self.state.aux_cliff_mask = latest_aux
                px_aux = self.state.pose_x
                py_aux = self.state.pose_y
                pyaw_aux = self.state.pose_yaw
                lin_aux = abs(self.state.linear_vel_mps)
                ang_aux = abs(self.state.angular_vel_radps)
            if lin_aux >= 0.025 or ang_aux >= 0.12:
                self.mapper.integrate_ultrasonic_pair(
                    px_aux,
                    py_aux,
                    pyaw_aux,
                    latest_aux[1],
                    latest_aux[0],
                    latest_aux[3],
                    latest_aux[4],
                )

        if latest_pkt is None:
            return

        if not self.enable_sim and sender_ip:
            if not self._http_link_ip:
                self._http_link_ip = sender_ip
            if sender_ip != self.rover_ip:
                self.rover_ip = sender_ip
                self._live_rover_ip = sender_ip
                self._resolved_target_ip = sender_ip
                with self.state.lock:
                    self.state.rover_ip = sender_ip

        grid_seq_now = self._s3_grid.seq if (s3_updated and self._s3_grid is not None) else None
        if from_http_only and not s3_updated and self._pc_last_telem_seq == latest_pkt.seq:
            with self.state.lock:
                self.state.connected = True
                self.state.last_rx_monotonic = now
            return
        if (
            from_http_only
            and s3_updated
            and self._s3_telem is not None
            and self._s3_last_telem_seq == self._s3_telem.seq
            and self._s3_last_grid_seq == grid_seq_now
        ):
            with self.state.lock:
                self.state.connected = True
                self.state.last_rx_monotonic = now
            return

        if s3_updated and self._s3_telem is not None:
            self._s3_last_telem_seq = self._s3_telem.seq
            self._s3_last_grid_seq = grid_seq_now
        elif not s3_updated:
            self._pc_last_telem_seq = latest_pkt.seq

        if self._last_pkt_ts_ms is None:
            dt = 0.04
        else:
            delta_ms = (latest_pkt.timestamp_ms - self._last_pkt_ts_ms) & 0xFFFFFFFF
            dt = max(0.005, min(0.25, delta_ms * 0.001))
        self._last_pkt_ts_ms = latest_pkt.timestamp_ms

        roll_rad, pitch_rad, quat_yaw_rad = quat_to_rpy_rad(
            latest_pkt.quat_w,
            latest_pkt.quat_x,
            latest_pkt.quat_y,
            latest_pkt.quat_z,
        )
        roll_deg_cur = math.degrees(roll_rad)
        pitch_deg_cur = math.degrees(pitch_rad)
        pose_x, pose_y, pose_yaw = self.ekf.step(
            dt=dt,
            wheel_linear_vel_mps=latest_pkt.linear_vel_mps,
            wheel_angular_vel_radps=latest_pkt.angular_vel_radps,
            imu_gyro_z_radps=latest_pkt.gyro_z_radps,
            imu_yaw_rad=quat_yaw_rad,
            odom_x_m=latest_pkt.odom_x_m,
            odom_y_m=latest_pkt.odom_y_m,
            odom_yaw_rad=latest_pkt.odom_yaw_rad,
        )
        self._pose_history.append((now, pose_x, pose_y, pose_yaw))
        tof_x, tof_y, tof_yaw = self._lookup_delayed_pose(now - 0.060, pose_x, pose_y, pose_yaw)

        active_cells = latest_pkt.active_tof_cells()
        proj = self.projector.project(
            active_cells,
            tof_resolution=latest_pkt.tof_resolution,
            roll_deg=roll_deg_cur,
            pitch_deg=pitch_deg_cur,
        )
        self._latest_proj = proj

        moved_enough = (
            self._last_integ_pose is None
            or math.hypot(tof_x - self._last_integ_pose[0], tof_y - self._last_integ_pose[1]) >= 0.015
            or abs(wrap_angle_pi(tof_yaw - self._last_integ_pose[2])) >= 0.030
            or abs(latest_pkt.linear_vel_mps) >= 0.03
            or abs(latest_pkt.angular_vel_radps) >= 0.12
        )
        self._stationary_skip_counter = 0 if moved_enough else (self._stationary_skip_counter + 1)
        allow_map_fuse = moved_enough

        yaw_rad_off = math.radians(self.tof_yaw_deg)
        tof_pitch_cur = self.state.tuning.tof_pitch_deg
        with self.state.lock:
            occ_grid_cur = self.state.fallback_grid

        with self._cmd_lock:
            kf_state = self.kf_slam.state
            desired_mode_now = self._desired_mode

        if kf_state == "SETTLE":
            fuse_3d_now = False
        elif kf_state == "SWEEP":
            fuse_3d_now = False
            with self._cmd_lock:
                if self.kf_slam.state == "SWEEP":
                    self.kf_slam.accumulate_scan(
                        tof_x,
                        tof_y,
                        tof_yaw,
                        proj.scan_ranges,
                        proj.angle_min,
                        proj.angle_increment,
                        proj.range_min,
                        min(proj.range_max, 1.80),
                        sensor_offset_x_m=0.050 * math.cos(yaw_rad_off),
                        sensor_offset_y_m=0.050 * math.sin(yaw_rad_off),
                    )
                    if len(self._kf_3d_frames) < 56:
                        self._kf_3d_frames.append((
                            tuple(int(v) for v in active_cells),
                            int(latest_pkt.tof_resolution),
                            tof_x,
                            tof_y,
                            tof_yaw,
                            roll_deg_cur,
                            pitch_deg_cur,
                            tof_pitch_cur,
                            dt,
                        ))
        else:
            if allow_map_fuse:
                self._last_integ_pose = (tof_x, tof_y, tof_yaw)
                self.mapper.integrate_scan(
                    pose_x_m=tof_x,
                    pose_y_m=tof_y,
                    pose_yaw_rad=tof_yaw,
                    ranges=proj.scan_ranges,
                    angle_min_rad=proj.angle_min,
                    angle_increment_rad=proj.angle_increment,
                    range_min_m=proj.range_min,
                    range_max_m=min(proj.range_max, 1.80),
                    sensor_offset_x_m=0.050 * math.cos(yaw_rad_off),
                    sensor_offset_y_m=0.050 * math.sin(yaw_rad_off),
                )
            kf_step_due = allow_map_fuse and (
                self._last_nonkf_3d_pose is None
                or math.hypot(tof_x - self._last_nonkf_3d_pose[0], tof_y - self._last_nonkf_3d_pose[1]) >= 0.40
                or abs(wrap_angle_pi(tof_yaw - self._last_nonkf_3d_pose[2])) >= 0.55
            )
            fuse_3d_now = bool(kf_step_due and desired_mode_now != MODE_AUTO_MAP)
            if fuse_3d_now:
                self._last_nonkf_3d_pose = (tof_x, tof_y, tof_yaw)

        scan3d_res = self.scanner_3d.process_frame(
            tof_mm=active_cells,
            tof_resolution=latest_pkt.tof_resolution,
            pose_x_m=tof_x,
            pose_y_m=tof_y,
            pose_yaw_rad=tof_yaw,
            roll_deg=roll_deg_cur,
            pitch_deg=pitch_deg_cur,
            tof_pitch_deg=tof_pitch_cur,
            linear_vel_mps=latest_pkt.linear_vel_mps,
            angular_vel_radps=latest_pkt.angular_vel_radps,
            gyro_xyz_radps=(latest_pkt.gyro_x_radps, latest_pkt.gyro_y_radps, latest_pkt.gyro_z_radps),
            accel_xyz_mps2=(latest_pkt.accel_x_mps2, latest_pkt.accel_y_mps2, latest_pkt.accel_z_mps2),
            dt_sec=dt,
            occ_grid=occ_grid_cur,
            fuse_into_map=fuse_3d_now,
        )
        if fuse_3d_now:
            for x0, y0, x1, y1 in scan3d_res.get("wall_segments", ()):
                self.mapper.integrate_wall_segment(x0, y0, x1, y1, weight=0.18)

        self._scan_integrate_counter += 1
        if self._scan_integrate_counter % 5 == 0:
            self._refresh_fallback_grid_state()

        spin_now = bool(latest_pkt.status_flags & STATUS_360_SPIN_ACTIVE)
        rover_estop_now = bool(latest_pkt.status_flags & STATUS_ESTOP_ACTIVE) or (latest_pkt.mode == MODE_ESTOP)
        clear_nav_from_s3 = False
        with self._cmd_lock:
            driving_now = (now - self._last_drive_input_ts) <= CMD_WATCHDOG_S
            s3_mode_changed = (
                self._last_rover_mode is not None
                and latest_pkt.mode != self._last_rover_mode
            )
            s3_estop_changed = rover_estop_now != self._last_rover_estop
            explicit_settled = (self._last_rover_mode == self._desired_mode) and ((now - self._explicit_mode_ts) > 0.25)
            allow_rover_sync = (self._pending_mode_burst == 0) and (explicit_settled or ((now - self._explicit_mode_ts) > 1.20))
            if allow_rover_sync:
                if s3_estop_changed or s3_mode_changed:
                    self._desired_mode = latest_pkt.mode
                    self._estop_latched = rover_estop_now
                    self.goal_ctrl.cancel()
                    self.kf_slam.reset(pose_x, pose_y, pose_yaw)
                    self._kf_3d_frames.clear()
                    clear_nav_from_s3 = True
                elif (
                    (self._prev_rover_spin_active and not spin_now)
                    or (not self.goal_ctrl.active and self.kf_slam.state == "IDLE" and not driving_now)
                ):
                    self._desired_mode = latest_pkt.mode
                    self._estop_latched = rover_estop_now
            self._last_rover_mode = latest_pkt.mode
            self._last_rover_estop = rover_estop_now
            self._prev_rover_spin_active = spin_now
        if clear_nav_from_s3:
            with self.state.lock:
                self.state.nav_goal = None

        with self.state.lock:
            self.state.connected = True
            self.state.last_rx_monotonic = now
            self.state.seq = latest_pkt.seq
            self.state.timestamp_ms = latest_pkt.timestamp_ms
            self.state.pose_x = pose_x
            self.state.pose_y = pose_y
            self.state.pose_yaw = pose_yaw
            self.state.linear_vel_mps = latest_pkt.linear_vel_mps
            self.state.angular_vel_radps = latest_pkt.angular_vel_radps
            self.state.accel_x_mps2 = latest_pkt.accel_x_mps2
            self.state.accel_y_mps2 = latest_pkt.accel_y_mps2
            self.state.gyro_z_radps = latest_pkt.gyro_z_radps
            self.state.mode = latest_pkt.mode
            self.state.status_flags = latest_pkt.status_flags
            self.state.wifi_channel = latest_pkt.wifi_channel
            self.state.espnow_ready = bool(latest_pkt.status_flags & STATUS_ESPNOW_READY)
            self.state.enc_left_ticks = latest_pkt.enc_left_ticks
            self.state.enc_right_ticks = latest_pkt.enc_right_ticks
            self.state.pwm_left_permille = latest_pkt.pwm_left_permille
            self.state.pwm_right_permille = latest_pkt.pwm_right_permille
            self.state.imu_roll_deg = math.degrees(roll_rad)
            self.state.imu_pitch_deg = math.degrees(pitch_rad)
            self.state.imu_yaw_deg = math.degrees(quat_yaw_rad)
            self.state.imu_quat = (latest_pkt.quat_w, latest_pkt.quat_x, latest_pkt.quat_y, latest_pkt.quat_z)
            self.state.surfel_count = len(self.scanner_3d.surfel_map.surfels)
            self.state.battery_mv = latest_pkt.battery_mv
            self.state.imu_addr = f"0x{latest_pkt.imu_i2c_addr:02X}"
            self.state.mag_addr = f"0x{latest_pkt.mag_i2c_addr:02X}"
            self.state.tof_resolution = latest_pkt.tof_resolution
            self.state.tof_mm = list(active_cells)
            self.state.left_clear_mm = proj.left_clear_mm
            self.state.center_clear_mm = proj.min_front_mm
            self.state.right_clear_mm = proj.right_clear_mm
            self.state.recovery_state = self.goal_ctrl.recovery_state
            if (now - self._explicit_tuning_ts) > 0.60:
                if latest_pkt.status_flags & STATUS_USE_MAG:
                    self.state.tuning.flags |= TUNE_FLAG_USE_MAG
                else:
                    self.state.tuning.flags &= ~TUNE_FLAG_USE_MAG
            self.state.maybe_append_breadcrumb_locked(pose_x, pose_y)

    def transmit_tick(self) -> None:
        with self.state.lock:
            px = self.state.pose_x
            py = self.state.pose_y
            pyaw = self.state.pose_yaw
            lin_meas = self.state.linear_vel_mps
            ang_meas = self.state.angular_vel_radps
            ax_meas = self.state.accel_x_mps2
            ay_meas = self.state.accel_y_mps2
            gz_meas = self.state.gyro_z_radps
            front_us_mm = self.state.side_left_mm
            rear_mm = self.state.rear_mm
            aux_mask = self.state.aux_sensor_mask
            cliff_mask = self.state.aux_cliff_mask
            estop_mm = self.state.tuning.emergency_stop_mm
            link_alive = self.state.connected and ((time.monotonic() - self.state.last_rx_monotonic) < 2.0)

        clear_goal = False
        pkt: PcToRoverCmd | None = None
        now = time.monotonic()

        with self._cmd_lock:
            driving_active = (now - self._last_drive_input_ts) <= CMD_WATCHDOG_S
            if self._was_driving and not driving_active:
                self._trailing_stop_packets = 2
            self._was_driving = driving_active

            flags = 0
            lin_v = 0.0
            ang_w = 0.0
            thr_pm = 0
            str_pm = 0
            should_send = False

            if self._estop_latched or self._desired_mode == MODE_ESTOP:
                mode = MODE_ESTOP
                flags |= CMD_FLAG_ESTOP
                if self._pending_mode_burst > 0:
                    flags |= CMD_FLAG_EXPLICIT_MODE
                if self._pending_mode_burst > 0 or driving_active or self._trailing_stop_packets > 0:
                    should_send = True
                    if self._pending_mode_burst > 0:
                        self._pending_mode_burst -= 1
                    if self._trailing_stop_packets > 0:
                        self._trailing_stop_packets -= 1
            else:
                mode = self._desired_mode
                if self._pending_mode_burst > 0:
                    flags |= CMD_FLAG_EXPLICIT_MODE
                    should_send = True
                    self._pending_mode_burst -= 1
                if self._pending_spin_pulse > 0:
                    flags |= CMD_FLAG_360_SCAN_SPIN
                    self._pending_spin_pulse -= 1
                    should_send = True
                if self._pending_zero_odom_pulse > 0:
                    flags |= CMD_FLAG_ZERO_ODOM
                    self._pending_zero_odom_pulse -= 1
                    should_send = True

                if self.goal_ctrl.active and mode == MODE_ROS2_NAV:
                    lin_v, ang_w, arrived = self.goal_ctrl.compute_cmd(
                        px,
                        py,
                        pyaw,
                        self._latest_proj,
                        mapper=self.mapper,
                        front_us_mm=front_us_mm,
                        rear_mm=rear_mm,
                        aux_sensor_mask=aux_mask,
                        cliff_mask=cliff_mask,
                        emergency_stop_mm=estop_mm,
                        now_s=now,
                        linear_vel_mps=lin_meas,
                        angular_vel_radps=ang_meas,
                        accel_x_mps2=ax_meas,
                        accel_y_mps2=ay_meas,
                        gyro_z_radps=gz_meas,
                    )
                    should_send = True
                    if arrived:
                        clear_goal = True
                        self._trailing_stop_packets = 2
                elif mode == MODE_SEMI_AUTO_ASSIST and driving_active:
                    thr_pm, str_pm = self._semi_auto_permille
                    lin_v = (thr_pm / 1000.0) * MAX_LINEAR_VEL_MPS
                    ang_w = (str_pm / 1000.0) * MAX_ANGULAR_VEL_RADPS
                    should_send = True
                elif mode == MODE_AUTO_MAP and link_alive:
                    kf_frames_to_commit: list[tuple[tuple[int, ...], int, float, float, float, float, float, float, float]] | None = None
                    kf_shift = (0.0, 0.0, 0.0, 0.0, 0.0)
                    if self.kf_slam.state in ("SETTLE", "SWEEP"):
                        lin_kf, ang_kf, kf_status = self.kf_slam.step_cmd(pyaw, now)
                        if kf_status == "READY":
                            corr_x, corr_y, corr_yaw, matched_kf = self.kf_slam.register_and_reset(
                                self.mapper, self.scan_matcher, self.ekf, px, py, pyaw, now
                            )
                            dyaw_kf = wrap_angle_pi(corr_yaw - pyaw)
                            kf_shift = (px, py, corr_x, corr_y, dyaw_kf)
                            kf_frames_to_commit = list(self._kf_3d_frames)
                            self._kf_3d_frames.clear()
                            self._last_integ_pose = (corr_x, corr_y, corr_yaw)
                            self._auto_map_dwell_until = now + 0.12
                            lin_v, ang_w = (0.0, 0.0)
                            self._trailing_stop_packets = 2
                        else:
                            lin_v, ang_w = lin_kf, ang_kf
                        should_send = True
                    elif self.kf_slam.needs_keyframe(px, py, pyaw, now) and (
                        self.kf_slam.keyframe_count == 0
                        or not self.goal_ctrl.active
                        or math.hypot(px - self.kf_slam.last_kf_x, py - self.kf_slam.last_kf_y) >= self.kf_slam.distance_interval_m
                    ):
                        self.goal_ctrl.cancel()
                        clear_goal = True
                        self._kf_3d_frames.clear()
                        self.kf_slam.begin_sweep(px, py, pyaw, now)
                        lin_v, ang_w = (0.0, 0.0)
                        should_send = True
                    elif self.goal_ctrl.active:
                        lin_v, ang_w, arrived = self.goal_ctrl.compute_cmd(
                            px,
                            py,
                            pyaw,
                            self._latest_proj,
                            mapper=self.mapper,
                            front_us_mm=front_us_mm,
                            rear_mm=rear_mm,
                            aux_sensor_mask=aux_mask,
                            cliff_mask=cliff_mask,
                            emergency_stop_mm=estop_mm,
                            now_s=now,
                            linear_vel_mps=lin_meas,
                            angular_vel_radps=ang_meas,
                            accel_x_mps2=ax_meas,
                            accel_y_mps2=ay_meas,
                            gyro_z_radps=gz_meas,
                        )
                        lin_v = max(-0.22, min(0.24, lin_v))
                        ang_w = max(-0.50, min(0.50, ang_w))
                        should_send = True
                        if arrived:
                            clear_goal = True
                            self._auto_map_dwell_until = now + 0.25
                            self._trailing_stop_packets = 2
                    elif not self._auto_map_complete and now >= self._auto_map_dwell_until:
                        nxt = self.frontier_explorer.pick_next_frontier(self.mapper, px, py)
                        if nxt is not None:
                            fx, fy, _rem = nxt
                            self.goal_ctrl.start(fx, fy, math.atan2(fy - py, fx - px))
                            with self.state.lock:
                                self.state.nav_goal = {"x": round(fx, 3), "y": round(fy, 3), "source": "frontier"}
                        else:
                            self._auto_map_complete = True
                            if math.hypot(px, py) > 0.15:
                                self.goal_ctrl.start(0.0, 0.0, 0.0)
                                with self.state.lock:
                                    self.state.nav_goal = {"x": 0.0, "y": 0.0, "source": "map_complete"}
                        should_send = True
                elif driving_active:
                    lin_v, ang_w = self._manual_vel
                    thr_pm, str_pm = self._manual_permille
                    should_send = True
                elif self._trailing_stop_packets > 0:
                    self._trailing_stop_packets -= 1
                    should_send = True

            if not should_send and not link_alive and (now - self._last_handshake_ts) >= 1.0:
                self._last_handshake_ts = now
                should_send = True
            elif (
                not should_send
                and link_alive
                and not self.enable_sim
                and not self.enable_serial
                and (now - self._last_handshake_ts) >= 3.5
            ):
                self._last_handshake_ts = now
                should_send = True

            if should_send:
                self._cmd_seq = (self._cmd_seq + 1) & 0xFFFFFFFF
                pkt = PcToRoverCmd(
                    seq=self._cmd_seq,
                    mode=mode,
                    cmd_flags=flags,
                    linear_vel_mps=lin_v,
                    angular_vel_radps=ang_w,
                    throttle_permille=thr_pm,
                    steer_permille=str_pm,
                )

        if clear_goal:
            with self.state.lock:
                self.state.nav_goal = None
                self.state.recovery_state = "IDLE"
        else:
            with self.state.lock:
                self.state.recovery_state = self.goal_ctrl.recovery_state

        tuning_resend_pkt: bytes | None = None
        with self._cmd_lock:
            if self._pending_tuning_resend > 0:
                self._pending_tuning_resend -= 1
                with self.state.lock:
                    tuning_resend_pkt = self.state.tuning.pack()

        if pkt is not None:
            with self._io_lock:
                self._send_packet(pkt.pack())
        if tuning_resend_pkt is not None:
            with self._io_lock:
                self._send_packet(tuning_resend_pkt)

        if "kf_frames_to_commit" in locals() and kf_frames_to_commit:
            self._commit_keyframe_3d(kf_frames_to_commit, kf_shift)

    def _lookup_delayed_pose(
        self,
        target_ts: float,
        fallback_x: float,
        fallback_y: float,
        fallback_yaw: float,
    ) -> tuple[float, float, float]:
        hist = self._pose_history
        if not hist:
            return (fallback_x, fallback_y, fallback_yaw)
        if target_ts <= hist[0][0]:
            return (hist[0][1], hist[0][2], hist[0][3])
        if target_ts >= hist[-1][0]:
            return (hist[-1][1], hist[-1][2], hist[-1][3])
        for i in range(len(hist) - 1):
            t0, x0, y0, yaw0 = hist[i]
            t1, x1, y1, yaw1 = hist[i + 1]
            if t0 <= target_ts <= t1:
                alpha = (target_ts - t0) / max(1e-6, t1 - t0)
                return (
                    x0 + alpha * (x1 - x0),
                    y0 + alpha * (y1 - y0),
                    wrap_angle_pi(yaw0 + alpha * wrap_angle_pi(yaw1 - yaw0)),
                )
        return (fallback_x, fallback_y, fallback_yaw)

    def _commit_keyframe_3d(
        self,
        frames: list[tuple[tuple[int, ...], int, float, float, float, float, float, float, float]],
        shift: tuple[float, float, float, float, float],
    ) -> None:
        self._refresh_fallback_grid_state()
        with self.state.lock:
            occ_grid_cur = self.state.fallback_grid
        px0, py0, corr_x, corr_y, dyaw_kf = shift
        cdy = math.cos(dyaw_kf)
        sdy = math.sin(dyaw_kf)
        last_walls: list[tuple[float, float, float, float]] = []
        stride = max(1, len(frames) // 16)
        batch = frames[::stride]
        for idx, (active_cells, res, fx, fy, fyaw, r_deg, p_deg, tp_deg, f_dt) in enumerate(batch):
            rx = fx - px0
            ry = fy - py0
            ux = corr_x + cdy * rx - sdy * ry
            uy = corr_y + sdy * rx + cdy * ry
            uyaw = wrap_angle_pi(fyaw + dyaw_kf)
            is_last = idx == len(batch) - 1
            res3d = self.scanner_3d.process_frame(
                tof_mm=active_cells,
                tof_resolution=res,
                pose_x_m=ux,
                pose_y_m=uy,
                pose_yaw_rad=uyaw,
                roll_deg=r_deg,
                pitch_deg=p_deg,
                tof_pitch_deg=tp_deg,
                occ_grid=occ_grid_cur,
                fuse_into_map=True,
                dt_sec=f_dt,
                extract_surfaces=is_last,
                force_extract=is_last,
            )
            if is_last:
                last_walls = res3d.get("wall_segments", [])
        for x0, y0, x1, y1 in last_walls:
            self.mapper.integrate_wall_segment(x0, y0, x1, y1, weight=0.18)
        self._refresh_fallback_grid_state()

    def handle_command(self, cmd: str, msg: dict[str, Any]) -> tuple[bool, str]:
        if cmd == "set_mode":
            mode_val = parse_mode_value(msg.get("mode", MODE_MANUAL))
            with self._cmd_lock:
                self._explicit_mode_ts = time.monotonic()
                self._pending_mode_burst = 4
                if mode_val == MODE_ESTOP:
                    self._estop_latched = True
                    self._desired_mode = MODE_ESTOP
                    self.goal_ctrl.cancel()
                else:
                    self._estop_latched = False
                    self._desired_mode = mode_val
                    if mode_val not in (MODE_ROS2_NAV, MODE_AUTO_MAP):
                        self.goal_ctrl.cancel()
                        self.kf_slam.reset()
                        self._kf_3d_frames.clear()
                    if mode_val == MODE_AUTO_MAP:
                        self._auto_map_complete = False
                        self._auto_map_dwell_until = time.monotonic() + 0.05
                        with self.state.lock:
                            cur_px = self.state.pose_x
                            cur_py = self.state.pose_y
                            cur_pyaw = self.state.pose_yaw
                        self.kf_slam.reset(cur_px, cur_py, cur_pyaw)
                        self._kf_3d_frames.clear()
            if mode_val not in (MODE_ROS2_NAV, MODE_AUTO_MAP):
                with self.state.lock:
                    self.state.nav_goal = None
            self.transmit_tick()
            return True, f"Mode set to {MODE_NAMES.get(mode_val, str(mode_val))}"

        if cmd == "estop":
            with self._cmd_lock:
                self._explicit_mode_ts = time.monotonic()
                self._pending_mode_burst = 2
                self._estop_latched = True
                self._desired_mode = MODE_ESTOP
                self._pending_spin_pulse = 0
                self.goal_ctrl.cancel()
            with self.state.lock:
                self.state.nav_goal = None
            self.transmit_tick()
            return True, "E-STOP latched"

        if cmd == "clear_estop":
            resume_mode = parse_mode_value(msg.get("mode", MODE_MANUAL))
            if resume_mode == MODE_ESTOP:
                resume_mode = MODE_MANUAL
            with self._cmd_lock:
                self._explicit_mode_ts = time.monotonic()
                self._pending_mode_burst = 2
                self._estop_latched = False
                self._desired_mode = resume_mode
                self._manual_vel = (0.0, 0.0)
                self._manual_permille = (0, 0)
            self.transmit_tick()
            return True, f"E-STOP cleared ({MODE_NAMES.get(resume_mode, 'MANUAL')})"

        if cmd == "manual_drive":
            lin, ang, thr_pm, str_pm = _extract_drive_inputs(msg)
            is_zero = (abs(lin) < 1e-4 and abs(ang) < 1e-4 and thr_pm == 0 and str_pm == 0)
            autonomous_modes = (MODE_HIGH_SPEED_SCURVE, MODE_ROS2_NAV, MODE_AUTO_MAP, MODE_TABLE, MODE_ANIMAL)
            with self._cmd_lock:
                if is_zero and self._desired_mode in autonomous_modes:
                    return True, "Ignored idle zero drive in autonomous mode"
                if not self._estop_latched:
                    if not is_zero and self._desired_mode not in (MODE_MANUAL, MODE_BENCH_TEST):
                        self._desired_mode = MODE_MANUAL
                        self._pending_mode_burst = 3
                    elif is_zero and self._desired_mode not in (MODE_MANUAL, MODE_ROS2_NAV, MODE_BENCH_TEST):
                        self._desired_mode = MODE_MANUAL
                        self._pending_mode_burst = 2
                    self._explicit_mode_ts = time.monotonic()
                    self.goal_ctrl.cancel()
                    self._manual_vel = (lin, ang)
                    self._manual_permille = (thr_pm, str_pm)
                    if is_zero:
                        self._last_drive_input_ts = 0.0
                        self._trailing_stop_packets = 2
                    else:
                        self._last_drive_input_ts = time.monotonic()
            with self.state.lock:
                self.state.nav_goal = None
            self.transmit_tick()
            return True, "Manual velocity updated"

        if cmd == "semi_auto_drive":
            _, _, thr_pm, str_pm = _extract_drive_inputs(msg)
            is_zero = (thr_pm == 0 and str_pm == 0)
            with self._cmd_lock:
                if is_zero and self._desired_mode != MODE_SEMI_AUTO_ASSIST:
                    return True, "Ignored idle zero semi-auto drive"
                if not self._estop_latched:
                    if self._desired_mode != MODE_SEMI_AUTO_ASSIST:
                        self._pending_mode_burst = 3
                    self._desired_mode = MODE_SEMI_AUTO_ASSIST
                    self._explicit_mode_ts = time.monotonic()
                    self.goal_ctrl.cancel()
                    self._semi_auto_permille = (thr_pm, str_pm)
                    if is_zero:
                        self._last_drive_input_ts = 0.0
                        self._trailing_stop_packets = 2
                    else:
                        self._last_drive_input_ts = time.monotonic()
            with self.state.lock:
                self.state.nav_goal = None
            self.transmit_tick()
            return True, "Semi-auto throttle updated"

        if cmd == "nav_goal":
            gx = float(msg["x"])
            gy = float(msg["y"])
            with self.state.lock:
                cur_x = self.state.pose_x
                cur_y = self.state.pose_y
            default_yaw = math.atan2(gy - cur_y, gx - cur_x)
            gyaw = float(msg.get("yaw", default_yaw))
            with self._cmd_lock:
                if self._estop_latched:
                    return False, "Clear E-STOP before sending navigation goal"
                self._explicit_mode_ts = time.monotonic()
                if self._desired_mode != MODE_ROS2_NAV:
                    self._pending_mode_burst = 2
                self._desired_mode = MODE_ROS2_NAV
                self.goal_ctrl.start(gx, gy, gyaw)
            with self.state.lock:
                self.state.nav_goal = {"x": round(gx, 3), "y": round(gy, 3), "yaw": round(gyaw, 3), "source": "nav_goal"}
            self.transmit_tick()
            return True, f"Navigating to ({gx:.2f}, {gy:.2f})"

        if cmd == "return_home":
            with self._cmd_lock:
                if self._estop_latched:
                    return False, "Clear E-STOP before returning home"
                self._explicit_mode_ts = time.monotonic()
                if self._desired_mode != MODE_ROS2_NAV:
                    self._pending_mode_burst = 2
                self._desired_mode = MODE_ROS2_NAV
                self.goal_ctrl.start(0.0, 0.0, 0.0)
            with self.state.lock:
                self.state.nav_goal = {"x": 0.0, "y": 0.0, "yaw": 0.0, "source": "return_home"}
            self.transmit_tick()
            return True, "Returning home to (0.0, 0.0)"

        if cmd == "scan_360":
            with self._cmd_lock:
                if self._estop_latched:
                    return False, "Clear E-STOP before 360 scan"
                self._pending_spin_pulse = 3
            self.transmit_tick()
            return True, "Triggered 360-degree room scan"

        if cmd == "tuning":
            payload_json = json.dumps(msg)
            self._explicit_tuning_ts = time.monotonic()
            with self._cmd_lock:
                self._pending_tuning_resend = 3
            with self.state.lock:
                updated = tuning_json_to_packet(payload_json, self.state.tuning)
                self.state.tuning = updated
            self.projector.set_pitch_deg(updated.tof_pitch_deg)
            with self._io_lock:
                self._send_packet(updated.pack())
            return True, "Runtime tuning applied"

        if cmd == "zero_odom":
            with self._cmd_lock:
                self._pending_zero_odom_pulse = 3
                self.goal_ctrl.cancel()
                self.kf_slam.reset(0.0, 0.0, 0.0)
                self._kf_3d_frames.clear()
                self._pose_history.clear()
                self._last_nonkf_3d_pose = None
            self.ekf.reset(0.0, 0.0, 0.0)
            self._last_integ_pose = None
            self._stationary_skip_counter = 0
            if msg.get("clear_map", False):
                self.mapper.reset()
                self.scan_matcher.reset()
                self.scanner_3d.reset()
                self.frontier_explorer.reset()
                self._auto_map_complete = False
                self._refresh_fallback_grid_state()
            with self.state.lock:
                self.state.breadcrumbs.clear()
                self.state.nav_goal = None
                self.state.pose_x = 0.0
                self.state.pose_y = 0.0
                self.state.pose_yaw = 0.0
            self.transmit_tick()
            return True, "Odometry zeroed"

        if cmd == "clear_map":
            self.mapper.reset()
            self.scan_matcher.reset()
            self.scanner_3d.reset()
            self.frontier_explorer.reset()
            with self._cmd_lock:
                self.kf_slam.reset()
                self._kf_3d_frames.clear()
                self._pose_history.clear()
                self._last_nonkf_3d_pose = None
            self._last_integ_pose = None
            self._stationary_skip_counter = 0
            self._auto_map_complete = False
            self._refresh_fallback_grid_state()
            with self.state.lock:
                self.state.breadcrumbs.clear()
            return True, "Persistent map memory cleared"

        if cmd == "set_tof_yaw":
            new_yaw = float(msg.get("tof_yaw_deg", 180.0))
            self.tof_yaw_deg = 180.0 if abs(((new_yaw + 180.0) % 360.0) - 180.0) > 90.0 else 0.0
            self.projector.set_yaw_deg(self.tof_yaw_deg)
            self.scanner_3d.tof_yaw_deg = self.tof_yaw_deg
            self.mapper.reset()
            self.scan_matcher.reset()
            self.scanner_3d.reset()
            with self._cmd_lock:
                self.kf_slam.reset()
                self._kf_3d_frames.clear()
                self._pose_history.clear()
                self._last_nonkf_3d_pose = None
            self._last_integ_pose = None
            self._stationary_skip_counter = 0
            self._refresh_fallback_grid_state()
            with self.state.lock:
                self.state.tof_yaw_deg = self.tof_yaw_deg
                self.state.breadcrumbs.clear()
            return True, f"ToF mount yaw set to {int(self.tof_yaw_deg)} deg"

        if cmd == "map_source":
            src = str(msg.get("source", "fallback")).strip().lower()
            if src not in ("slam", "fallback"):
                return False, f"Invalid map_source: {src}"
            with self.state.lock:
                self.state.map_source = src
            self._refresh_fallback_grid_state()
            return True, f"Map source set to {src}"

        if cmd == "switch_runtime":
            req_mode = str(msg.get("mode", "")).strip().lower()
            if req_mode in ("serial", "serial_live"):
                target_mode = "serial_live"
            elif req_mode in ("sim", "standalone_sim"):
                target_mode = "sim"
            elif req_mode in ("live", "udp", "udp_live", "standalone_udp"):
                target_mode = "udp_live"
            else:
                if bool(msg.get("serial", False)):
                    target_mode = "serial_live"
                else:
                    target_sim = bool(msg.get("sim", not self.enable_sim))
                    target_mode = "sim" if target_sim else "udp_live"

            req_ip = str(msg.get("rover_ip", "")).strip()
            if req_ip:
                self._live_rover_ip = req_ip
            req_serial_port = str(msg.get("serial_port", "")).strip()
            if req_serial_port:
                self.serial_port_cfg = req_serial_port

            with self._io_lock:
                self.close()
                self._auto_serial = False
                self.enable_sim = (target_mode == "sim")
                self.enable_serial = (target_mode == "serial_live")
                self.cmd_port = self._base_cmd_port
                self.telem_port = self._base_telem_port
                self.rover_ip = "127.0.0.1" if self.enable_sim else self._live_rover_ip
                with self._cmd_lock:
                    self._desired_mode = MODE_MANUAL
                    self._estop_latched = False
                    self._pending_spin_pulse = 0
                    self._pending_zero_odom_pulse = 0
                    self._pending_mode_burst = 0
                    self._trailing_stop_packets = 0
                    self._manual_vel = (0.0, 0.0)
                    self._manual_permille = (0, 0)
                    self._semi_auto_permille = (0, 0)
                    self.goal_ctrl.cancel()
                    self.kf_slam.settle_sec = 0.08 if self.enable_sim else 0.50
                    self.kf_slam.sweep_target_rad = math.pi * (0.85 if self.enable_sim else 1.15)
                    self.kf_slam.sweep_w_radps = 2.30 if self.enable_sim else 1.05
                    self.kf_slam.sweep_timeout_sec = 2.1 if self.enable_sim else 4.8
                    self.kf_slam.reset(0.0, 0.0, 0.0)
                    self._kf_3d_frames.clear()
                    self._pose_history.clear()
                    self._last_nonkf_3d_pose = None
                    self._last_rover_mode = None
                    self._last_rover_estop = False
                self._last_pkt_ts_ms = None
                self._prev_rover_spin_active = False
                self._latest_proj = None
                self.ekf.reset(0.0, 0.0, 0.0)
                self.tof_yaw_deg = 0.0
                self.projector.set_yaw_deg(self.tof_yaw_deg)
                self.scanner_3d.tof_yaw_deg = self.tof_yaw_deg
                self.mapper.reset()
                self.scan_matcher.reset()
                self.scanner_3d.reset()
                self.frontier_explorer.reset()
                self._auto_map_complete = False
                with self.state.lock:
                    self.state.runtime_mode = target_mode
                    self.state.rover_ip = self.rover_ip
                    self.state.tof_yaw_deg = self.tof_yaw_deg
                    self.state.serial_port = None
                    self.state.connected = False
                    self.state.seq = 0
                    self.state.last_rx_monotonic = 0.0
                    self.state.pose_x = 0.0
                    self.state.pose_y = 0.0
                    self.state.pose_yaw = 0.0
                    self.state.linear_vel_mps = 0.0
                    self.state.angular_vel_radps = 0.0
                    self.state.breadcrumbs.clear()
                    self.state.nav_goal = None
                self.open()
            if target_mode == "serial_live":
                ok_ser = self._serial_conn is not None
                port_label = self.state.serial_port or self.serial_port_cfg
                if not ok_ser:
                    return False, f"Serial port unavailable ({port_label})"
                return True, f"Runtime switched to USB SERIAL ({port_label})"
            return True, f"Runtime switched to {'SIM' if self.enable_sim else f'LIVE UDP ({self.rover_ip})'}"

        return False, f"Unknown command: {cmd}"


def _extract_drive_inputs(msg: dict[str, Any]) -> tuple[float, float, int, int]:
    if "throttle_permille" in msg or "steer_permille" in msg:
        thr_pm = max(-1000, min(1000, int(round(float(msg.get("throttle_permille", 0))))))
        str_pm = max(-1000, min(1000, int(round(float(msg.get("steer_permille", 0))))))
        lin = (thr_pm / 1000.0) * MAX_LINEAR_VEL_MPS
        ang = (str_pm / 1000.0) * MAX_ANGULAR_VEL_RADPS
        return lin, ang, thr_pm, str_pm

    if "throttle" in msg or "steer" in msg:
        thr_norm = max(-1.0, min(1.0, float(msg.get("throttle", 0.0))))
        str_norm = max(-1.0, min(1.0, float(msg.get("steer", 0.0))))
        thr_pm = int(round(thr_norm * 1000.0))
        str_pm = int(round(str_norm * 1000.0))
        return thr_norm * MAX_LINEAR_VEL_MPS, str_norm * MAX_ANGULAR_VEL_RADPS, thr_pm, str_pm

    lin = max(-MAX_LINEAR_VEL_MPS, min(MAX_LINEAR_VEL_MPS, float(msg.get("linear_vel_mps", 0.0))))
    ang = max(-MAX_ANGULAR_VEL_RADPS, min(MAX_ANGULAR_VEL_RADPS, float(msg.get("angular_vel_radps", 0.0))))
    thr_pm = int(round((lin / MAX_LINEAR_VEL_MPS) * 1000.0))
    str_pm = int(round((ang / MAX_ANGULAR_VEL_RADPS) * 1000.0))
    return lin, ang, thr_pm, str_pm


class Ros2DashboardRuntime:
    def __init__(self, state: SharedDashboardState) -> None:
        if not RCLPY_AVAILABLE:
            raise RuntimeError("rclpy is not available")
        self.state = state
        self.projector = TofFrustumProjector()
        self._owns_rclpy = False
        self._node: Node | None = None
        self._running = False
        self._spin_thread: threading.Thread | None = None

    def open(self) -> None:
        if not rclpy.ok():
            rclpy.init(args=None)
            self._owns_rclpy = True

        node = rclpy.create_node("rover2wd_dashboard_bridge")
        self._node = node

        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        node.create_subscription(OccupancyGrid, "/map", self._on_slam_map, map_qos)
        node.create_subscription(OccupancyGrid, "/rover/map_fallback", self._on_fallback_map, map_qos)
        node.create_subscription(Odometry, "/odometry/filtered", self._on_filtered_odom, 20)
        node.create_subscription(Odometry, "/odom/wheel", self._on_wheel_odom, qos_profile_sensor_data)
        node.create_subscription(Imu, "/imu/data", self._on_imu, qos_profile_sensor_data)
        node.create_subscription(Float32MultiArray, "/tof/grid", self._on_tof_grid, qos_profile_sensor_data)
        node.create_subscription(String, "/rover/telemetry_json", self._on_telemetry_json, 10)

        self._pub_cmd_vel = node.create_publisher(Twist, "/cmd_vel", 10)
        self._pub_semi_auto = node.create_publisher(Twist, "/rover/semi_auto_cmd", 10)
        self._pub_mode = node.create_publisher(UInt8, "/rover/mode_cmd", 10)
        self._pub_tuning = node.create_publisher(String, "/rover/tuning_json", 10)

        self._cli_return_home = node.create_client(Trigger, "/return_home")
        self._cli_scan_360 = node.create_client(Trigger, "/trigger_360_scan")
        self._cli_estop = node.create_client(SetBool, "/rover/estop")
        self._nav_client = ActionClient(node, NavigateToPose, "/navigate_to_pose") if NAV2_ACTION_AVAILABLE else None

        self._has_filtered_odom = False
        self._running = True
        self._spin_thread = threading.Thread(target=self._spin_loop, name="ros2_dashboard_spin", daemon=True)
        self._spin_thread.start()

    def _spin_loop(self) -> None:
        while self._running and self._node is not None and rclpy.ok():
            rclpy.spin_once(self._node, timeout_sec=0.02)

    def close(self) -> None:
        self._running = False
        if self._spin_thread is not None:
            self._spin_thread.join(timeout=2.0)
            self._spin_thread = None
        if self._node is not None:
            self._node.destroy_node()
            self._node = None
        if self._owns_rclpy and rclpy.ok():
            rclpy.shutdown()

    def _occupancy_msg_to_dict(self, msg: OccupancyGrid) -> dict[str, Any]:
        data = list(msg.data)
        unknown_cnt = sum(1 for v in data if v < 0)
        free_cnt = sum(1 for v in data if 0 <= v <= 35)
        occ_cnt = sum(1 for v in data if v >= 65)
        return {
            "width": int(msg.info.width),
            "height": int(msg.info.height),
            "resolution": float(msg.info.resolution),
            "origin": {
                "x": float(msg.info.origin.position.x),
                "y": float(msg.info.origin.position.y),
            },
            "stats": {"unknown": unknown_cnt, "free": free_cnt, "occupied": occ_cnt},
            "data": data,
        }

    def _on_slam_map(self, msg: OccupancyGrid) -> None:
        parsed = self._occupancy_msg_to_dict(msg)
        with self.state.lock:
            self.state.slam_grid = parsed

    def _on_fallback_map(self, msg: OccupancyGrid) -> None:
        parsed = self._occupancy_msg_to_dict(msg)
        with self.state.lock:
            self.state.fallback_grid = parsed

    def _apply_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        _, _, yaw = quat_to_rpy_rad(q.w, q.x, q.y, q.z)
        px = float(msg.pose.pose.position.x)
        py = float(msg.pose.pose.position.y)
        with self.state.lock:
            self.state.connected = True
            self.state.last_rx_monotonic = time.monotonic()
            self.state.pose_x = px
            self.state.pose_y = py
            self.state.pose_yaw = yaw
            self.state.linear_vel_mps = float(msg.twist.twist.linear.x)
            self.state.angular_vel_radps = float(msg.twist.twist.angular.z)
            self.state.maybe_append_breadcrumb_locked(px, py)

    def _on_filtered_odom(self, msg: Odometry) -> None:
        self._has_filtered_odom = True
        self._apply_odom(msg)

    def _on_wheel_odom(self, msg: Odometry) -> None:
        if not self._has_filtered_odom:
            self._apply_odom(msg)

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        roll, pitch, yaw = quat_to_rpy_rad(q.w, q.x, q.y, q.z)
        with self.state.lock:
            self.state.imu_roll_deg = math.degrees(roll)
            self.state.imu_pitch_deg = math.degrees(pitch)
            self.state.imu_yaw_deg = math.degrees(yaw)

    def _on_tof_grid(self, msg: Float32MultiArray) -> None:
        cells = [int(round(v)) for v in msg.data]
        res = ROVER2WD_TOF_CELLS_4X4 if len(cells) == ROVER2WD_TOF_CELLS_4X4 else ROVER2WD_TOF_CELLS_8X8
        if len(cells) in (ROVER2WD_TOF_CELLS_4X4, ROVER2WD_TOF_CELLS_8X8):
            proj = self.projector.project(cells, tof_resolution=res)
            with self.state.lock:
                self.state.tof_resolution = res
                self.state.tof_mm = cells
                self.state.left_clear_mm = proj.left_clear_mm
                self.state.center_clear_mm = proj.min_front_mm
                self.state.right_clear_mm = proj.right_clear_mm

    def _on_telemetry_json(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except ValueError:
            return
        with self.state.lock:
            self.state.connected = True
            self.state.last_rx_monotonic = time.monotonic()
            self.state.seq = int(payload.get("seq", self.state.seq))
            self.state.timestamp_ms = int(payload.get("timestamp_ms", self.state.timestamp_ms))
            self.state.mode = int(payload.get("mode", self.state.mode))
            self.state.battery_mv = int(payload.get("battery_mv", self.state.battery_mv))
            self.state.wifi_channel = int(payload.get("wifi_channel", self.state.wifi_channel))
            self.state.status_flags = int(payload.get("status_flags", self.state.status_flags))
            self.state.espnow_ready = bool(payload.get("espnow_ready", self.state.espnow_ready))
            enc = payload.get("enc_ticks", {})
            self.state.enc_left_ticks = int(enc.get("left", self.state.enc_left_ticks))
            self.state.enc_right_ticks = int(enc.get("right", self.state.enc_right_ticks))
            pwm = payload.get("pwm", {})
            self.state.pwm_left_permille = int(pwm.get("left_permille", self.state.pwm_left_permille))
            self.state.pwm_right_permille = int(pwm.get("right_permille", self.state.pwm_right_permille))
            self.state.imu_addr = str(payload.get("imu_addr", self.state.imu_addr))
            self.state.mag_addr = str(payload.get("mag_addr", self.state.mag_addr))

    def handle_command(self, cmd: str, msg: dict[str, Any]) -> tuple[bool, str]:
        if cmd == "set_mode":
            mode_val = parse_mode_value(msg.get("mode", MODE_MANUAL))
            out = UInt8()
            out.data = mode_val & 0xFF
            self._pub_mode.publish(out)
            return True, f"Published /rover/mode_cmd={mode_val}"

        if cmd == "estop":
            out = UInt8()
            out.data = MODE_ESTOP
            self._pub_mode.publish(out)
            if self._cli_estop.service_is_ready():
                req = SetBool.Request()
                req.data = True
                self._cli_estop.call_async(req)
            with self.state.lock:
                self.state.nav_goal = None
            return True, "E-STOP published"

        if cmd == "clear_estop":
            if self._cli_estop.service_is_ready():
                req = SetBool.Request()
                req.data = False
                self._cli_estop.call_async(req)
            resume_mode = parse_mode_value(msg.get("mode", MODE_MANUAL))
            out = UInt8()
            out.data = (MODE_MANUAL if resume_mode == MODE_ESTOP else resume_mode) & 0xFF
            self._pub_mode.publish(out)
            return True, "E-STOP cleared"

        if cmd == "manual_drive":
            lin, ang, _, _ = _extract_drive_inputs(msg)
            tw = Twist()
            tw.linear.x = float(lin)
            tw.angular.z = float(ang)
            self._pub_cmd_vel.publish(tw)
            return True, "Published /cmd_vel"

        if cmd == "semi_auto_drive":
            _, _, thr_pm, str_pm = _extract_drive_inputs(msg)
            tw = Twist()
            tw.linear.x = (thr_pm / 1000.0) * MAX_LINEAR_VEL_MPS
            tw.angular.z = (str_pm / 1000.0) * MAX_ANGULAR_VEL_RADPS
            self._pub_semi_auto.publish(tw)
            return True, "Published /rover/semi_auto_cmd"

        if cmd == "scan_360":
            if self._cli_scan_360.wait_for_service(timeout_sec=0.3):
                self._cli_scan_360.call_async(Trigger.Request())
                return True, "Triggered /trigger_360_scan"
            return False, "/trigger_360_scan service unavailable"

        if cmd == "return_home":
            with self.state.lock:
                self.state.nav_goal = {"x": 0.0, "y": 0.0, "yaw": 0.0, "source": "return_home"}
            if self._cli_return_home.wait_for_service(timeout_sec=0.3):
                self._cli_return_home.call_async(Trigger.Request())
                return True, "Triggered /return_home"
            return False, "/return_home service unavailable"

        if cmd == "nav_goal":
            gx = float(msg["x"])
            gy = float(msg["y"])
            gyaw = float(msg.get("yaw", 0.0))
            out = UInt8()
            out.data = MODE_ROS2_NAV
            self._pub_mode.publish(out)
            with self.state.lock:
                self.state.nav_goal = {"x": round(gx, 3), "y": round(gy, 3), "yaw": round(gyaw, 3), "source": "nav_goal"}
            if self._nav_client is not None and self._nav_client.wait_for_server(timeout_sec=0.3) and self._node is not None:
                goal = NavigateToPose.Goal()
                goal.pose.header.frame_id = "map"
                goal.pose.header.stamp = self._node.get_clock().now().to_msg()
                goal.pose.pose.position.x = gx
                goal.pose.pose.position.y = gy
                half_yaw = 0.5 * gyaw
                goal.pose.pose.orientation.w = math.cos(half_yaw)
                goal.pose.pose.orientation.z = math.sin(half_yaw)
                self._nav_client.send_goal_async(goal)
                return True, f"Sent NavigateToPose ({gx:.2f}, {gy:.2f})"
            return True, f"Queued nav goal ({gx:.2f}, {gy:.2f})"

        if cmd == "tuning":
            payload_json = json.dumps(msg)
            with self.state.lock:
                updated = tuning_json_to_packet(payload_json, self.state.tuning)
                self.state.tuning = updated
            self.projector.set_pitch_deg(updated.tof_pitch_deg)
            str_msg = String()
            str_msg.data = json.dumps(tuning_packet_to_dict(updated))
            self._pub_tuning.publish(str_msg)
            return True, "Published /rover/tuning_json"

        if cmd == "zero_odom":
            with self.state.lock:
                self.state.breadcrumbs.clear()
                self.state.nav_goal = None
            return True, "Cleared local trail"

        if cmd == "clear_map":
            with self.state.lock:
                self.state.breadcrumbs.clear()
                self.state.fallback_grid = None
            return True, "Cleared local map view"

        if cmd == "map_source":
            src = str(msg.get("source", "slam")).strip().lower()
            if src not in ("slam", "fallback"):
                return False, f"Invalid map_source: {src}"
            with self.state.lock:
                self.state.map_source = src
            return True, f"Map source set to {src}"

        return False, f"Unknown command: {cmd}"


def create_dashboard_app(
    rover_ip: str = "rover2wd.local",
    enable_sim: bool = False,
    use_ros2: bool = False,
    standalone: bool = False,
    cmd_port: int = ROVER2WD_UDP_CMD_PORT,
    telem_port: int = ROVER2WD_UDP_TELEM_PORT,
    serial_port: str | None = None,
    serial_baud: int = 115200,
    auto_serial: bool = True,
    http_port: int = 8080,
    discovery_port: int | None = 14552,
    vio_ws_url: str | None = None,
) -> FastAPI:
    sim_flag = enable_sim or (os.environ.get("ROVER2WD_SIM", "0") == "1")
    serial_flag = bool(serial_port) or (os.environ.get("ROVER2WD_SERIAL", "") != "")
    eff_serial_port = serial_port or os.environ.get("ROVER2WD_SERIAL") or None
    ros_distro_active = bool(os.environ.get("ROS_DISTRO"))
    activate_ros2 = RCLPY_AVAILABLE and (use_ros2 or (ros_distro_active and not standalone and not sim_flag and not serial_flag))

    if activate_ros2:
        runtime_label = "ros2"
    elif sim_flag:
        runtime_label = "sim"
    elif serial_flag:
        runtime_label = "serial_live"
    else:
        runtime_label = "udp_live"
    effective_ip = "127.0.0.1" if sim_flag and rover_ip == "rover2wd.local" else rover_ip
    shared_state = SharedDashboardState(runtime_mode=runtime_label, rover_ip=effective_ip, serial_port=eff_serial_port)
    if activate_ros2:
        shared_state.map_source = "slam"

    ws_clients: set[WebSocket] = set()
    backend: StandaloneUdpRuntime | Ros2DashboardRuntime
    if activate_ros2:
        backend = Ros2DashboardRuntime(shared_state)
    else:
        backend = StandaloneUdpRuntime(
            state=shared_state,
            rover_ip=effective_ip,
            cmd_port=cmd_port,
            telem_port=telem_port,
            enable_sim=sim_flag,
            enable_serial=serial_flag,
            serial_port=eff_serial_port,
            serial_baud=serial_baud,
            auto_serial=auto_serial and not sim_flag and not serial_flag,
        )

    async def standalone_io_loop() -> None:
        assert isinstance(backend, StandaloneUdpRuntime)
        last_tx = 0.0
        last_err_ts = 0.0
        while True:
            try:
                backend.poll_rx()
                now = time.monotonic()
                if (now - last_tx) >= 0.05:
                    last_tx = now
                    backend.transmit_tick()
            except Exception as exc:
                now = time.monotonic()
                if (now - last_err_ts) >= 2.0:
                    last_err_ts = now
                    print(f"[standalone_io_loop] error: {exc}", file=sys.stderr, flush=True)
            await asyncio.sleep(0.015)

    def build_s3_map_blob() -> bytes:
        snap = shared_state.snapshot_telemetry()
        px_mm = max(-32767, min(32767, int(round(snap["pose"]["x"] * 1000.0))))
        py_mm = max(-32767, min(32767, int(round(snap["pose"]["y"] * 1000.0))))
        yaw_cdeg = max(-32767, min(32767, int(round(snap["pose"]["yaw_deg"] * 100.0))))
        surfel_cnt = min(65535, int(snap.get("surfel_count", 0)))

        if isinstance(backend, StandaloneUdpRuntime):
            m = backend.mapper
            obs = m._observed
            lo = m._log_odds
            h, w = lo.shape
            ox_m = m.origin_x_m
            oy_m = m.origin_y_m
            res_m = m.resolution_m
            f_mask = backend.frontier_explorer.frontier_mask(m)
            _, free_cnt, occ_cnt = m.count_cell_states()
        else:
            raw_map = shared_state.snapshot_map()
            w = max(1, int(raw_map.get("width", 200)))
            h = max(1, int(raw_map.get("height", 200)))
            ox_m = float(raw_map.get("origin", {}).get("x", -4.0))
            oy_m = float(raw_map.get("origin", {}).get("y", -4.0))
            res_m = float(raw_map.get("resolution", 0.04))
            arr = np.asarray(raw_map.get("data", [-1] * (w * h)), dtype=np.int16).reshape(h, w)
            obs = arr >= 0
            lo = np.where(arr >= 65, 1.0, np.where((arr >= 0) & (arr <= 35), -1.0, 0.0)).astype(np.float32)
            f_mask = None
            free_cnt = int(np.count_nonzero((arr >= 0) & (arr <= 35)))
            occ_cnt = int(np.count_nonzero(arr >= 65))

        # Encode occupancy state grid: 0=unknown, 1=free, 2=occupied, 3=frontier
        enc = np.zeros((h, w), dtype=np.uint8)
        enc[obs & (lo <= -0.25)] = 1
        enc[obs & (lo >= 0.45)] = 2
        if f_mask is not None:
            enc[f_mask & (enc != 2)] = 3

        ys, xs = np.nonzero(obs)
        if xs.size > 0:
            x0, x1 = int(np.min(xs)), int(np.max(xs))
            y0, y1 = int(np.min(ys)), int(np.max(ys))
            # Pad bounds slightly while preserving square FOV around explored arena + rover
            cx = (x0 + x1) // 2
            cy = (y0 + y1) // 2
            span = max(64, max(x1 - x0 + 12, y1 - y0 + 12))
            hx0 = cx - span // 2
            hy0 = cy - span // 2
        else:
            span = 64
            hx0 = max(0, (w - span) // 2)
            hy0 = max(0, (h - span) // 2)

        hx0 = max(0, min(w - 1, hx0))
        hy0 = max(0, min(h - 1, hy0))
        hx1 = max(hx0 + 1, min(w, hx0 + span))
        hy1 = max(hy0 + 1, min(h, hy0 + span))
        crop = enc[hy0:hy1, hx0:hx1]
        sub_h, sub_w = crop.shape

        # Downsample 64x64 preserving occupied(2) > frontier(3) > free(1) > unknown(0)
        iy = np.clip((np.arange(64) * sub_h) // 64, 0, sub_h - 1)
        ix = np.clip((np.arange(64) * sub_w) // 64, 0, sub_w - 1)
        sampled = crop[iy[:, None], ix[None, :]]
        # Also catch thin walls in block max
        if sub_h > 64 or sub_w > 64:
            for r in range(64):
                r0 = (r * sub_h) // 64
                r1 = max(r0 + 1, ((r + 1) * sub_h) // 64)
                for c in range(64):
                    c0 = (c * sub_w) // 64
                    c1 = max(c0 + 1, ((c + 1) * sub_w) // 64)
                    blk = crop[r0:r1, c0:c1]
                    if np.any(blk == 2):
                        sampled[r, c] = 2
                    elif np.any(blk == 3):
                        sampled[r, c] = 3
                    elif np.any(blk == 1):
                        sampled[r, c] = 1

        flat = sampled.reshape(-1)
        packed = np.zeros(1024, dtype=np.uint8)
        for shift in range(4):
            packed |= (flat[shift::4] & 0x03) << (shift * 2)

        crop_ox_mm = max(-32767, min(32767, int(round((ox_m + hx0 * res_m) * 1000.0))))
        crop_oy_mm = max(-32767, min(32767, int(round((oy_m + hy0 * res_m) * 1000.0))))
        eff_res_mm = max(1, min(65535, int(round((max(sub_w, sub_h) * res_m / 64.0) * 1000.0))))
        flags = (1 if snap["connected"] else 0) | ((1 if snap.get("mode") == MODE_AUTO_MAP else 0) << 1)

        header = struct.pack(
            "<4sHHhhHhhhHHHH",
            b"S3MP",
            64,
            64,
            crop_ox_mm,
            crop_oy_mm,
            eff_res_mm,
            px_mm,
            py_mm,
            yaw_cdeg,
            surfel_cnt,
            min(65535, int(free_cnt)),
            min(65535, int(occ_cnt)),
            flags,
        )
        return header + packed.tobytes()

    async def ws_broadcast_loop() -> None:
        tick = 0

        async def _push_client(ws: WebSocket, t_msg: str, m_msg: str | None, s_msg: str | None) -> WebSocket | None:
            try:
                await asyncio.wait_for(ws.send_text(t_msg), timeout=0.35)
                if m_msg is not None:
                    await asyncio.wait_for(ws.send_text(m_msg), timeout=0.45)
                if s_msg is not None:
                    await asyncio.wait_for(ws.send_text(s_msg), timeout=0.45)
                return None
            except Exception:
                return ws

        while True:
            await asyncio.sleep(0.055)
            if not ws_clients:
                continue
            telem_text = json.dumps(shared_state.snapshot_telemetry())
            send_map = (tick % 10) == 0
            send_scene_3d = isinstance(backend, StandaloneUdpRuntime) and ((tick % 4) == 0)
            map_text = json.dumps(shared_state.snapshot_map()) if send_map else None
            scene3d_text = json.dumps(backend.scanner_3d.snapshot_scene_3d()) if send_scene_3d else None
            tick += 1

            clients = list(ws_clients)
            results = await asyncio.gather(
                *(_push_client(ws, telem_text, map_text, scene3d_text) for ws in clients),
                return_exceptions=True,
            )
            for ws_obj, res in zip(clients, results):
                if res is not None:
                    ws_clients.discard(ws_obj)

    discovery = LanDiscoveryResponder(shared_state, http_port=http_port, discovery_port=discovery_port)

    async def discovery_loop() -> None:
        while True:
            discovery.poll()
            await asyncio.sleep(0.05)

    async def vio_hub_bridge_loop() -> None:
        if not vio_ws_url:
            return
        try:
            import websockets
        except ImportError:
            return
        bridge_seq = 0
        last_rover_seq = -1
        while True:
            try:
                async with websockets.connect(vio_ws_url, ping_interval=20, ping_timeout=20) as dst:
                    while True:
                        await asyncio.sleep(0.065)
                        snap = shared_state.snapshot_telemetry()
                        if not snap.get("connected") or snap.get("seq") == last_rover_seq:
                            continue
                        tof_mm = snap.get("tof_mm") or []
                        if len(tof_mm) not in (16, 64):
                            continue
                        last_rover_seq = int(snap["seq"])
                        bridge_seq += 1
                        tof_ok = bool(snap.get("status", {}).get("tof_ok", True))
                        statuses = [5 if (tof_ok and 15 <= d < 3950) else 255 for d in tof_mm]
                        aux = snap.get("aux_sensors") or {}
                        mask = int(aux.get("sensor_mask", 0))
                        f_raw = int(aux.get("front_us_mm", ROVER2WD_TOF_INVALID_MM))
                        r_raw = int(aux.get("rear_mm", ROVER2WD_TOF_INVALID_MM))
                        f_us = float(f_raw) if ((mask & AUX_SENS_US_FRONT) and 15 <= f_raw < 3950) else None
                        r_us = float(r_raw) if ((mask & (AUX_SENS_US_REAR | AUX_SENS_L0X_REAR)) and 15 <= r_raw < 3950) else None
                        pose = snap.get("pose") or {}
                        rpy = snap.get("imu_rpy_deg") or {}
                        vel = snap.get("velocity") or {}
                        pkt = {
                            "type": "tof",
                            "seq": bridge_seq,
                            "t_sensor_s": time.time(),
                            "rover_profile": "2wd",
                            "resolution": len(tof_mm),
                            "distances_mm": [float(v) for v in tof_mm],
                            "target_status": statuses,
                            "front_us_mm": f_us,
                            "rear_us_mm": r_us,
                            "onboard_pose": {
                                "x_m": float(pose.get("x", 0.0)),
                                "y_m": float(pose.get("y", 0.0)),
                                "z_m": 0.0,
                                "roll_deg": float(rpy.get("roll", 0.0)),
                                "pitch_deg": float(rpy.get("pitch", 0.0)),
                                "yaw_rad": float(pose.get("yaw", 0.0)),
                                "omega_z_radps": float(vel.get("angular_radps", 0.0)),
                            },
                        }
                        await dst.send(json.dumps(pkt))
            except asyncio.CancelledError:
                raise
            except Exception:
                await asyncio.sleep(2.0)

    def _fast_port80_hosts(ips: list[str], timeout_s: float = 0.14) -> list[str]:
        open_hosts: list[str] = []
        batch_size = 40
        for i in range(0, len(ips), batch_size):
            batch = ips[i : i + batch_size]
            pending: dict[socket.socket, str] = {}
            try:
                for ip in batch:
                    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    s.setblocking(False)
                    try:
                        err = s.connect_ex((ip, 80))
                    except OSError:
                        s.close()
                        continue
                    if err == 0:
                        open_hosts.append(ip)
                        s.close()
                    elif err in (10035, 10036, 115, 36):  # WSAEWOULDBLOCK/EINPROGRESS
                        pending[s] = ip
                    else:
                        s.close()
                deadline = time.monotonic() + timeout_s
                while pending:
                    rem = deadline - time.monotonic()
                    if rem <= 0:
                        break
                    wfds = list(pending.keys())
                    _, writable, excepts = select.select([], wfds, wfds, rem)
                    if not writable and not excepts:
                        break
                    for s in writable:
                        ip = pending.pop(s, None)
                        if ip is not None and s.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR) == 0:
                            open_hosts.append(ip)
                        s.close()
                    for s in excepts:
                        if s in pending:
                            pending.pop(s, None)
                            s.close()
            finally:
                for s in pending:
                    try:
                        s.close()
                    except OSError:
                        pass
        return open_hosts

    def _scan_lan_for_rover_http() -> tuple[str, int, str] | None:
        prefixes: list[str] = []
        local_ip = ""
        try:
            probe_s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                probe_s.connect(("192.168.0.1", 80))
                local_ip = probe_s.getsockname()[0]
            finally:
                probe_s.close()
            if local_ip and not local_ip.startswith(("127.", "169.254.")):
                parts = local_ip.split(".")
                if len(parts) == 4:
                    prefixes.append(".".join(parts[:3]))
        except OSError:
            pass
        if not prefixes:
            try:
                for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
                    ip = str(info[4][0])
                    if not ip.startswith(("127.", "169.254.")):
                        pref = ".".join(ip.split(".")[:3])
                        if pref not in prefixes:
                            prefixes.append(pref)
            except OSError:
                pass

        s3_fallback: tuple[str, int, str] | None = None
        for pref in prefixes[:1]:
            ips = [f"{pref}.{i}" for i in range(2, 255) if f"{pref}.{i}" != local_ip]
            for ip in _fast_port80_hosts(ips):
                try:
                    with urllib.request.urlopen(f"http://{ip}/status", timeout=0.35) as resp:
                        if resp.status != 200:
                            continue
                        data = json.loads(resp.read(1024).decode("utf-8", errors="ignore"))
                        if not data.get("ok"):
                            continue
                        hname = str(data.get("hostname", "")).strip()
                        if hname == "rover2wd":
                            return (ip, int(data.get("mode", MODE_MANUAL)), hname)
                        if hname == "rover2wd_s3" and s3_fallback is None:
                            s3_fallback = (ip, int(data.get("mode", MODE_MANUAL)), hname)
                except Exception:
                    continue
        return s3_fallback

    def _http_exchange_once(target_ip: str, role: str, cmd_payloads: list[bytes]) -> bytes | None:
        for payload in cmd_payloads:
            try:
                req = urllib.request.Request(
                    f"http://{target_ip}/cmd",
                    data=payload,
                    headers={"Content-Type": "application/octet-stream"},
                    method="POST",
                )
                with urllib.request.urlopen(req, timeout=0.25) as _:
                    pass
            except Exception:
                break
        try:
            with urllib.request.urlopen(f"http://{target_ip}/telemetry.bin", timeout=0.35) as resp:
                if resp.status == 200:
                    return resp.read(512)
                return b""
        except urllib.error.HTTPError as he:
            if he.code == 204:
                return b""
            return None
        except Exception:
            return None

    async def rover_lan_discovery_loop() -> None:
        if not isinstance(backend, StandaloneUdpRuntime) or sim_flag:
            return
        while True:
            await asyncio.sleep(4.0)
            if backend.enable_sim or backend.enable_serial:
                continue
            snap = shared_state.snapshot_telemetry()
            if snap.get("connected"):
                await asyncio.sleep(2.0)
                continue
            found = await asyncio.to_thread(_scan_lan_for_rover_http)
            if found is not None:
                found_ip, rover_mode, host_role = found
                with backend._io_lock:
                    if not backend.enable_sim and not backend.enable_serial:
                        backend._http_link_ip = found_ip
                        backend._http_link_role = host_role
                        backend.rover_ip = found_ip
                        backend._live_rover_ip = found_ip
                        backend._resolved_target_ip = found_ip
                        with shared_state.lock:
                            shared_state.rover_ip = found_ip
                        if backend._rx_sock is not None:
                            try:
                                hello = PcToRoverCmd(seq=0, mode=rover_mode, cmd_flags=0).pack()
                                backend._rx_sock.sendto(hello, (found_ip, backend.cmd_port))
                            except OSError:
                                pass
                with backend._cmd_lock:
                    backend._desired_mode = rover_mode
                    backend._last_handshake_ts = 0.0
                backend.transmit_tick()

    async def http_bridge_loop() -> None:
        if not isinstance(backend, StandaloneUdpRuntime) or sim_flag:
            return
        consec_err = 0
        while True:
            if backend.enable_sim or backend.enable_serial or backend._serial_conn is not None:
                consec_err = 0
                await asyncio.sleep(0.25)
                continue
            target_ip = backend._http_link_ip
            if not target_ip or target_ip == "127.0.0.1":
                consec_err = 0
                await asyncio.sleep(0.25)
                continue
            now = time.monotonic()
            if (now - backend._last_udp_rx_mono) < 0.9:
                consec_err = 0
                await asyncio.sleep(0.15)
                continue
            cmds: list[bytes] = []
            with backend._io_lock:
                while backend._http_cmd_queue:
                    cmds.append(backend._http_cmd_queue.popleft())
            raw = await asyncio.to_thread(_http_exchange_once, target_ip, backend._http_link_role, cmds)
            if raw is None:
                consec_err += 1
                if consec_err >= 8:
                    with backend._io_lock:
                        backend._http_link_ip = None
                        backend._http_link_role = ""
                    consec_err = 0
                await asyncio.sleep(0.25)
                continue
            consec_err = 0
            if raw:
                backend.ingest_http_bytes(raw, target_ip, backend._http_link_role)
            await asyncio.sleep(0.065)

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        backend.open()
        discovery.open()
        tasks: list[asyncio.Task[Any]] = []
        try:
            if isinstance(backend, StandaloneUdpRuntime):
                tasks.append(asyncio.create_task(standalone_io_loop(), name="standalone_udp_io"))
                if not sim_flag and not serial_flag and discovery_port is not None:
                    tasks.append(asyncio.create_task(rover_lan_discovery_loop(), name="rover_lan_discovery"))
                if not sim_flag and not serial_flag:
                    tasks.append(asyncio.create_task(http_bridge_loop(), name="rover_http_bridge"))
            tasks.append(asyncio.create_task(ws_broadcast_loop(), name="ws_broadcast"))
            tasks.append(asyncio.create_task(discovery_loop(), name="lan_discovery"))
            if vio_ws_url:
                tasks.append(asyncio.create_task(vio_hub_bridge_loop(), name="vio_hub_bridge"))
            yield
        finally:
            for t in tasks:
                t.cancel()
            for t in tasks:
                try:
                    await t
                except asyncio.CancelledError:
                    pass
            discovery.close()
            backend.close()

    app = FastAPI(title="Aether ROS2 Unified Fleet Control Station", lifespan=lifespan)
    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_methods=["*"],
        allow_headers=["*"],
    )

    @app.middleware("http")
    async def no_cache_ui_assets(request: Request, call_next):
        resp = await call_next(request)
        p = request.url.path
        if p == "/" or p.endswith((".html", ".js", ".css")):
            resp.headers["Cache-Control"] = "no-store"
        return resp
    app.state.shared_state = shared_state
    app.state.backend = backend
    app.state.discovery = discovery

    static_dir = DASHBOARD_DIR / "static"
    assets_dir = DASHBOARD_DIR / "assets"
    if static_dir.exists():
        app.mount("/static", StaticFiles(directory=str(static_dir)), name="static")
    if assets_dir.exists():
        app.mount("/assets", StaticFiles(directory=str(assets_dir)), name="assets")

    @app.get("/")
    async def serve_index() -> FileResponse:
        return FileResponse(static_dir / "index.html")

    @app.get("/favicon.ico")
    async def serve_favicon() -> FileResponse:
        return FileResponse(assets_dir / "rover_icon.ico")

    @app.get("/api/health")
    async def api_health() -> JSONResponse:
        snap = shared_state.snapshot_telemetry()
        return JSONResponse(
            {
                "ok": True,
                "runtime_mode": snap["runtime_mode"],
                "connected": snap["connected"],
                "rover_ip": snap["rover_ip"],
                "serial_port": snap["serial_port"],
                "mode": snap["mode"],
                "mode_name": snap["mode_name"],
                "seq": snap["seq"],
                "host": collect_host_stats(),
            }
        )

    @app.get("/api/serial_ports")
    async def api_serial_ports() -> JSONResponse:
        ports = list_rover_serial_ports()
        preferred = find_preferred_rover_serial_port()
        return JSONResponse({"ok": True, "preferred": preferred, "ports": ports})

    @app.get("/api/s3_map")
    async def api_s3_map() -> Response:
        blob = build_s3_map_blob()
        return Response(
            content=blob,
            media_type="application/octet-stream",
            headers={"Cache-Control": "no-store", "Content-Length": str(len(blob))},
        )

    @app.get("/api/export_3d")
    async def api_export_3d(fmt: str = "glb") -> FileResponse:
        ext = "ply" if str(fmt).strip().lower() == "ply" else "glb"
        export_dir = DASHBOARD_DIR / "exports"
        out_path = export_dir / f"rover2wd_room_3d.{ext}"
        if isinstance(backend, StandaloneUdpRuntime):
            backend.scanner_3d.surfel_map.export_mesh(out_path, fmt=ext)
        else:
            Tof3DScanner().surfel_map.export_mesh(out_path, fmt=ext)
        media = "application/octet-stream" if ext == "ply" else "model/gltf-binary"
        return FileResponse(out_path, media_type=media, filename=out_path.name)

    @app.post("/api/serial/release")
    async def api_serial_release(pause_seconds: float = 90.0) -> JSONResponse:
        if isinstance(backend, StandaloneUdpRuntime):
            backend.release_serial(pause_seconds=pause_seconds)
        return JSONResponse({"ok": True, "paused_seconds": pause_seconds})

    @app.get("/api/fleet/config")
    async def api_fleet_config() -> JSONResponse:
        return JSONResponse(
            {
                "ok": True,
                "role": "rover2wd",
                "unified": True,
                "models": {
                    "rover2wd": "/static/rover2wd_model.glb",
                    "mecanum": "/static/rover_model.glb",
                },
                "default_mecanum_port": 8090,
            }
        )

    @app.post("/api/ota")
    async def api_ota_proxy(request: Request) -> JSONResponse:
        target_host = request.query_params.get("target", shared_state.rover_ip or "rover2wd.local")
        if target_host == "127.0.0.1" and sim_flag:
            raw = await request.body()
            return JSONResponse(
                {
                    "ok": True,
                    "simulated": True,
                    "bytes_received": len(raw),
                    "target": f"http://{target_host}/update",
                    "detail": "Simulated OTA firmware verification succeeded",
                }
            )

        body = await request.body()
        if not body:
            return JSONResponse({"ok": False, "detail": "Empty firmware payload"}, status_code=400)

        content_type = request.headers.get("content-type", "")
        if "multipart/form-data" not in content_type.lower():
            boundary = "----Rover2WDOtaBoundary9842"
            filename = request.headers.get("x-filename", "firmware.bin")
            prefix = (
                f"--{boundary}\r\n"
                f'Content-Disposition: form-data; name="update"; filename="{filename}"\r\n'
                f"Content-Type: application/octet-stream\r\n\r\n"
            ).encode("utf-8")
            suffix = f"\r\n--{boundary}--\r\n".encode("utf-8")
            body = prefix + body + suffix
            content_type = f"multipart/form-data; boundary={boundary}"

        ota_url = f"http://{target_host}/update"

        def _forward_ota() -> tuple[int, str]:
            req = urllib.request.Request(
                ota_url,
                data=body,
                headers={"Content-Type": content_type},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=30.0) as resp:
                return resp.status, resp.read().decode("utf-8", errors="replace")

        try:
            status_code, resp_text = await asyncio.to_thread(_forward_ota)
            return JSONResponse({"ok": 200 <= status_code < 300, "status": status_code, "detail": resp_text[:400]})
        except urllib.error.URLError as exc:
            return JSONResponse({"ok": False, "detail": f"OTA unreachable ({ota_url}): {exc}"}, status_code=502)

    @app.websocket("/ws")
    async def websocket_endpoint(websocket: WebSocket) -> None:
        await websocket.accept()
        ws_clients.add(websocket)
        try:
            await websocket.send_text(json.dumps(shared_state.snapshot_telemetry()))
            await websocket.send_text(json.dumps(shared_state.snapshot_map()))
            while True:
                raw_text = await websocket.receive_text()
                try:
                    msg = json.loads(raw_text)
                except ValueError:
                    await websocket.send_text(json.dumps({"type": "ack", "cmd": "invalid", "ok": False, "detail": "Invalid JSON"}))
                    continue

                cmd = str(msg.get("cmd") or msg.get("type") or "").strip()
                try:
                    ok, detail = backend.handle_command(cmd, msg)
                except Exception as exc:
                    ok, detail = False, str(exc)

                await websocket.send_text(json.dumps({"type": "ack", "cmd": cmd, "ok": ok, "detail": detail}))
                if cmd in ("map_source", "zero_odom", "clear_map", "switch_runtime", "set_tof_yaw"):
                    await websocket.send_text(json.dumps(shared_state.snapshot_telemetry()))
                    await websocket.send_text(json.dumps(shared_state.snapshot_map()))
        except WebSocketDisconnect:
            pass
        finally:
            ws_clients.discard(websocket)

    return app


def parse_cli_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Rover2WD FastAPI + WebSocket Control Station")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--sim", action="store_true")
    parser.add_argument("--rover-ip", default="rover2wd.local")
    parser.add_argument("--use-ros2", action="store_true")
    parser.add_argument("--standalone", action="store_true")
    parser.add_argument("--cmd-port", type=int, default=ROVER2WD_UDP_CMD_PORT)
    parser.add_argument("--telem-port", type=int, default=ROVER2WD_UDP_TELEM_PORT)
    parser.add_argument("--serial", nargs="?", const="auto", default=None, help="USB Serial COM port (e.g. COM5 or auto)")
    parser.add_argument("--serial-baud", type=int, default=115200)
    parser.add_argument("--no-auto-serial", action="store_true")
    parser.add_argument("--vio-ws-url", default="ws://127.0.0.1:8443/ws/tof")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> None:
    args = parse_cli_args(argv)
    vio_url = args.vio_ws_url.strip() if args.vio_ws_url else None
    app = create_dashboard_app(
        rover_ip=args.rover_ip,
        enable_sim=args.sim,
        use_ros2=args.use_ros2,
        standalone=args.standalone,
        cmd_port=args.cmd_port,
        telem_port=args.telem_port,
        serial_port=args.serial,
        serial_baud=args.serial_baud,
        auto_serial=not args.no_auto_serial,
        http_port=args.port,
        vio_ws_url=vio_url,
    )
    uvicorn.run(app, host=args.host, port=args.port, log_level="info")


if __name__ == "__main__":
    main()
