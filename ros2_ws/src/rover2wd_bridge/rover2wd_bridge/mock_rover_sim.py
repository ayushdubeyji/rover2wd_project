from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
import socket
import threading
import time
from typing import Sequence

from .fallback_mapper import wrap_angle_pi
from .protocol_codec import (
    AUX_FLAG_REAR_STOP,
    AUX_SENS_US_FRONT,
    AUX_SENS_US_REAR,
    CMD_FLAG_360_SCAN_SPIN,
    CMD_FLAG_ESTOP,
    CMD_FLAG_USE_MAG,
    CMD_FLAG_ZERO_ODOM,
    MODE_ANIMAL,
    MODE_BENCH_TEST,
    MODE_ESTOP,
    MODE_HIGH_SPEED_SCURVE,
    MODE_MANUAL,
    MODE_ROS2_NAV,
    MODE_SEMI_AUTO_ASSIST,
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
    S3_FLAG_360_SCAN,
    S3_FLAG_ESTOP,
    S3_FLAG_RETURN_HOME,
    TUNE_FLAG_USE_MAG,
    PcToRoverCmd,
    PcToRoverTuning,
    RoverToAuxSensors,
    RoverToPcTelemetry,
    S3ToRoverCmd,
    decode_packet,
)
from .tof_processing import TofFrustumProjector, build_frustum_unit_rays


@dataclass(frozen=True)
class Box3D:
    xmin: float
    xmax: float
    ymin: float
    ymax: float
    zmin: float
    zmax: float


def default_furnished_room() -> list[Box3D]:
    return [
        Box3D(-3.85, 3.85, 3.72, 3.85, 0.0, 0.42),
        Box3D(-3.85, 3.85, -3.85, -3.72, 0.0, 0.42),
        Box3D(3.72, 3.85, -3.85, 3.85, 0.0, 0.42),
        Box3D(-3.85, -3.72, -3.85, 3.85, 0.0, 0.42),
        Box3D(-1.20, 1.85, 1.48, 1.62, 0.0, 0.38),
        Box3D(-2.65, -1.10, -1.62, -1.48, 0.0, 0.38),
        Box3D(1.25, 1.60, -0.08, 0.36, 0.0, 0.32),
        Box3D(2.15, 2.55, -1.45, -1.00, 0.0, 0.36),
        Box3D(-1.65, -1.20, 0.55, 0.98, 0.0, 0.34),
        Box3D(0.15, 0.70, -2.25, -1.80, 0.0, 0.38),
        Box3D(-2.35, -1.85, -0.35, 0.15, 0.0, 0.32),
        Box3D(2.35, 2.80, 2.15, 2.60, 0.0, 0.38),
    ]


def _ray_aabb_intersect(
    ox: float,
    oy: float,
    oz: float,
    dx: float,
    dy: float,
    dz: float,
    box: Box3D,
    max_t: float,
) -> float | None:
    tmin = 0.0
    tmax = max_t

    if abs(dx) < 1e-9:
        if ox < box.xmin or ox > box.xmax:
            return None
    else:
        inv_d = 1.0 / dx
        t1 = (box.xmin - ox) * inv_d
        t2 = (box.xmax - ox) * inv_d
        if t1 > t2:
            t1, t2 = t2, t1
        if t1 > tmin:
            tmin = t1
        if t2 < tmax:
            tmax = t2
        if tmin > tmax:
            return None

    if abs(dy) < 1e-9:
        if oy < box.ymin or oy > box.ymax:
            return None
    else:
        inv_d = 1.0 / dy
        t1 = (box.ymin - oy) * inv_d
        t2 = (box.ymax - oy) * inv_d
        if t1 > t2:
            t1, t2 = t2, t1
        if t1 > tmin:
            tmin = t1
        if t2 < tmax:
            tmax = t2
        if tmin > tmax:
            return None

    if abs(dz) < 1e-9:
        if oz < box.zmin or oz > box.zmax:
            return None
    else:
        inv_d = 1.0 / dz
        t1 = (box.zmin - oz) * inv_d
        t2 = (box.zmax - oz) * inv_d
        if t1 > t2:
            t1, t2 = t2, t1
        if t1 > tmin:
            tmin = t1
        if t2 < tmax:
            tmax = t2
        if tmin > tmax:
            return None

    if tmin >= 0.02:
        return tmin
    if tmax >= 0.02:
        return tmax
    return None


class MockRoverSim:
    WHEEL_RADIUS_M = 0.0325
    WHEEL_CIRCUMFERENCE_M = 2.0 * math.pi * WHEEL_RADIUS_M
    ROBOT_COLLISION_RADIUS_M = 0.095
    MAX_LINEAR_VEL_MPS = 0.95
    MAX_ANGULAR_VEL_RADPS = 4.20

    def __init__(
        self,
        cmd_host: str = "0.0.0.0",
        cmd_port: int = ROVER2WD_UDP_CMD_PORT,
        telem_host: str = "127.0.0.1",
        telem_port: int = ROVER2WD_UDP_TELEM_PORT,
        physics_rate_hz: float = 60.0,
        telem_rate_hz: float = 25.0,
        obstacles: Sequence[Box3D] | None = None,
        bind_sockets: bool = True,
    ) -> None:
        self.cmd_host = cmd_host
        self.cmd_port = int(cmd_port)
        self.telem_host = telem_host
        self.telem_port = int(telem_port)
        self.physics_rate_hz = float(physics_rate_hz)
        self.telem_rate_hz = float(telem_rate_hz)
        self.obstacles = list(obstacles) if obstacles is not None else default_furnished_room()

        self._lock = threading.Lock()
        self.x_m = 0.0
        self.y_m = 0.0
        self.yaw_rad = 0.0
        self.odom_offset_x = 0.0
        self.odom_offset_y = 0.0
        self.odom_offset_yaw = 0.0

        self.linear_vel_mps = 0.0
        self.angular_vel_radps = 0.0
        self.enc_left_ticks = 0
        self.enc_right_ticks = 0
        self._left_dist_accum_m = 0.0
        self._right_dist_accum_m = 0.0
        self.pwm_left_permille = 0
        self.pwm_right_permille = 0

        self.mode = MODE_MANUAL
        self._prev_mode_before_spin = MODE_MANUAL
        self.estop_latched = False
        self.spin_360_active = False
        self._spin_360_accum_rad = 0.0
        self._spin_360_flag_prev = False
        self._escape_reverse_rem_s = 0.0
        self._escape_pivot_rem_s = 0.0
        self._escape_pivot_dir = 1.0
        self._force_caster_stuck = False
        self._caster_vib_ema = 0.0
        self._caster_prev_ax = 0.0
        self._caster_prev_ay = 0.0
        self._caster_prev_gz = 0.0
        self._caster_col_ref: list[float] | None = None
        self._caster_ref_t_s = 0.0
        self._caster_stuck_s = 0.0
        self._sim_t_s = 0.0
        self.caster_stuck_escape_count = 0

        self._nav_goal: tuple[float, float, float] | None = None

        self.tuning = PcToRoverTuning()
        self._cmd_linear_mps = 0.0
        self._cmd_angular_radps = 0.0
        self._cmd_throttle_permille = 0
        self._cmd_steer_permille = 0
        self._last_cmd_monotonic = time.monotonic()

        self._projector = TofFrustumProjector()
        self._rays_4, _ = build_frustum_unit_rays(4)
        self._rays_8, _ = build_frustum_unit_rays(8)
        self._latest_tof_mm = [ROVER2WD_TOF_INVALID_MM] * ROVER2WD_TOF_CELLS_8X8
        self._latest_tof_res = ROVER2WD_TOF_CELLS_8X8
        self.front_us_mm = ROVER2WD_TOF_INVALID_MM
        self.rear_mm = ROVER2WD_TOF_INVALID_MM
        self.aux_sensor_mask = AUX_SENS_US_FRONT | AUX_SENS_US_REAR
        self.aux_cliff_mask = 0
        self._aux_seq = 0

        self._start_monotonic = time.monotonic()
        self._telem_seq = 0

        self._rx_sock: socket.socket | None = None
        self._tx_sock: socket.socket | None = None
        self._running = False
        self._thread: threading.Thread | None = None

        if bind_sockets:
            self._open_sockets()

        self._update_tof_raycast(ROVER2WD_TOF_CELLS_8X8)

    def _open_sockets(self) -> None:
        rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        rx.bind((self.cmd_host, self.cmd_port))
        rx.setblocking(False)
        self.cmd_port = rx.getsockname()[1]
        self._rx_sock = rx

        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        tx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        tx.setblocking(False)
        self._tx_sock = tx

    def close_sockets(self) -> None:
        if self._rx_sock is not None:
            try:
                self._rx_sock.close()
            except OSError:
                pass
            self._rx_sock = None
        if self._tx_sock is not None:
            try:
                self._tx_sock.close()
            except OSError:
                pass
            self._tx_sock = None

    def set_caster_stuck(self, stuck: bool) -> None:
        with self._lock:
            self._force_caster_stuck = bool(stuck)
            if not stuck:
                self._caster_stuck_s = 0.0

    def set_pose(self, x_m: float, y_m: float, yaw_rad: float) -> None:
        with self._lock:
            self.x_m = float(x_m)
            self.y_m = float(y_m)
            self.yaw_rad = wrap_angle_pi(float(yaw_rad))
            self.odom_offset_x = 0.0
            self.odom_offset_y = 0.0
            self.odom_offset_yaw = 0.0
            self._update_tof_raycast(self._latest_tof_res)

    def set_nav_goal(self, x_m: float, y_m: float, yaw_rad: float = 0.0) -> None:
        with self._lock:
            self.estop_latched = False
            self.spin_360_active = False
            self.mode = MODE_ROS2_NAV
            self._nav_goal = (float(x_m), float(y_m), wrap_angle_pi(float(yaw_rad)))
            self._last_cmd_monotonic = time.monotonic()

    def start_return_home(self) -> None:
        self.set_nav_goal(0.0, 0.0, 0.0)

    def trigger_360_scan(self) -> None:
        with self._lock:
            if not self.estop_latched and not self.spin_360_active:
                self._prev_mode_before_spin = self.mode if self.mode != MODE_ESTOP else MODE_MANUAL
                self.spin_360_active = True
                self._spin_360_accum_rad = 0.0

    def apply_packet_bytes(self, raw: bytes, sender_addr: tuple[str, int] | None = None) -> None:
        pkt = decode_packet(raw, verify_crc=True)
        with self._lock:
            if sender_addr is not None and sender_addr[0] and sender_addr[0] != "0.0.0.0":
                self.telem_host = sender_addr[0]
            if isinstance(pkt, PcToRoverCmd):
                self._apply_pc_cmd_locked(pkt)
            elif isinstance(pkt, PcToRoverTuning):
                self._apply_tuning_locked(pkt)
            elif isinstance(pkt, S3ToRoverCmd):
                self._apply_s3_cmd_locked(pkt)

    def _apply_tuning_locked(self, pkt: PcToRoverTuning) -> None:
        self.tuning = pkt
        self._projector.set_pitch_deg(pkt.tof_pitch_deg)

    def _apply_pc_cmd_locked(self, pkt: PcToRoverCmd) -> None:
        self._last_cmd_monotonic = time.monotonic()
        if (pkt.cmd_flags & CMD_FLAG_ESTOP) or pkt.mode == MODE_ESTOP:
            self.estop_latched = True
            self.spin_360_active = False
            self._nav_goal = None
            self.mode = MODE_ESTOP
            self._cmd_linear_mps = 0.0
            self._cmd_angular_radps = 0.0
            self._cmd_throttle_permille = 0
            self._cmd_steer_permille = 0
            return

        if self.estop_latched and pkt.mode != MODE_ESTOP and not (pkt.cmd_flags & CMD_FLAG_ESTOP):
            self.estop_latched = False

        if pkt.cmd_flags & CMD_FLAG_ZERO_ODOM:
            self.odom_offset_x = self.x_m
            self.odom_offset_y = self.y_m
            self.odom_offset_yaw = self.yaw_rad

        if pkt.cmd_flags & CMD_FLAG_USE_MAG:
            self.tuning.flags |= TUNE_FLAG_USE_MAG

        spin_flag_now = bool(pkt.cmd_flags & CMD_FLAG_360_SCAN_SPIN)
        if spin_flag_now and not self._spin_360_flag_prev and not self.spin_360_active:
            self._prev_mode_before_spin = pkt.mode if pkt.mode != MODE_ESTOP else MODE_MANUAL
            self.spin_360_active = True
            self._spin_360_accum_rad = 0.0
        self._spin_360_flag_prev = spin_flag_now

        if not self.spin_360_active:
            if pkt.mode != self.mode and pkt.mode != MODE_ROS2_NAV:
                self._nav_goal = None
            self.mode = pkt.mode

        self._cmd_linear_mps = float(pkt.linear_vel_mps)
        self._cmd_angular_radps = float(pkt.angular_vel_radps)
        self._cmd_throttle_permille = int(pkt.throttle_permille)
        self._cmd_steer_permille = int(pkt.steer_permille)
        if self.mode == MODE_ROS2_NAV and (abs(pkt.linear_vel_mps) > 1e-4 or abs(pkt.angular_vel_radps) > 1e-4):
            self._nav_goal = None

    def _apply_s3_cmd_locked(self, pkt: S3ToRoverCmd) -> None:
        self._last_cmd_monotonic = time.monotonic()
        if (pkt.flags & S3_FLAG_ESTOP) or pkt.mode == MODE_ESTOP:
            self.estop_latched = True
            self.spin_360_active = False
            self._nav_goal = None
            self.mode = MODE_ESTOP
            return
        self.estop_latched = False
        if pkt.max_pwm_pct >= 10:
            self.tuning.max_pwm_pct = min(100, int(pkt.max_pwm_pct))
        if pkt.flags & S3_FLAG_360_SCAN:
            if not self.spin_360_active:
                self._prev_mode_before_spin = pkt.mode
                self.spin_360_active = True
                self._spin_360_accum_rad = 0.0
            return
        if pkt.flags & S3_FLAG_RETURN_HOME:
            self.mode = MODE_ROS2_NAV
            self._nav_goal = (0.0, 0.0, 0.0)
            return
        if not self.spin_360_active:
            self.mode = pkt.mode
        self._cmd_throttle_permille = int(pkt.throttle_permille)
        self._cmd_steer_permille = int(pkt.steer_permille)

    def _poll_udp_rx(self) -> None:
        if self._rx_sock is None:
            return
        while True:
            try:
                data, addr = self._rx_sock.recvfrom(512)
            except BlockingIOError:
                break
            except OSError:
                break
            try:
                self.apply_packet_bytes(data, addr)
            except ValueError:
                continue

    def _update_tof_raycast(self, tof_res: int) -> None:
        grid_dim = 4 if tof_res == ROVER2WD_TOF_CELLS_4X4 else 8
        rays = self._rays_4 if grid_dim == 4 else self._rays_8
        cos_yaw = math.cos(self.yaw_rad)
        sin_yaw = math.sin(self.yaw_rad)

        ox = self.x_m + 0.050 * cos_yaw
        oy = self.y_m + 0.050 * sin_yaw
        oz = 0.155

        pitch_rad = math.radians(self.tuning.tof_pitch_deg)
        cos_p = math.cos(pitch_rad)
        sin_p = math.sin(pitch_rad)

        out = [ROVER2WD_TOF_INVALID_MM] * ROVER2WD_TOF_CELLS_8X8
        max_range_m = 4.0

        for idx, (ux, uy, uz) in enumerate(rays):
            bx = ux * cos_p + uz * sin_p
            by = uy
            bz = -ux * sin_p + uz * cos_p

            dx = bx * cos_yaw - by * sin_yaw
            dy = bx * sin_yaw + by * cos_yaw
            dz = bz

            best_t = max_range_m
            if dz < -1e-6:
                t_floor = -oz / dz
                if 0.02 <= t_floor < best_t:
                    best_t = t_floor
            elif dz > 1e-6:
                t_ceil = (2.60 - oz) / dz
                if 0.02 <= t_ceil < best_t:
                    best_t = t_ceil

            for box in self.obstacles:
                t_hit = _ray_aabb_intersect(ox, oy, oz, dx, dy, dz, box, best_t)
                if t_hit is not None and t_hit < best_t:
                    best_t = t_hit

            if best_t >= max_range_m:
                out[idx] = ROVER2WD_TOF_INVALID_MM
            else:
                mm = int(round(best_t * 1000.0))
                out[idx] = max(25, min(ROVER2WD_TOF_INVALID_MM, mm))

        self._latest_tof_mm = out
        self._latest_tof_res = ROVER2WD_TOF_CELLS_4X4 if grid_dim == 4 else ROVER2WD_TOF_CELLS_8X8

        def _cast_us(ox: float, oy: float, center_yaw: float) -> int:
            best_t = 2.0
            for off in (-0.18, 0.0, 0.18):
                ayaw = center_yaw + off
                adx = math.cos(ayaw)
                ady = math.sin(ayaw)
                for box in self.obstacles:
                    t_hit = _ray_aabb_intersect(ox, oy, 0.075, adx, ady, 0.0, box, best_t)
                    if t_hit is not None and t_hit < best_t:
                        best_t = t_hit
            if best_t >= 2.0:
                return ROVER2WD_TOF_INVALID_MM
            return max(25, min(ROVER2WD_TOF_INVALID_MM, int(round(best_t * 1000.0))))

        self.front_us_mm = _cast_us(self.x_m + 0.065 * cos_yaw, self.y_m + 0.065 * sin_yaw, self.yaw_rad)
        self.rear_mm = _cast_us(self.x_m - 0.065 * cos_yaw, self.y_m - 0.065 * sin_yaw, self.yaw_rad + math.pi)
        estop_mm = max(140, int(self.tuning.emergency_stop_mm))
        self.aux_sensor_mask = (
            AUX_SENS_US_FRONT
            | AUX_SENS_US_REAR
            | (AUX_FLAG_REAR_STOP if self.rear_mm < estop_mm else 0)
        )

    def _collides(self, nx: float, ny: float) -> bool:
        r = self.ROBOT_COLLISION_RADIUS_M
        for box in self.obstacles:
            if box.zmax < 0.02:
                continue
            cx = min(max(nx, box.xmin), box.xmax)
            cy = min(max(ny, box.ymin), box.ymax)
            if (nx - cx) ** 2 + (ny - cy) ** 2 < r * r:
                return True
        return False

    def _compute_control_targets_locked(self, dt: float) -> tuple[float, float]:
        pwm_scale = max(0.10, min(1.15, self.tuning.max_pwm_pct / 85.0))
        max_v = self.MAX_LINEAR_VEL_MPS * pwm_scale
        max_w = self.MAX_ANGULAR_VEL_RADPS * min(1.15, pwm_scale)

        if self.estop_latched or self.mode == MODE_ESTOP:
            return (0.0, 0.0)

        if self.spin_360_active:
            return (0.0, 1.85)

        proj = self._projector.project(
            self._latest_tof_mm,
            tof_resolution=self._latest_tof_res,
            tof_pitch_deg=self.tuning.tof_pitch_deg,
        )
        min_front = proj.min_front_mm
        if (self.aux_sensor_mask & AUX_SENS_US_FRONT) != 0 and self.front_us_mm < min_front:
            min_front = self.front_us_mm
        left_clear = proj.left_clear_mm
        right_clear = proj.right_clear_mm
        estop_mm = max(140, int(self.tuning.emergency_stop_mm))
        rear_blocked = (self.aux_sensor_mask & AUX_SENS_US_REAR) != 0 and (self.rear_mm < estop_mm)

        if self.mode == MODE_ANIMAL:
            phase_ms = int((self._sim_t_s * 1000.0) % 7000.0)
            if min_front < 350:
                turn_sign = 1.0 if left_clear >= right_clear else -1.0
                return (0.0 if rear_blocked else -0.18, 1.45 * turn_sign)
            if 5200 <= phase_ms < 6000:
                return (0.0, 1.15)
            if 6000 <= phase_ms < 6800:
                return (0.0, -1.15)
            sector_diff = (left_clear - right_clear) / 1400.0
            weave = 0.25 * math.sin(self._sim_t_s * 2.8)
            v_cmd = min(0.28, 0.24 * pwm_scale)
            w_cmd = max(-1.6, min(1.6, self.tuning.scurve_kp * sector_diff * 1.4 + weave))
            return (v_cmd, w_cmd)

        if self.mode == MODE_HIGH_SPEED_SCURVE:
            if self._escape_reverse_rem_s > 0.0:
                if rear_blocked:
                    self._escape_reverse_rem_s = 0.0
                else:
                    self._escape_reverse_rem_s -= dt
                    return (-0.28, 0.0)
            if self._escape_pivot_rem_s > 0.0:
                self._escape_pivot_rem_s -= dt
                return (0.0, 2.2 * self._escape_pivot_dir)

            if min_front < estop_mm:
                self._escape_reverse_rem_s = 0.0 if rear_blocked else 0.38
                self._escape_pivot_rem_s = 0.42
                self._escape_pivot_dir = 1.0 if left_clear >= right_clear else -1.0
                return (0.0, 2.2 * self._escape_pivot_dir) if rear_blocked else (-0.28, 0.0)

            ax_cur = getattr(self, "_accel_x", 0.0)
            ay_cur = getattr(self, "_accel_y", 0.0)
            gz_cur = self.angular_vel_radps
            inst_vib = abs(ax_cur - self._caster_prev_ax) + abs(ay_cur - self._caster_prev_ay) + 2.0 * abs(gz_cur - self._caster_prev_gz)
            self._caster_vib_ema = 0.80 * self._caster_vib_ema + 0.20 * inst_vib
            self._caster_prev_ax, self._caster_prev_ay, self._caster_prev_gz = ax_cur, ay_cur, gz_cur
            if self._caster_col_ref is None or len(self._caster_col_ref) != len(proj.scan_ranges) or (self._sim_t_s - self._caster_ref_t_s) >= 0.70:
                self._caster_col_ref = [r * 1000.0 for r in proj.scan_ranges]
                self._caster_ref_t_s = self._sim_t_s
            valid_cols = 0
            max_col_delta = 0.0
            for cur_r, ref_mm in zip(proj.scan_ranges, self._caster_col_ref):
                if math.isfinite(cur_r) and math.isfinite(ref_mm):
                    valid_cols += 1
                    max_col_delta = max(max_col_delta, abs(cur_r * 1000.0 - ref_mm))
            driving_fwd = (self.pwm_left_permille > 200 and self.pwm_right_permille > 200) or self._force_caster_stuck
            caster_cond = driving_fwd and abs(gz_cur) < 0.20 and (
                abs(self.linear_vel_mps) < 0.04 or (valid_cols >= 2 and max_col_delta < 28.0 and self._caster_vib_ema > 0.45)
            )
            if caster_cond:
                self._caster_stuck_s += dt
                if self._caster_stuck_s >= 0.65:
                    self._caster_stuck_s = 0.0
                    self.caster_stuck_escape_count += 1
                    self._escape_reverse_rem_s = 0.0 if rear_blocked else 0.42
                    self._escape_pivot_rem_s = 0.45
                    self._escape_pivot_dir = 1.0 if left_clear >= right_clear else -1.0
                    if self.caster_stuck_escape_count >= 2:
                        self.spin_360_active = True
                        self._spin_360_accum_rad = 0.0
                        self._prev_mode_before_spin = self.mode
                        return (0.0, 1.85)
                    return (0.0, 2.2 * self._escape_pivot_dir) if rear_blocked else (-0.28, 0.0)
            else:
                self._caster_stuck_s = 0.0

            if min_front >= 950:
                target_v = 0.52 * pwm_scale
            elif min_front >= 550:
                ratio = (min_front - 550.0) / 400.0
                target_v = (0.30 + 0.22 * ratio) * pwm_scale
            else:
                ratio = max(0.15, (min_front - estop_mm) / max(1.0, 550.0 - estop_mm))
                target_v = 0.28 * ratio * pwm_scale

            sector_diff = (left_clear - right_clear) / 1500.0
            repulse = 0.0
            if min_front < 1150:
                turn_sign = 1.0 if left_clear >= right_clear else -1.0
                repulse = turn_sign * ((1150.0 - min_front) / 1150.0) * 1.65
            target_w = self.tuning.scurve_kp * (sector_diff * 2.1 + repulse)
            target_w = max(-max_w, min(max_w, target_w))
            return (min(max_v, target_v), target_w)

        if self.mode == MODE_SEMI_AUTO_ASSIST:
            if abs(self._cmd_throttle_permille) > 5 or abs(self._cmd_steer_permille) > 5:
                req_v = (self._cmd_throttle_permille / 1000.0) * max_v
                req_w = (self._cmd_steer_permille / 1000.0) * max_w
            else:
                req_v = self._cmd_linear_mps
                req_w = self._cmd_angular_radps

            if req_v < -0.02 and rear_blocked:
                req_v = 0.0
            elif req_v > 0.02:
                if min_front < estop_mm:
                    turn_sign = 1.0 if left_clear >= right_clear else -1.0
                    return (0.0, 1.8 * turn_sign)
                if min_front < 1050:
                    speed_scale = max(0.25, (min_front - estop_mm) / max(1.0, 1050.0 - estop_mm))
                    req_v *= speed_scale
                    turn_sign = 1.0 if left_clear >= right_clear else -1.0
                    avoid_w = turn_sign * ((1050.0 - min_front) / 1050.0) * 2.1 + ((left_clear - right_clear) / 2000.0)
                    req_w = 0.35 * req_w + avoid_w
            return (max(-max_v, min(max_v, req_v)), max(-max_w, min(max_w, req_w)))

        if self.mode == MODE_ROS2_NAV:
            if self._nav_goal is not None:
                gx, gy, gyaw = self._nav_goal
                dx = gx - self.x_m
                dy = gy - self.y_m
                dist = math.hypot(dx, dy)
                if dist < 0.08:
                    yaw_err = wrap_angle_pi(gyaw - self.yaw_rad)
                    if abs(yaw_err) < 0.06:
                        self._nav_goal = None
                        return (0.0, 0.0)
                    return (0.0, max(-1.8, min(1.8, 2.6 * yaw_err)))

                goal_heading = math.atan2(dy, dx)
                heading_err = wrap_angle_pi(goal_heading - self.yaw_rad)

                avoid_bias = 0.0
                if min_front < 750:
                    turn_sign = 1.0 if left_clear >= right_clear else -1.0
                    avoid_bias = turn_sign * ((750.0 - min_front) / 750.0) * 1.8
                if min_front < estop_mm:
                    turn_sign = 1.0 if left_clear >= right_clear else -1.0
                    return (0.0 if rear_blocked else -0.12, 1.9 * turn_sign)

                steer_err = heading_err + avoid_bias
                if abs(heading_err) > 0.85 and min_front > estop_mm:
                    return (0.05, max(-2.2, min(2.2, 2.4 * heading_err)))
                v_cmd = min(0.45, max(0.12, 0.75 * dist)) * max(0.25, math.cos(heading_err))
                w_cmd = max(-2.4, min(2.4, 2.2 * steer_err))
                return (v_cmd, w_cmd)

            age_s = time.monotonic() - self._last_cmd_monotonic
            if age_s > 0.50:
                return (0.0, 0.0)
            v_cmd = max(-max_v, min(max_v, self._cmd_linear_mps))
            w_cmd = max(-max_w, min(max_w, self._cmd_angular_radps))
            if v_cmd > 0.0 and min_front < 160:
                v_cmd = 0.0
            elif v_cmd < -0.02 and rear_blocked:
                v_cmd = 0.0
            return (v_cmd, w_cmd)

        if self.mode == MODE_BENCH_TEST:
            return (0.15, 0.0)

        age_s = time.monotonic() - self._last_cmd_monotonic
        if age_s > 0.80:
            return (0.0, 0.0)
        if abs(self._cmd_throttle_permille) > 5 or abs(self._cmd_steer_permille) > 5:
            v_cmd = (self._cmd_throttle_permille / 1000.0) * max_v
            w_cmd = (self._cmd_steer_permille / 1000.0) * max_w
        else:
            v_cmd = self._cmd_linear_mps
            w_cmd = self._cmd_angular_radps
        if v_cmd < -0.02 and rear_blocked:
            v_cmd = 0.0
        return (max(-max_v, min(max_v, v_cmd)), max(-max_w, min(max_w, w_cmd)))

    def step(self, dt: float) -> None:
        self._poll_udp_rx()
        with self._lock:
            dt = max(1e-4, min(float(dt), 0.1))
            self._sim_t_s += dt
            tof_res = ROVER2WD_TOF_CELLS_4X4 if self.mode == MODE_HIGH_SPEED_SCURVE and not self.spin_360_active else ROVER2WD_TOF_CELLS_8X8
            self._update_tof_raycast(tof_res)

            target_v, target_w = self._compute_control_targets_locked(dt)

            alpha = min(1.0, dt / 0.09)
            prev_v = self.linear_vel_mps
            if self.estop_latched or self.mode == MODE_ESTOP:
                self.linear_vel_mps = 0.0
                self.angular_vel_radps = 0.0
            else:
                self.linear_vel_mps += alpha * (target_v - self.linear_vel_mps)
                self.angular_vel_radps += alpha * (target_w - self.angular_vel_radps)

            if self._force_caster_stuck and target_v > 0.0:
                self.linear_vel_mps = 0.0
                self.angular_vel_radps = 0.0
                self._accel_x = 1.2 if int(self._sim_t_s * 25.0) % 2 == 0 else -1.2
                self._accel_y = 0.4 if int(self._sim_t_s * 30.0) % 2 == 0 else -0.4

            dtheta = self.angular_vel_radps * dt
            mid_yaw = self.yaw_rad + 0.5 * dtheta
            nx = self.x_m + self.linear_vel_mps * dt * math.cos(mid_yaw)
            ny = self.y_m + self.linear_vel_mps * dt * math.sin(mid_yaw)

            if self.mode != MODE_BENCH_TEST and not (self._force_caster_stuck and target_v > 0.0):
                if not self._collides(nx, ny):
                    self.x_m = nx
                    self.y_m = ny
                elif not self._collides(nx, self.y_m):
                    self.x_m = nx
                    self.linear_vel_mps *= 0.3
                elif not self._collides(self.x_m, ny):
                    self.y_m = ny
                    self.linear_vel_mps *= 0.3
                else:
                    self.linear_vel_mps = 0.0

                self.yaw_rad = wrap_angle_pi(self.yaw_rad + dtheta)

            if self.spin_360_active:
                self._spin_360_accum_rad += abs(dtheta)
                if self._spin_360_accum_rad >= 2.0 * math.pi:
                    self.spin_360_active = False
                    self._spin_360_accum_rad = 0.0
                    self.mode = self._prev_mode_before_spin

            half_track = 0.5 * max(0.08, float(self.tuning.wheel_separation_m))
            v_left = self.linear_vel_mps - self.angular_vel_radps * half_track
            v_right = self.linear_vel_mps + self.angular_vel_radps * half_track

            slots = max(4, int(self.tuning.encoder_slots))
            meters_per_tick = self.WHEEL_CIRCUMFERENCE_M / slots
            self._left_dist_accum_m += v_left * dt
            self._right_dist_accum_m += v_right * dt

            dl_ticks = int(self._left_dist_accum_m / meters_per_tick)
            dr_ticks = int(self._right_dist_accum_m / meters_per_tick)
            if dl_ticks != 0:
                self.enc_left_ticks += dl_ticks
                self._left_dist_accum_m -= dl_ticks * meters_per_tick
            if dr_ticks != 0:
                self.enc_right_ticks += dr_ticks
                self._right_dist_accum_m -= dr_ticks * meters_per_tick

            max_cap = int(self.tuning.max_pwm_pct) * 10
            pwm_l = int(round((v_left / self.MAX_LINEAR_VEL_MPS) * max_cap * (1.0 + self.tuning.left_trim_pct * 0.01)))
            pwm_r = int(round((v_right / self.MAX_LINEAR_VEL_MPS) * max_cap * (1.0 + self.tuning.right_trim_pct * 0.01)))
            self.pwm_left_permille = max(-1000, min(1000, pwm_l))
            self.pwm_right_permille = max(-1000, min(1000, pwm_r))
            if not (self._force_caster_stuck and target_v > 0.0):
                self._accel_x = (self.linear_vel_mps - prev_v) / dt
                self._accel_y = self.linear_vel_mps * self.angular_vel_radps

            self._update_tof_raycast(tof_res)

    def build_telemetry_packet(self) -> RoverToPcTelemetry:
        with self._lock:
            self._telem_seq = (self._telem_seq + 1) & 0xFFFFFFFF
            elapsed_ms = int((time.monotonic() - self._start_monotonic) * 1000.0) & 0xFFFFFFFF

            status = STATUS_TOF_OK | STATUS_IMU_OK | STATUS_MAG_OK | STATUS_ESPNOW_READY | STATUS_ENC_DUAL
            if self.tuning.flags & TUNE_FLAG_USE_MAG:
                status |= STATUS_USE_MAG
            if self.estop_latched or self.mode == MODE_ESTOP:
                status |= STATUS_ESTOP_ACTIVE
            if self.spin_360_active:
                status |= STATUS_360_SPIN_ACTIVE

            cos_o = math.cos(-self.odom_offset_yaw)
            sin_o = math.sin(-self.odom_offset_yaw)
            dx = self.x_m - self.odom_offset_x
            dy = self.y_m - self.odom_offset_y
            odom_x = dx * cos_o - dy * sin_o
            odom_y = dx * sin_o + dy * cos_o
            odom_yaw = wrap_angle_pi(self.yaw_rad - self.odom_offset_yaw)

            half_yaw = 0.5 * odom_yaw
            qw = math.cos(half_yaw)
            qz = math.sin(half_yaw)

            return RoverToPcTelemetry(
                seq=self._telem_seq,
                timestamp_ms=elapsed_ms,
                mode=self.mode,
                status_flags=status,
                wifi_channel=6,
                tof_resolution=self._latest_tof_res,
                odom_x_m=odom_x,
                odom_y_m=odom_y,
                odom_yaw_rad=odom_yaw,
                linear_vel_mps=self.linear_vel_mps,
                angular_vel_radps=self.angular_vel_radps,
                enc_left_ticks=self.enc_left_ticks,
                enc_right_ticks=self.enc_right_ticks,
                pwm_left_permille=self.pwm_left_permille,
                pwm_right_permille=self.pwm_right_permille,
                quat_w=qw,
                quat_x=0.0,
                quat_y=0.0,
                quat_z=qz,
                gyro_x_radps=0.0,
                gyro_y_radps=0.0,
                gyro_z_radps=self.angular_vel_radps,
                accel_x_mps2=getattr(self, "_accel_x", 0.0),
                accel_y_mps2=getattr(self, "_accel_y", 0.0),
                accel_z_mps2=9.80665,
                battery_mv=7850,
                imu_i2c_addr=0x68,
                mag_i2c_addr=0x0D,
                tof_mm=list(self._latest_tof_mm),
            )

    def build_aux_packet(self) -> RoverToAuxSensors:
        with self._lock:
            self._aux_seq = (self._aux_seq + 1) & 0xFFFF
            return RoverToAuxSensors(
                seq=self._aux_seq,
                rear_mm=self.rear_mm,
                side_left_mm=self.front_us_mm,
                side_right_mm=ROVER2WD_TOF_INVALID_MM,
                sensor_mask=self.aux_sensor_mask,
                cliff_mask=self.aux_cliff_mask,
            )

    def send_telemetry_once(self) -> RoverToPcTelemetry:
        pkt = self.build_telemetry_packet()
        if self._tx_sock is not None:
            raw = pkt.pack()
            try:
                self._tx_sock.sendto(raw, (self.telem_host, self.telem_port))
            except OSError:
                pass
        return pkt

    def send_aux_once(self) -> RoverToAuxSensors:
        pkt = self.build_aux_packet()
        if self._tx_sock is not None:
            raw = pkt.pack()
            try:
                self._tx_sock.sendto(raw, (self.telem_host, self.telem_port))
            except OSError:
                pass
        return pkt

    def _run_loop(self) -> None:
        phys_period = 1.0 / max(10.0, self.physics_rate_hz)
        telem_period = 1.0 / max(1.0, self.telem_rate_hz)
        last_phys = time.monotonic()
        last_telem = last_phys
        last_aux = last_phys
        while self._running:
            now = time.monotonic()
            dt = now - last_phys
            if dt >= phys_period:
                last_phys = now
                self.step(dt)
            if now - last_telem >= telem_period:
                last_telem = now
                self.send_telemetry_once()
            if now - last_aux >= 0.10:
                last_aux = now
                self.send_aux_once()
            sleep_s = min(phys_period * 0.5, 0.005)
            time.sleep(sleep_s)

    def start(self) -> None:
        if self._running:
            return
        if self._rx_sock is None:
            self._open_sockets()
        self._running = True
        self._thread = threading.Thread(target=self._run_loop, name="mock_rover_sim", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        self.close_sockets()


def main(argv: Sequence[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Standalone 2WD differential-drive room simulator")
    parser.add_argument("--cmd-host", default="0.0.0.0")
    parser.add_argument("--cmd-port", type=int, default=ROVER2WD_UDP_CMD_PORT)
    parser.add_argument("--telem-host", default="127.0.0.1")
    parser.add_argument("--telem-port", type=int, default=ROVER2WD_UDP_TELEM_PORT)
    parser.add_argument("--rate-hz", type=float, default=60.0)
    parser.add_argument("--telem-hz", type=float, default=25.0)
    parser.add_argument("--duration", type=float, default=0.0)
    args = parser.parse_args(argv)

    sim = MockRoverSim(
        cmd_host=args.cmd_host,
        cmd_port=args.cmd_port,
        telem_host=args.telem_host,
        telem_port=args.telem_port,
        physics_rate_hz=args.rate_hz,
        telem_rate_hz=args.telem_hz,
        bind_sockets=True,
    )
    sim.start()
    start_t = time.monotonic()
    try:
        while True:
            if args.duration > 0.0 and (time.monotonic() - start_t) >= args.duration:
                break
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        sim.stop()


if __name__ == "__main__":
    main()
