from __future__ import annotations

import json
import math
import socket
import struct
import time
from typing import Any, Sequence

from .fallback_mapper import FallbackOccupancyMapper, wrap_angle_pi
from .protocol_codec import (
    AUX_SENS_CLIFF_REAR,
    AUX_SENS_L0X_REAR,
    AUX_SENS_US_FRONT,
    AUX_SENS_US_REAR,
    CMD_FLAG_360_SCAN_SPIN,
    CMD_FLAG_ESTOP,
    MODE_ESTOP,
    MODE_MANUAL,
    MODE_ROS2_NAV,
    MODE_SEMI_AUTO_ASSIST,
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
    SerialPacketFramer,
)
from .serial_transport import find_preferred_rover_serial_port, open_rover_serial
from .tof_processing import TofFrustumProjector, TofProjectionResult

MAX_LINEAR_VEL_MPS = 0.95
MAX_ANGULAR_VEL_RADPS = 4.20

try:
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, qos_profile_sensor_data
    from geometry_msgs.msg import TransformStamped, Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan, PointCloud2, PointField
    from std_msgs.msg import Float32MultiArray, String, UInt8
    from std_srvs.srv import SetBool, Trigger
    from tf2_ros import StaticTransformBroadcaster

    try:
        from nav2_msgs.action import NavigateToPose
        NAV2_ACTION_AVAILABLE = True
    except ImportError:
        NavigateToPose = None
        NAV2_ACTION_AVAILABLE = False

    RCLPY_AVAILABLE = True
except ImportError:
    rclpy = None
    Node = object
    RCLPY_AVAILABLE = False
    NAV2_ACTION_AVAILABLE = False


_XYZ_STRUCT = struct.Struct("<fff")


def pack_xyz_float32(points: Sequence[tuple[float, float, float]]) -> bytes:
    buf = bytearray(len(points) * 12)
    offset = 0
    for x, y, z in points:
        _XYZ_STRUCT.pack_into(buf, offset, float(x), float(y), float(z))
        offset += 12
    return bytes(buf)


def telemetry_to_summary_dict(pkt: RoverToPcTelemetry) -> dict[str, Any]:
    flags = pkt.status_flags
    return {
        "seq": pkt.seq,
        "timestamp_ms": pkt.timestamp_ms,
        "mode": pkt.mode,
        "battery_mv": pkt.battery_mv,
        "wifi_channel": pkt.wifi_channel,
        "tof_resolution": pkt.tof_resolution,
        "status_flags": flags,
        "tof_ok": bool(flags & STATUS_TOF_OK),
        "imu_ok": bool(flags & STATUS_IMU_OK),
        "mag_ok": bool(flags & STATUS_MAG_OK),
        "use_mag": bool(flags & STATUS_USE_MAG),
        "espnow_ready": bool(flags & STATUS_ESPNOW_READY),
        "enc_dual": bool(flags & STATUS_ENC_DUAL),
        "estop_active": bool(flags & STATUS_ESTOP_ACTIVE),
        "spin_360_active": bool(flags & STATUS_360_SPIN_ACTIVE),
        "odom": {
            "x_m": round(pkt.odom_x_m, 4),
            "y_m": round(pkt.odom_y_m, 4),
            "yaw_rad": round(pkt.odom_yaw_rad, 4),
            "linear_vel_mps": round(pkt.linear_vel_mps, 4),
            "angular_vel_radps": round(pkt.angular_vel_radps, 4),
        },
        "enc_ticks": {
            "left": pkt.enc_left_ticks,
            "right": pkt.enc_right_ticks,
        },
        "pwm": {
            "left_permille": pkt.pwm_left_permille,
            "right_permille": pkt.pwm_right_permille,
        },
        "imu_addr": f"0x{pkt.imu_i2c_addr:02X}",
        "mag_addr": f"0x{pkt.mag_i2c_addr:02X}",
    }


def tuning_json_to_packet(json_str: str, base: PcToRoverTuning | None = None) -> PcToRoverTuning:
    data = json.loads(json_str)
    pkt = PcToRoverTuning() if base is None else PcToRoverTuning(
        max_pwm_pct=base.max_pwm_pct,
        left_trim_pct=base.left_trim_pct,
        right_trim_pct=base.right_trim_pct,
        flags=base.flags,
        scurve_kp=base.scurve_kp,
        tof_pitch_deg=base.tof_pitch_deg,
        wheel_separation_m=base.wheel_separation_m,
        encoder_slots=base.encoder_slots,
        emergency_stop_mm=base.emergency_stop_mm,
        s3_peer_mac=base.s3_peer_mac,
    )
    if "max_pwm_pct" in data:
        pkt.max_pwm_pct = max(10, min(100, int(data["max_pwm_pct"])))
    if "left_trim_pct" in data:
        pkt.left_trim_pct = max(-30, min(30, int(data["left_trim_pct"])))
    if "right_trim_pct" in data:
        pkt.right_trim_pct = max(-30, min(30, int(data["right_trim_pct"])))
    if "scurve_kp" in data:
        pkt.scurve_kp = float(data["scurve_kp"])
    if "tof_pitch_deg" in data:
        pkt.tof_pitch_deg = float(data["tof_pitch_deg"])
    if "wheel_separation_m" in data:
        pkt.wheel_separation_m = float(data["wheel_separation_m"])
    if "encoder_slots" in data:
        pkt.encoder_slots = max(1, int(data["encoder_slots"]))
    if "emergency_stop_mm" in data:
        pkt.emergency_stop_mm = max(80, int(data["emergency_stop_mm"]))

    flags = pkt.flags
    flag_map = (
        ("use_magnetometer", TUNE_FLAG_USE_MAG),
        ("single_encoder", TUNE_FLAG_SINGLE_ENC),
        ("i2c_1mhz", TUNE_FLAG_I2C_1MHZ),
        ("invert_left", TUNE_FLAG_INVERT_LEFT),
        ("invert_right", TUNE_FLAG_INVERT_RIGHT),
    )
    for key, bit in flag_map:
        if key in data:
            if bool(data[key]):
                flags |= bit
            else:
                flags &= ~bit
    pkt.flags = flags

    if "s3_peer_mac" in data and isinstance(data["s3_peer_mac"], str):
        parts = data["s3_peer_mac"].split(":")
        if len(parts) == 6:
            pkt.s3_peer_mac = bytes(int(p, 16) for p in parts)
    return pkt


class FallbackReturnHomeController:
    def __init__(
        self,
        goal_x: float = 0.0,
        goal_y: float = 0.0,
        goal_yaw: float = 0.0,
        mapper: FallbackOccupancyMapper | None = None,
    ) -> None:
        self.goal_x = float(goal_x)
        self.goal_y = float(goal_y)
        self.goal_yaw = wrap_angle_pi(float(goal_yaw))
        self.mapper = mapper
        self.active = False
        self.recovery_state = "IDLE"
        self._phase_start_s = 0.0
        self._turn_dir = 1.0
        self._turn_lock_until_s = 0.0
        self._last_progress_pose = (0.0, 0.0)
        self._last_progress_ts = 0.0
        self._prev_yaw: float | None = None
        self._spin_accum_rad = 0.0
        self._gap_target_yaw: float | None = None
        self._gap_drive_until_s = 0.0
        self._astar_path: list[tuple[float, float]] = []
        self._last_astar_ts = 0.0
        self._front_block_hits = 0
        self._vib_ema = 0.0
        self._prev_accel_xy: tuple[float, float] | None = None
        self._prev_gz: float | None = None
        self._stuck_col_ref: list[float] | None = None
        self._stuck_ref_ts = 0.0
        self._caster_stuck_since = 0.0
        self.caster_stuck_triggered = False
        self._last_cmd_w = 0.0
        self._spin_trap_anchor: tuple[float, float, float] | None = None
        self._spin_trap_prev_xy: tuple[float, float] | None = None
        self._spin_trap_path_m = 0.0

    def start(self, goal_x: float = 0.0, goal_y: float = 0.0, goal_yaw: float = 0.0) -> None:
        self.goal_x = float(goal_x)
        self.goal_y = float(goal_y)
        self.goal_yaw = wrap_angle_pi(float(goal_yaw))
        self.active = True
        self.recovery_state = "NAVIGATING"
        self._phase_start_s = time.monotonic()
        self._turn_lock_until_s = 0.0
        self._last_progress_ts = 0.0
        self._prev_yaw = None
        self._spin_accum_rad = 0.0
        self._gap_target_yaw = None
        self._gap_drive_until_s = 0.0
        self._astar_path = []
        self._last_astar_ts = 0.0
        self._front_block_hits = 0
        self._vib_ema = 0.0
        self._prev_accel_xy = None
        self._prev_gz = None
        self._stuck_col_ref = None
        self._stuck_ref_ts = 0.0
        self._caster_stuck_since = 0.0
        self.caster_stuck_triggered = False
        self._last_cmd_w = 0.0
        self._spin_trap_anchor = None
        self._spin_trap_prev_xy = None
        self._spin_trap_path_m = 0.0

    def cancel(self) -> None:
        self.active = False
        self.recovery_state = "IDLE"

    def _choose_turn_dir(self, left_clear_mm: int, right_clear_mm: int, now_s: float) -> float:
        if now_s < self._turn_lock_until_s:
            return self._turn_dir
        diff = int(left_clear_mm) - int(right_clear_mm)
        if self._turn_dir >= 0.0 and diff < -160:
            self._turn_dir = -1.0
            self._turn_lock_until_s = now_s + 0.75
        elif self._turn_dir < 0.0 and diff > 160:
            self._turn_dir = 1.0
            self._turn_lock_until_s = now_s + 0.75
        elif self._turn_lock_until_s == 0.0 and abs(diff) >= 40:
            self._turn_dir = 1.0 if diff >= 0 else -1.0
            self._turn_lock_until_s = now_s + 0.75
        return self._turn_dir

    @staticmethod
    def _is_rear_clear(
        x_m: float,
        y_m: float,
        yaw_rad: float,
        active_mapper: FallbackOccupancyMapper | None,
        rear_mm: int,
        aux_sensor_mask: int,
        cliff_mask: int,
        min_safe_mm: int,
    ) -> bool:
        if (aux_sensor_mask & AUX_SENS_CLIFF_REAR) and (cliff_mask & 1):
            return False
        if aux_sensor_mask & (AUX_SENS_L0X_REAR | AUX_SENS_US_REAR):
            if int(rear_mm) < min_safe_mm:
                return False
        if active_mapper is not None:
            map_rear_m = active_mapper.query_rear_clearance_m(
                x_m,
                y_m,
                yaw_rad,
                max_dist_m=max(0.45, min_safe_mm * 0.001 + 0.08),
            )
            if (map_rear_m * 1000.0) < min_safe_mm:
                return False
        return True

    def compute_cmd(
        self,
        x_m: float,
        y_m: float,
        yaw_rad: float,
        proj: TofProjectionResult | None = None,
        *,
        mapper: FallbackOccupancyMapper | None = None,
        front_us_mm: int = ROVER2WD_TOF_INVALID_MM,
        rear_mm: int = ROVER2WD_TOF_INVALID_MM,
        aux_sensor_mask: int = 0,
        cliff_mask: int = 0,
        emergency_stop_mm: int = 250,
        now_s: float | None = None,
        linear_vel_mps: float | None = None,
        angular_vel_radps: float | None = None,
        accel_x_mps2: float | None = None,
        accel_y_mps2: float | None = None,
        gyro_z_radps: float | None = None,
    ) -> tuple[float, float, bool]:
        if not self.active:
            self.recovery_state = "IDLE"
            return (0.0, 0.0, True)

        now = time.monotonic() if now_s is None else float(now_s)
        active_mapper = mapper if mapper is not None else self.mapper
        estop_mm = max(140, int(emergency_stop_mm))
        rear_safe_mm = max(220, estop_mm)

        gz_eff = gyro_z_radps if gyro_z_radps is not None else angular_vel_radps
        if accel_x_mps2 is not None and accel_y_mps2 is not None:
            ax_f, ay_f = float(accel_x_mps2), float(accel_y_mps2)
            gz_f = float(gz_eff) if gz_eff is not None else 0.0
            if self._prev_accel_xy is not None:
                d_gz = abs(gz_f - (self._prev_gz if self._prev_gz is not None else gz_f))
                inst_vib = abs(ax_f - self._prev_accel_xy[0]) + abs(ay_f - self._prev_accel_xy[1]) + 2.0 * d_gz
                self._vib_ema = 0.80 * self._vib_ema + 0.20 * inst_vib
            self._prev_accel_xy = (ax_f, ay_f)
            self._prev_gz = gz_f

        dx = self.goal_x - x_m
        dy = self.goal_y - y_m
        dist = math.hypot(dx, dy)
        if dist < 0.08:
            yaw_err = wrap_angle_pi(self.goal_yaw - yaw_rad)
            if abs(yaw_err) < 0.06:
                self.active = False
                self.recovery_state = "IDLE"
                return (0.0, 0.0, True)
            return (0.0, max(-1.8, min(1.8, 2.5 * yaw_err)), False)

        goal_heading = math.atan2(dy, dx)

        if self.recovery_state == "NAVIGATING":
            caster_tripped = False
            if proj is not None and (gz_eff is not None or linear_vel_mps is not None):
                cols = [r * 1000.0 for r in proj.scan_ranges if math.isfinite(r)]
                if self._stuck_col_ref is None or len(self._stuck_col_ref) != len(proj.scan_ranges) or (now - self._stuck_ref_ts) >= 0.70:
                    self._stuck_col_ref = [r * 1000.0 for r in proj.scan_ranges]
                    self._stuck_ref_ts = now
                valid_cols = 0
                max_col_delta_mm = 0.0
                if self._stuck_col_ref is not None and len(self._stuck_col_ref) == len(proj.scan_ranges):
                    for cur_r, ref_mm in zip(proj.scan_ranges, self._stuck_col_ref):
                        if math.isfinite(cur_r) and math.isfinite(ref_mm):
                            valid_cols += 1
                            d_mm = abs(cur_r * 1000.0 - ref_mm)
                            if d_mm > max_col_delta_mm:
                                max_col_delta_mm = d_mm
                low_yaw = gz_eff is not None and abs(float(gz_eff)) < 0.20
                low_vel = linear_vel_mps is not None and abs(float(linear_vel_mps)) < 0.04
                tof_vib_stuck = valid_cols >= 2 and max_col_delta_mm < 28.0 and self._vib_ema > 0.45
                uncommanded_spin = abs(self._last_cmd_w) < 0.35 and gz_eff is not None and abs(float(gz_eff)) >= 0.55

                if self._spin_trap_prev_xy is not None:
                    self._spin_trap_path_m += math.hypot(x_m - self._spin_trap_prev_xy[0], y_m - self._spin_trap_prev_xy[1])
                self._spin_trap_prev_xy = (x_m, y_m)
                circle_trap = False
                if self._spin_trap_anchor is None:
                    self._spin_trap_anchor = (x_m, y_m, now)
                    self._spin_trap_path_m = 0.0
                elif (now - self._spin_trap_anchor[2]) >= 2.0:
                    net_disp = math.hypot(x_m - self._spin_trap_anchor[0], y_m - self._spin_trap_anchor[1])
                    if self._spin_trap_path_m >= 0.22 and net_disp < 0.08:
                        circle_trap = True
                    else:
                        self._spin_trap_anchor = (x_m, y_m, now)
                        self._spin_trap_path_m = 0.0

                if circle_trap:
                    caster_tripped = True
                elif (low_yaw and (low_vel or tof_vib_stuck)) or uncommanded_spin:
                    if self._caster_stuck_since == 0.0:
                        self._caster_stuck_since = now
                    elif (now - self._caster_stuck_since) >= 0.50:
                        caster_tripped = True
                else:
                    self._caster_stuck_since = 0.0
                del cols

            if caster_tripped:
                self.caster_stuck_triggered = True
                self._caster_stuck_since = 0.0
                if active_mapper is not None:
                    active_mapper.mark_virtual_obstacle(x_m, y_m, yaw_rad, dist_m=0.18)
                self.recovery_state = "CLEAR_LOCAL"
                self._phase_start_s = now
            elif self._last_progress_ts == 0.0:
                self._last_progress_pose = (x_m, y_m)
                self._last_progress_ts = now
            elif math.hypot(x_m - self._last_progress_pose[0], y_m - self._last_progress_pose[1]) >= 0.06:
                self._last_progress_pose = (x_m, y_m)
                self._last_progress_ts = now
                self._front_block_hits = 0
            elif (now - self._last_progress_ts) >= 1.50 or self._front_block_hits >= 4:
                self.recovery_state = "CLEAR_LOCAL"
                self._phase_start_s = now

        if self.recovery_state == "CLEAR_LOCAL":
            if active_mapper is not None:
                active_mapper.clear_local_window(x_m, y_m, radius_m=0.45)
            self._astar_path = []
            if (now - self._phase_start_s) < 0.15:
                self._last_cmd_w = 0.0
                return (0.0, 0.0, False)
            if self._is_rear_clear(x_m, y_m, yaw_rad, active_mapper, rear_mm, aux_sensor_mask, cliff_mask, rear_safe_mm):
                self.recovery_state = "BACK_UP"
                self._phase_start_s = now
            else:
                self.recovery_state = "SPIN_360"
                self._phase_start_s = now
                self._prev_yaw = yaw_rad
                self._spin_accum_rad = 0.0

        if self.recovery_state == "BACK_UP":
            rear_ok = self._is_rear_clear(x_m, y_m, yaw_rad, active_mapper, rear_mm, aux_sensor_mask, cliff_mask, rear_safe_mm)
            if (not rear_ok) or (now - self._phase_start_s) >= 0.55:
                self.recovery_state = "SPIN_360"
                self._phase_start_s = now
                self._prev_yaw = yaw_rad
                self._spin_accum_rad = 0.0
                self._last_cmd_w = 0.0
                return (0.0, 0.0, False)
            self._last_cmd_w = 0.0
            return (-0.18, 0.0, False)

        if self.recovery_state == "SPIN_360":
            if self._prev_yaw is None:
                self._prev_yaw = yaw_rad
            self._spin_accum_rad += abs(wrap_angle_pi(yaw_rad - self._prev_yaw))
            self._prev_yaw = yaw_rad
            if self._spin_accum_rad >= (2.0 * math.pi - 0.15) or (now - self._phase_start_s) >= 4.2:
                self.recovery_state = "GAP_PLAN"
                self._phase_start_s = now
                self._gap_drive_until_s = 0.0
                if active_mapper is not None:
                    best_yaw, _ = active_mapper.best_escape_heading_rad(x_m, y_m, preferred_yaw_rad=goal_heading)
                    self._gap_target_yaw = best_yaw
                else:
                    self._gap_target_yaw = wrap_angle_pi(yaw_rad + self._turn_dir * 1.3)
            else:
                w_spin = 1.85 * self._turn_dir
                self._last_cmd_w = w_spin
                return (0.0, w_spin, False)

        if self.recovery_state == "GAP_PLAN":
            target_yaw = self._gap_target_yaw if self._gap_target_yaw is not None else goal_heading
            yaw_err = wrap_angle_pi(target_yaw - yaw_rad)
            if self._gap_drive_until_s == 0.0 and abs(yaw_err) > 0.28 and (now - self._phase_start_s) < 2.2:
                w_gap = max(-2.0, min(2.0, 2.4 * yaw_err))
                self._last_cmd_w = w_gap
                return (0.0, w_gap, False)
            if self._gap_drive_until_s == 0.0:
                self._gap_drive_until_s = now + 0.85
            if now < self._gap_drive_until_s and (proj is None or proj.min_front_mm >= estop_mm):
                w_go = max(-1.2, min(1.2, 1.8 * yaw_err))
                self._last_cmd_w = w_go
                return (0.26, w_go, False)
            self.recovery_state = "NAVIGATING"
            self._spin_trap_anchor = (x_m, y_m, now)
            self._spin_trap_path_m = 0.0
            self._last_progress_pose = (x_m, y_m)
            self._last_progress_ts = now
            self._front_block_hits = 0
            self._astar_path = []

        target_x, target_y = self.goal_x, self.goal_y
        if active_mapper is not None:
            if (not self._astar_path) or ((now - self._last_astar_ts) >= 0.60):
                self._astar_path = active_mapper.plan_astar_path(x_m, y_m, self.goal_x, self.goal_y)
                self._last_astar_ts = now
            while len(self._astar_path) > 1 and math.hypot(self._astar_path[0][0] - x_m, self._astar_path[0][1] - y_m) < 0.20:
                self._astar_path.pop(0)
            if self._astar_path:
                target_x, target_y = self._astar_path[0]

        heading = math.atan2(target_y - y_m, target_x - x_m)
        heading_err = wrap_angle_pi(heading - yaw_rad)
        avoid_w = 0.0
        if proj is not None:
            eff_front_mm = proj.min_front_mm
            if (aux_sensor_mask & AUX_SENS_US_FRONT) and int(front_us_mm) < eff_front_mm:
                eff_front_mm = int(front_us_mm)
            turn_sign = self._choose_turn_dir(proj.left_clear_mm, proj.right_clear_mm, now)
            if eff_front_mm < estop_mm:
                self._front_block_hits += 1
                if self._is_rear_clear(x_m, y_m, yaw_rad, active_mapper, rear_mm, aux_sensor_mask, cliff_mask, rear_safe_mm):
                    w_ev = 1.8 * turn_sign
                    self._last_cmd_w = w_ev
                    return (-0.10, w_ev, False)
                w_ev = 2.0 * turn_sign
                self._last_cmd_w = w_ev
                return (0.0, w_ev, False)
            self._front_block_hits = 0
            if eff_front_mm < 750:
                avoid_w = turn_sign * ((750.0 - eff_front_mm) / 750.0) * 1.8
        elif (aux_sensor_mask & AUX_SENS_US_FRONT) and int(front_us_mm) < estop_mm:
            self._front_block_hits += 1
            if self._is_rear_clear(x_m, y_m, yaw_rad, active_mapper, rear_mm, aux_sensor_mask, cliff_mask, rear_safe_mm):
                w_ev = 1.8 * self._turn_dir
                self._last_cmd_w = w_ev
                return (-0.10, w_ev, False)
            w_ev = 2.0 * self._turn_dir
            self._last_cmd_w = w_ev
            return (0.0, w_ev, False)

        if abs(heading_err) > 0.85:
            w_turn = max(-2.2, min(2.2, 2.3 * heading_err))
            self._last_cmd_w = w_turn
            return (0.05, w_turn, False)
        v_cmd = min(0.45, max(0.12, 0.75 * dist)) * max(0.25, math.cos(heading_err))
        w_cmd = max(-2.4, min(2.4, 2.2 * (heading_err + avoid_w)))
        self._last_cmd_w = w_cmd
        return (v_cmd, w_cmd, False)


class UdpBridgeNode(Node):
    def __init__(self) -> None:
        if not RCLPY_AVAILABLE:
            raise RuntimeError("rclpy is not available in this Python environment")
        super().__init__("udp_bridge_node")

        self.declare_parameter("rover_ip", "rover2wd.local")
        self.declare_parameter("rover_cmd_port", ROVER2WD_UDP_CMD_PORT)
        self.declare_parameter("telem_bind_ip", "0.0.0.0")
        self.declare_parameter("telem_port", ROVER2WD_UDP_TELEM_PORT)
        self.declare_parameter("tof_pitch_deg", 0.0)
        self.declare_parameter("cmd_vel_watchdog_ms", 500)
        self.declare_parameter("transport", "auto")
        self.declare_parameter("serial_port", "auto")
        self.declare_parameter("serial_baud", 115200)

        self._rover_ip = str(self.get_parameter("rover_ip").value)
        self._cmd_port = int(self.get_parameter("rover_cmd_port").value)
        self._telem_bind_ip = str(self.get_parameter("telem_bind_ip").value)
        self._telem_port = int(self.get_parameter("telem_port").value)
        self._watchdog_s = float(self.get_parameter("cmd_vel_watchdog_ms").value) * 0.001
        self._transport = str(self.get_parameter("transport").value).strip().lower()
        self._serial_port_arg = str(self.get_parameter("serial_port").value).strip()
        self._serial_baud = int(self.get_parameter("serial_baud").value)

        init_pitch = float(self.get_parameter("tof_pitch_deg").value)
        self._projector = TofFrustumProjector(tof_pitch_deg=init_pitch)
        self._tuning = PcToRoverTuning(tof_pitch_deg=init_pitch)
        self._local_mapper = FallbackOccupancyMapper()
        self._return_home_ctrl = FallbackReturnHomeController(mapper=self._local_mapper)

        self._cmd_seq = 0
        self._mode = MODE_MANUAL
        self._estop = False
        self._pending_spin_pulse = 0
        self._pending_mode_burst = 0
        self._trailing_stop_packets = 0
        self._was_driving = False
        self._explicit_mode_ts = 0.0
        self._last_handshake_ts = 0.0
        self._last_rx_ts = 0.0
        self._start_ts = time.monotonic()
        self._last_cmd_vel = (0.0, 0.0)
        self._last_cmd_vel_time = 0.0
        self._semi_auto_permille = (0, 0)
        self._latest_telem: RoverToPcTelemetry | None = None
        self._latest_aux: RoverToAuxSensors | None = None
        self._latest_proj: TofProjectionResult | None = None
        self._resolved_rover_ip: str | None = None

        self._serial_conn: Any = None
        self._serial_framer = SerialPacketFramer()

        self._rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._rx_sock.bind((self._telem_bind_ip, self._telem_port))
        self._rx_sock.setblocking(False)

        self._tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._tx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._tx_sock.setblocking(False)

        if self._transport == "serial":
            self._try_open_serial()

        default_qos = QoSProfile(depth=10)
        self._pub_odom = self.create_publisher(Odometry, "/odom/wheel", qos_profile_sensor_data)
        self._pub_imu = self.create_publisher(Imu, "/imu/data", qos_profile_sensor_data)
        self._pub_tof_grid = self.create_publisher(Float32MultiArray, "/tof/grid", qos_profile_sensor_data)
        self._pub_tof_pts = self.create_publisher(PointCloud2, "/tof/points", qos_profile_sensor_data)
        self._pub_scan = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self._pub_front_us_scan = self.create_publisher(LaserScan, "/front_us/scan", qos_profile_sensor_data)
        self._pub_rear_scan = self.create_publisher(LaserScan, "/rear/scan", qos_profile_sensor_data)
        self._pub_status = self.create_publisher(String, "/rover/telemetry_json", default_qos)
        self._static_tf_pub = StaticTransformBroadcaster(self)

        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, default_qos)
        self.create_subscription(UInt8, "/rover/mode_cmd", self._on_mode_cmd, default_qos)
        self.create_subscription(String, "/rover/tuning_json", self._on_tuning_json, default_qos)
        self.create_subscription(Twist, "/rover/semi_auto_cmd", self._on_semi_auto_cmd, default_qos)

        self.create_service(Trigger, "/return_home", self._srv_return_home)
        self.create_service(Trigger, "/trigger_360_scan", self._srv_trigger_360_scan)
        self.create_service(SetBool, "/rover/estop", self._srv_estop)

        self._nav2_client = (
            ActionClient(self, NavigateToPose, "/navigate_to_pose") if NAV2_ACTION_AVAILABLE else None
        )

        self.create_timer(0.01, self._poll_telemetry)
        self.create_timer(0.05, self._transmit_control_tick)
        self.create_timer(0.10, self._publish_telemetry_json)

        self._publish_tof_pitch_tf(init_pitch)
        self._publish_ultrasonic_tfs()

    def _target_addr(self) -> tuple[str, int] | None:
        if self._resolved_rover_ip:
            return (self._resolved_rover_ip, self._cmd_port)
        try:
            ip = socket.gethostbyname(self._rover_ip)
            self._resolved_rover_ip = ip
            return (ip, self._cmd_port)
        except OSError:
            return None

    def _send_udp(self, payload: bytes) -> None:
        addr = self._target_addr()
        if addr is None:
            return
        try:
            self._tx_sock.sendto(payload, addr)
        except OSError:
            pass

    def _publish_tof_pitch_tf(self, pitch_deg: float) -> None:
        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = "base_link"
        tf_msg.child_frame_id = "tof_link"
        tf_msg.transform.translation.x = 0.050
        tf_msg.transform.translation.y = 0.0
        tf_msg.transform.translation.z = 0.155
        half_p = 0.5 * math.radians(pitch_deg)
        tf_msg.transform.rotation.w = math.cos(half_p)
        tf_msg.transform.rotation.x = 0.0
        tf_msg.transform.rotation.y = math.sin(half_p)
        tf_msg.transform.rotation.z = 0.0
        self._static_tf_pub.sendTransform(tf_msg)

    def _try_open_serial(self) -> None:
        if self._serial_conn is not None:
            return
        port = find_preferred_rover_serial_port() if self._serial_port_arg in ("", "auto") else self._serial_port_arg
        if not port:
            return
        try:
            self._serial_conn = open_rover_serial(port, self._serial_baud)
            self._serial_framer.reset()
        except Exception:
            self._serial_conn = None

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
        self._send_udp(payload)

    def _publish_ultrasonic_tfs(self) -> None:
        stamp = self.get_clock().now().to_msg()
        tfs = []
        for child, x_m, yaw_w, yaw_z in (
            ("front_ultrasonic_link", 0.065, 1.0, 0.0),
            ("rear_ultrasonic_link", -0.065, 0.0, 1.0),
        ):
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = "base_link"
            tf_msg.child_frame_id = child
            tf_msg.transform.translation.x = x_m
            tf_msg.transform.translation.y = 0.0
            tf_msg.transform.translation.z = 0.075
            tf_msg.transform.rotation.w = yaw_w
            tf_msg.transform.rotation.z = yaw_z
            tfs.append(tf_msg)
        self._static_tf_pub.sendTransform(tfs)

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._return_home_ctrl.cancel()
        self._last_cmd_vel = (float(msg.linear.x), float(msg.angular.z))
        self._last_cmd_vel_time = time.monotonic()

    def _on_mode_cmd(self, msg: UInt8) -> None:
        val = int(msg.data)
        self._explicit_mode_ts = time.monotonic()
        self._pending_mode_burst = 2
        if val == MODE_ESTOP:
            self._estop = True
            self._mode = MODE_ESTOP
            self._return_home_ctrl.cancel()
        else:
            self._estop = False
            self._mode = val
            if val != MODE_ROS2_NAV:
                self._return_home_ctrl.cancel()
        self._transmit_control_tick()

    def _on_tuning_json(self, msg: String) -> None:
        try:
            self._tuning = tuning_json_to_packet(msg.data, self._tuning)
        except (ValueError, KeyError, TypeError):
            return
        self._projector.set_pitch_deg(self._tuning.tof_pitch_deg)
        self._publish_tof_pitch_tf(self._tuning.tof_pitch_deg)
        self._send_packet(self._tuning.pack())

    def _on_semi_auto_cmd(self, msg: Twist) -> None:
        thr = int(round(max(-1.0, min(1.0, float(msg.linear.x) / MAX_LINEAR_VEL_MPS)) * 1000.0))
        str_p = int(round(max(-1.0, min(1.0, float(msg.angular.z) / MAX_ANGULAR_VEL_RADPS)) * 1000.0))
        self._semi_auto_permille = (thr, str_p)
        if not self._estop:
            self._mode = MODE_SEMI_AUTO_ASSIST
        self._explicit_mode_ts = time.monotonic()
        self._last_cmd_vel_time = time.monotonic()

    def _srv_estop(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        self._explicit_mode_ts = time.monotonic()
        self._pending_mode_burst = 2
        if request.data:
            self._estop = True
            self._mode = MODE_ESTOP
            self._return_home_ctrl.cancel()
            response.message = "E-STOP engaged"
        else:
            self._estop = False
            self._mode = MODE_MANUAL
            response.message = "E-STOP cleared"
        self._transmit_control_tick()
        response.success = True
        return response

    def _srv_trigger_360_scan(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        if self._estop:
            response.success = False
            response.message = "Cannot trigger 360 scan while E-STOP is active"
            return response
        self._pending_spin_pulse = 3
        self._transmit_control_tick()
        response.success = True
        response.message = "Triggered 360-degree room scan"
        return response

    def _srv_return_home(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        if self._estop:
            response.success = False
            response.message = "Cannot return home while E-STOP is active"
            return response
        self._mode = MODE_ROS2_NAV
        self._explicit_mode_ts = time.monotonic()
        self._pending_mode_burst = 2
        if self._nav2_client is not None and self._nav2_client.wait_for_server(timeout_sec=0.25):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = 0.0
            goal.pose.pose.position.y = 0.0
            goal.pose.pose.orientation.w = 1.0
            self._nav2_client.send_goal_async(goal)
            response.success = True
            response.message = "Sent return_home NavigateToPose goal to Nav2"
            return response

        self._return_home_ctrl.start(0.0, 0.0, 0.0)
        response.success = True
        response.message = "Activated fallback return_home controller to (0,0,0)"
        return response

    def _transmit_control_tick(self) -> None:
        now = time.monotonic()
        flags = 0
        lin_v = 0.0
        ang_w = 0.0
        thr_pm = 0
        str_pm = 0
        should_send = False

        driving_active = (now - self._last_cmd_vel_time) <= self._watchdog_s
        if self._was_driving and not driving_active:
            self._trailing_stop_packets = 2
        self._was_driving = driving_active

        if self._estop or self._mode == MODE_ESTOP:
            mode = MODE_ESTOP
            flags |= CMD_FLAG_ESTOP
            if self._pending_mode_burst > 0 or driving_active or self._trailing_stop_packets > 0:
                should_send = True
                if self._pending_mode_burst > 0:
                    self._pending_mode_burst -= 1
                if self._trailing_stop_packets > 0:
                    self._trailing_stop_packets -= 1
        else:
            mode = self._mode
            if self._pending_mode_burst > 0:
                should_send = True
                self._pending_mode_burst -= 1
            if self._pending_spin_pulse > 0:
                flags |= CMD_FLAG_360_SCAN_SPIN
                self._pending_spin_pulse -= 1
                should_send = True

            if self._return_home_ctrl.active and self._latest_telem is not None:
                aux_f = self._latest_aux.side_left_mm if self._latest_aux is not None else ROVER2WD_TOF_INVALID_MM
                aux_r = self._latest_aux.rear_mm if self._latest_aux is not None else ROVER2WD_TOF_INVALID_MM
                aux_m = self._latest_aux.sensor_mask if self._latest_aux is not None else 0
                aux_c = self._latest_aux.cliff_mask if self._latest_aux is not None else 0
                lin_v, ang_w, arrived = self._return_home_ctrl.compute_cmd(
                    self._latest_telem.odom_x_m,
                    self._latest_telem.odom_y_m,
                    self._latest_telem.odom_yaw_rad,
                    self._latest_proj,
                    mapper=self._local_mapper,
                    front_us_mm=aux_f,
                    rear_mm=aux_r,
                    aux_sensor_mask=aux_m,
                    cliff_mask=aux_c,
                    emergency_stop_mm=self._tuning.emergency_stop_mm,
                    linear_vel_mps=self._latest_telem.linear_vel_mps,
                    angular_vel_radps=self._latest_telem.angular_vel_radps,
                    accel_x_mps2=self._latest_telem.accel_x_mps2,
                    accel_y_mps2=self._latest_telem.accel_y_mps2,
                    gyro_z_radps=self._latest_telem.gyro_z_radps,
                )
                mode = MODE_ROS2_NAV
                should_send = True
                if arrived:
                    self._trailing_stop_packets = 2
            elif mode == MODE_SEMI_AUTO_ASSIST and driving_active:
                thr_pm, str_pm = self._semi_auto_permille
                should_send = True
            elif driving_active:
                lin_v, ang_w = self._last_cmd_vel
                thr_pm = int(round(max(-1.0, min(1.0, lin_v / MAX_LINEAR_VEL_MPS)) * 1000.0))
                str_pm = int(round(max(-1.0, min(1.0, ang_w / MAX_ANGULAR_VEL_RADPS)) * 1000.0))
                should_send = True
            elif self._trailing_stop_packets > 0:
                self._trailing_stop_packets -= 1
                should_send = True

        link_alive = self._last_rx_ts > 0.0 and (now - self._last_rx_ts) < 2.0
        if not should_send and not link_alive and (now - self._last_handshake_ts) >= 1.0:
            self._last_handshake_ts = now
            should_send = True

        if not should_send:
            return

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
        self._send_packet(pkt.pack())

    def _poll_telemetry(self) -> None:
        now = time.monotonic()
        if (
            self._transport == "auto"
            and self._serial_conn is None
            and (now - self._start_ts) >= 2.0
            and (self._last_rx_ts == 0.0 or (now - self._last_rx_ts) > 2.5)
        ):
            self._try_open_serial()

        latest_pkt: RoverToPcTelemetry | None = None
        latest_aux: RoverToAuxSensors | None = None
        sender_ip: str | None = None

        while True:
            try:
                raw, addr = self._rx_sock.recvfrom(512)
            except (BlockingIOError, OSError):
                break
            try:
                if len(raw) == 16 and raw[0] == 0xA5 and raw[1] == 0x11:
                    latest_aux = RoverToAuxSensors.unpack(raw, verify_crc=True)
                    continue
                latest_pkt = RoverToPcTelemetry.unpack(raw, verify_crc=True)
                sender_ip = addr[0]
            except ValueError:
                continue

        if self._serial_conn is not None:
            try:
                n_avail = int(getattr(self._serial_conn, "in_waiting", 0) or 0)
                if n_avail > 0:
                    chunk = self._serial_conn.read(min(n_avail, 2048))
                    for pkt in self._serial_framer.feed(chunk):
                        if isinstance(pkt, RoverToPcTelemetry):
                            latest_pkt = pkt
                        elif isinstance(pkt, RoverToAuxSensors):
                            latest_aux = pkt
            except Exception:
                try:
                    self._serial_conn.close()
                except Exception:
                    pass
                self._serial_conn = None

        if latest_aux is not None:
            self._latest_aux = latest_aux
            self._last_rx_ts = now
            if self._latest_telem is not None:
                self._local_mapper.integrate_ultrasonic_pair(
                    self._latest_telem.odom_x_m,
                    self._latest_telem.odom_y_m,
                    self._latest_telem.odom_yaw_rad,
                    latest_aux.side_left_mm,
                    latest_aux.rear_mm,
                    latest_aux.sensor_mask,
                    latest_aux.cliff_mask,
                )
            stamp_aux = self.get_clock().now().to_msg()
            if latest_aux.sensor_mask & AUX_SENS_US_FRONT:
                front_scan = LaserScan()
                front_scan.header.stamp = stamp_aux
                front_scan.header.frame_id = "front_ultrasonic_link"
                front_scan.angle_min = -0.20
                front_scan.angle_max = 0.20
                front_scan.angle_increment = 0.10
                front_scan.range_min = 0.03
                front_scan.range_max = 2.00
                f_m = float(latest_aux.side_left_mm) * 0.001
                if latest_aux.side_left_mm >= 2000:
                    front_scan.ranges = [math.inf] * 5
                elif 0.03 <= f_m < 2.00:
                    front_scan.ranges = [f_m] * 5
                else:
                    front_scan.ranges = [math.nan] * 5
                self._pub_front_us_scan.publish(front_scan)
            if latest_aux.sensor_mask & (AUX_SENS_L0X_REAR | AUX_SENS_US_REAR):
                rear_scan = LaserScan()
                rear_scan.header.stamp = stamp_aux
                rear_scan.header.frame_id = "rear_ultrasonic_link"
                rear_scan.angle_min = -0.20
                rear_scan.angle_max = 0.20
                rear_scan.angle_increment = 0.10
                rear_scan.range_min = 0.03
                rear_scan.range_max = 2.00
                r_m = float(latest_aux.rear_mm) * 0.001
                if latest_aux.rear_mm >= 2000:
                    rear_scan.ranges = [math.inf] * 5
                elif 0.03 <= r_m < 2.00:
                    rear_scan.ranges = [r_m] * 5
                else:
                    rear_scan.ranges = [math.nan] * 5
                self._pub_rear_scan.publish(rear_scan)

        if latest_pkt is None:
            return
        self._last_rx_ts = now
        if sender_ip and self._resolved_rover_ip is None:
            self._resolved_rover_ip = sender_ip

        self._latest_telem = latest_pkt
        if (now - self._explicit_mode_ts) > 0.45 and not self._return_home_ctrl.active and (now - self._last_cmd_vel_time) > self._watchdog_s:
            self._mode = latest_pkt.mode
            self._estop = bool(latest_pkt.status_flags & STATUS_ESTOP_ACTIVE) or (latest_pkt.mode == MODE_ESTOP)
        stamp = self.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = float(latest_pkt.odom_x_m)
        odom.pose.pose.position.y = float(latest_pkt.odom_y_m)
        odom.pose.pose.position.z = 0.0
        half_yaw = 0.5 * float(latest_pkt.odom_yaw_rad)
        odom.pose.pose.orientation.w = math.cos(half_yaw)
        odom.pose.pose.orientation.z = math.sin(half_yaw)
        odom.pose.covariance[0] = 0.015
        odom.pose.covariance[7] = 0.015
        odom.pose.covariance[35] = 0.04
        odom.twist.twist.linear.x = float(latest_pkt.linear_vel_mps)
        odom.twist.twist.angular.z = float(latest_pkt.angular_vel_radps)
        odom.twist.covariance[0] = 0.01
        odom.twist.covariance[35] = 0.02
        self._pub_odom.publish(odom)

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = "imu_link"
        imu.orientation.w = float(latest_pkt.quat_w)
        imu.orientation.x = float(latest_pkt.quat_x)
        imu.orientation.y = float(latest_pkt.quat_y)
        imu.orientation.z = float(latest_pkt.quat_z)
        imu.orientation_covariance[0] = 0.02
        imu.orientation_covariance[4] = 0.02
        imu.orientation_covariance[8] = 0.008
        imu.angular_velocity.x = float(latest_pkt.gyro_x_radps)
        imu.angular_velocity.y = float(latest_pkt.gyro_y_radps)
        imu.angular_velocity.z = float(latest_pkt.gyro_z_radps)
        imu.angular_velocity_covariance[0] = 0.002
        imu.angular_velocity_covariance[4] = 0.002
        imu.angular_velocity_covariance[8] = 0.002
        imu.linear_acceleration.x = float(latest_pkt.accel_x_mps2)
        imu.linear_acceleration.y = float(latest_pkt.accel_y_mps2)
        imu.linear_acceleration.z = float(latest_pkt.accel_z_mps2)
        imu.linear_acceleration_covariance[0] = 0.05
        imu.linear_acceleration_covariance[4] = 0.05
        imu.linear_acceleration_covariance[8] = 0.05
        self._pub_imu.publish(imu)

        active_cells = latest_pkt.active_tof_cells()
        grid_msg = Float32MultiArray()
        grid_msg.data = [float(v) for v in active_cells]
        self._pub_tof_grid.publish(grid_msg)

        proj = self._projector.project(active_cells, tof_resolution=latest_pkt.tof_resolution)
        self._latest_proj = proj
        self._local_mapper.integrate_scan(
            pose_x_m=float(latest_pkt.odom_x_m),
            pose_y_m=float(latest_pkt.odom_y_m),
            pose_yaw_rad=float(latest_pkt.odom_yaw_rad),
            ranges=proj.scan_ranges,
            angle_min_rad=proj.angle_min,
            angle_increment_rad=proj.angle_increment,
            range_min_m=proj.range_min,
            range_max_m=proj.range_max,
        )

        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = "tof_link"
        scan.angle_min = float(proj.angle_min)
        scan.angle_max = float(proj.angle_max)
        scan.angle_increment = float(proj.angle_increment)
        scan.time_increment = 0.0
        scan.scan_time = 0.04
        scan.range_min = float(proj.range_min)
        scan.range_max = float(proj.range_max)
        scan.ranges = [float(r) for r in proj.scan_ranges]
        self._pub_scan.publish(scan)

        cloud = PointCloud2()
        cloud.header.stamp = stamp
        cloud.header.frame_id = "tof_link"
        cloud.height = 1
        cloud.width = len(proj.points_tof)
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = 12 * cloud.width
        cloud.is_dense = True
        cloud.data = pack_xyz_float32(proj.points_tof)
        self._pub_tof_pts.publish(cloud)

    def _publish_telemetry_json(self) -> None:
        if self._latest_telem is None:
            return
        summary = telemetry_to_summary_dict(self._latest_telem)
        if self._latest_aux is not None:
            summary["aux_sensors"] = {
                "front_us_mm": self._latest_aux.side_left_mm,
                "rear_mm": self._latest_aux.rear_mm,
                "side_left_mm": self._latest_aux.side_left_mm,
                "side_right_mm": self._latest_aux.side_right_mm,
                "sensor_mask": self._latest_aux.sensor_mask,
                "cliff_mask": self._latest_aux.cliff_mask,
            }
        summary["transport"] = "serial" if self._serial_conn is not None else "udp"
        msg = String()
        msg.data = json.dumps(summary)
        self._pub_status.publish(msg)

    def destroy_node(self) -> None:
        if self._serial_conn is not None:
            try:
                self._serial_conn.close()
            except Exception:
                pass
            self._serial_conn = None
        for sock in (self._rx_sock, self._tx_sock):
            try:
                sock.close()
            except OSError:
                pass
        super().destroy_node()


def main(args: Sequence[str] | None = None) -> None:
    if not RCLPY_AVAILABLE:
        raise RuntimeError("rclpy is required to launch udp_bridge_node")
    rclpy.init(args=args)
    node = UdpBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
