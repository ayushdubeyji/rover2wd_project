from __future__ import annotations

import heapq
import math
from typing import Sequence

import numpy as np

try:
    from scipy.ndimage import binary_dilation
    _SCIPY_NDIMAGE_OK = True
except ImportError:
    binary_dilation = None
    _SCIPY_NDIMAGE_OK = False

from .protocol_codec import (
    AUX_SENS_CLIFF_REAR,
    AUX_SENS_L0X_REAR,
    AUX_SENS_US_FRONT,
    AUX_SENS_US_REAR,
)


def wrap_angle_pi(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


class PoseEkfSE2:
    def __init__(
        self,
        x: float = 0.0,
        y: float = 0.0,
        yaw: float = 0.0,
        q_xy: float = 0.004,
        q_yaw: float = 0.025,
        r_odom_xy: float = 0.032,
        r_odom_yaw: float = 0.050,
        r_imu_yaw: float = 0.0005,
    ) -> None:
        self.x = float(x)
        self.y = float(y)
        self.yaw = wrap_angle_pi(float(yaw))
        self.q_xy = float(q_xy)
        self.q_yaw = float(q_yaw)
        self.r_odom_xy = float(r_odom_xy)
        self.r_odom_yaw = float(r_odom_yaw)
        self.r_imu_yaw = float(r_imu_yaw)
        self.p00 = 0.01
        self.p01 = 0.0
        self.p02 = 0.0
        self.p10 = 0.0
        self.p11 = 0.01
        self.p12 = 0.0
        self.p20 = 0.0
        self.p21 = 0.0
        self.p22 = 0.01
        self._imu_yaw_offset: float | None = None
        self._prev_imu_yaw: float | None = None
        self._prev_odom_xy: tuple[float, float] | None = None
        self._prev_odom_yaw: float | None = None

    def reset(self, x: float = 0.0, y: float = 0.0, yaw: float = 0.0) -> None:
        self.x = float(x)
        self.y = float(y)
        self.yaw = wrap_angle_pi(float(yaw))
        self.p00 = 0.01
        self.p01 = 0.0
        self.p02 = 0.0
        self.p10 = 0.0
        self.p11 = 0.01
        self.p12 = 0.0
        self.p20 = 0.0
        self.p21 = 0.0
        self.p22 = 0.01
        self._imu_yaw_offset = None
        self._prev_imu_yaw = None
        self._prev_odom_xy = None
        self._prev_odom_yaw = None

    @property
    def pose(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.yaw)

    @property
    def covariance_3x3(self) -> tuple[tuple[float, float, float], ...]:
        return (
            (self.p00, self.p01, self.p02),
            (self.p10, self.p11, self.p12),
            (self.p20, self.p21, self.p22),
        )

    def predict(self, linear_vel_mps: float, angular_vel_radps: float, dt: float) -> tuple[float, float, float]:
        if dt <= 0.0:
            return self.pose
        dt = min(float(dt), 0.5)
        ds = float(linear_vel_mps) * dt
        dtheta = float(angular_vel_radps) * dt
        mid_yaw = self.yaw + 0.5 * dtheta
        cos_m = math.cos(mid_yaw)
        sin_m = math.sin(mid_yaw)

        self.x += ds * cos_m
        self.y += ds * sin_m
        self.yaw = wrap_angle_pi(self.yaw + dtheta)

        f02 = -ds * sin_m
        f12 = ds * cos_m

        a00 = self.p00 + f02 * self.p20
        a01 = self.p01 + f02 * self.p21
        a02 = self.p02 + f02 * self.p22
        a10 = self.p10 + f12 * self.p20
        a11 = self.p11 + f12 * self.p21
        a12 = self.p12 + f12 * self.p22
        a20 = self.p20
        a21 = self.p21
        a22 = self.p22

        q_pos = self.q_xy * dt
        q_ang = self.q_yaw * dt

        self.p00 = a00 + a02 * f02 + q_pos
        self.p01 = a01 + a02 * f12
        self.p02 = a02
        self.p10 = a10 + a12 * f02
        self.p11 = a11 + a12 * f12 + q_pos
        self.p12 = a12
        self.p20 = a20 + a22 * f02
        self.p21 = a21 + a22 * f12
        self.p22 = a22 + q_ang
        return self.pose

    def update_yaw(self, measured_yaw_rad: float, r_yaw: float | None = None) -> tuple[float, float, float]:
        r = self.r_imu_yaw if r_yaw is None else float(r_yaw)
        innov = wrap_angle_pi(float(measured_yaw_rad) - self.yaw)
        s = self.p22 + r
        if s <= 1e-12:
            return self.pose
        k0 = self.p02 / s
        k1 = self.p12 / s
        k2 = self.p22 / s

        self.x += k0 * innov
        self.y += k1 * innov
        self.yaw = wrap_angle_pi(self.yaw + k2 * innov)

        p20, p21, p22 = self.p20, self.p21, self.p22
        self.p00 -= k0 * p20
        self.p01 -= k0 * p21
        self.p02 -= k0 * p22
        self.p10 -= k1 * p20
        self.p11 -= k1 * p21
        self.p12 -= k1 * p22
        self.p20 -= k2 * p20
        self.p21 -= k2 * p21
        self.p22 -= k2 * p22
        return self.pose

    def update_odom_xy(self, meas_x: float, meas_y: float, r_xy: float | None = None) -> tuple[float, float, float]:
        r = self.r_odom_xy if r_xy is None else float(r_xy)
        innov_x = float(meas_x) - self.x
        s_x = self.p00 + r
        if s_x > 1e-12:
            k0 = self.p00 / s_x
            k1 = self.p10 / s_x
            k2 = self.p20 / s_x
            self.x += k0 * innov_x
            self.y += k1 * innov_x
            self.yaw = wrap_angle_pi(self.yaw + k2 * innov_x)
            p00, p01, p02 = self.p00, self.p01, self.p02
            self.p00 -= k0 * p00
            self.p01 -= k0 * p01
            self.p02 -= k0 * p02
            self.p10 -= k1 * p00
            self.p11 -= k1 * p01
            self.p12 -= k1 * p02
            self.p20 -= k2 * p00
            self.p21 -= k2 * p01
            self.p22 -= k2 * p02

        innov_y = float(meas_y) - self.y
        s_y = self.p11 + r
        if s_y > 1e-12:
            k0 = self.p01 / s_y
            k1 = self.p11 / s_y
            k2 = self.p21 / s_y
            self.x += k0 * innov_y
            self.y += k1 * innov_y
            self.yaw = wrap_angle_pi(self.yaw + k2 * innov_y)
            p10, p11, p12 = self.p10, self.p11, self.p12
            self.p00 -= k0 * p10
            self.p01 -= k0 * p11
            self.p02 -= k0 * p12
            self.p10 -= k1 * p10
            self.p11 -= k1 * p11
            self.p12 -= k1 * p12
            self.p20 -= k2 * p10
            self.p21 -= k2 * p11
            self.p22 -= k2 * p12
        return self.pose

    def step(
        self,
        dt: float,
        wheel_linear_vel_mps: float,
        wheel_angular_vel_radps: float,
        imu_gyro_z_radps: float,
        imu_yaw_rad: float | None = None,
        odom_x_m: float | None = None,
        odom_y_m: float | None = None,
        odom_yaw_rad: float | None = None,
    ) -> tuple[float, float, float]:
        has_odom_xy = (odom_x_m is not None) and (odom_y_m is not None)
        d_odom_world: tuple[float, float] | None = None
        if has_odom_xy:
            ox = float(odom_x_m)
            oy = float(odom_y_m)
            if self._prev_odom_xy is not None:
                dx_o = ox - self._prev_odom_xy[0]
                dy_o = oy - self._prev_odom_xy[1]
                jump = math.hypot(dx_o, dy_o)
                if jump > 0.35 and math.hypot(ox, oy) < 0.08:
                    init_yaw = float(odom_yaw_rad) if odom_yaw_rad is not None else 0.0
                    self.reset(ox, oy, init_yaw)
                    dx_o = 0.0
                    dy_o = 0.0
                if jump <= 0.35:
                    ref_oyaw = float(self._prev_odom_yaw) if self._prev_odom_yaw is not None else (
                        float(odom_yaw_rad) if odom_yaw_rad is not None else self.yaw
                    )
                    drot = wrap_angle_pi(self.yaw - ref_oyaw)
                    cd, sd = math.cos(drot), math.sin(drot)
                    d_odom_world = (cd * dx_o - sd * dy_o, sd * dx_o + cd * dy_o)
            elif (
                abs(self.x) < 1e-6
                and abs(self.y) < 1e-6
                and abs(self.yaw) < 1e-6
                and math.hypot(ox, oy) > 0.05
                and odom_yaw_rad is not None
            ):
                self.reset(ox, oy, float(odom_yaw_rad))
            self._prev_odom_xy = (ox, oy)
            if odom_yaw_rad is not None:
                self._prev_odom_yaw = float(odom_yaw_rad)

        x_pre, y_pre = self.x, self.y
        blended_omega = 0.20 * float(wheel_angular_vel_radps) + 0.80 * float(imu_gyro_z_radps)
        self.predict(wheel_linear_vel_mps, blended_omega, dt)

        aligned_yaw: float | None = None
        if imu_yaw_rad is not None:
            raw_imu_yaw = float(imu_yaw_rad)
            if has_odom_xy or odom_yaw_rad is not None:
                if self._imu_yaw_offset is None:
                    ref_yaw = float(odom_yaw_rad) if odom_yaw_rad is not None else self.yaw
                    self._imu_yaw_offset = wrap_angle_pi(raw_imu_yaw - ref_yaw)
                self._prev_imu_yaw = raw_imu_yaw
                aligned_yaw = wrap_angle_pi(raw_imu_yaw - self._imu_yaw_offset)
            else:
                self._prev_imu_yaw = raw_imu_yaw
                aligned_yaw = wrap_angle_pi(raw_imu_yaw)
        elif odom_yaw_rad is not None:
            aligned_yaw = wrap_angle_pi(float(odom_yaw_rad))

        if d_odom_world is not None:
            self.update_odom_xy(x_pre + d_odom_world[0], y_pre + d_odom_world[1], r_xy=self.r_odom_xy)
        if aligned_yaw is not None:
            self.update_yaw(aligned_yaw, r_yaw=self.r_imu_yaw)
        return self.pose


def bresenham_line(x0: int, y0: int, x1: int, y1: int) -> list[tuple[int, int]]:
    cells: list[tuple[int, int]] = []
    dx = abs(x1 - x0)
    dy = -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx + dy
    cx, cy = x0, y0
    while True:
        cells.append((cx, cy))
        if cx == x1 and cy == y1:
            break
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            cx += sx
        if e2 <= dx:
            err += dx
            cy += sy
    return cells


class FallbackOccupancyMapper:
    def __init__(
        self,
        resolution_m: float = 0.04,
        width_cells: int = 200,
        height_cells: int = 200,
        origin_x_m: float = -4.0,
        origin_y_m: float = -4.0,
        log_odds_hit: float = 0.85,
        log_odds_miss: float = -0.35,
        log_odds_min: float = -4.0,
        log_odds_max: float = 4.0,
        max_dim_cells: int = 600,
    ) -> None:
        self.resolution_m = float(resolution_m)
        self._init_width_cells = int(width_cells)
        self._init_height_cells = int(height_cells)
        self._init_origin_x_m = float(origin_x_m)
        self._init_origin_y_m = float(origin_y_m)
        self.width_cells = self._init_width_cells
        self.height_cells = self._init_height_cells
        self.origin_x_m = self._init_origin_x_m
        self.origin_y_m = self._init_origin_y_m
        self.log_odds_hit = float(log_odds_hit)
        self.log_odds_miss = float(log_odds_miss)
        self.log_odds_min = float(log_odds_min)
        self.log_odds_max = float(log_odds_max)
        self.max_dim_cells = max(self._init_width_cells, self._init_height_cells, int(max_dim_cells))

        self._log_odds = np.zeros((self.height_cells, self.width_cells), dtype=np.float32)
        self._observed = np.zeros((self.height_cells, self.width_cells), dtype=bool)
        self._inflation_cache_key: tuple[int, float, int] | None = None
        self._inflation_cache_mask: np.ndarray | None = None
        self._version = 0

    def reset(self) -> None:
        self.width_cells = self._init_width_cells
        self.height_cells = self._init_height_cells
        self.origin_x_m = self._init_origin_x_m
        self.origin_y_m = self._init_origin_y_m
        self._log_odds = np.zeros((self.height_cells, self.width_cells), dtype=np.float32)
        self._observed = np.zeros((self.height_cells, self.width_cells), dtype=bool)
        self._inflation_cache_key = None
        self._inflation_cache_mask = None
        self._version += 1

    def in_bounds(self, gx: int, gy: int) -> bool:
        return 0 <= gx < self.width_cells and 0 <= gy < self.height_cells

    def world_to_grid(self, wx: float, wy: float) -> tuple[int, int]:
        gx = int(math.floor((wx - self.origin_x_m) / self.resolution_m))
        gy = int(math.floor((wy - self.origin_y_m) / self.resolution_m))
        return (gx, gy)

    def grid_to_world(self, gx: int, gy: int) -> tuple[float, float]:
        wx = self.origin_x_m + (gx + 0.5) * self.resolution_m
        wy = self.origin_y_m + (gy + 0.5) * self.resolution_m
        return (wx, wy)

    def ensure_world_bounds(self, min_wx: float, min_wy: float, max_wx: float, max_wy: float, pad_cells: int = 50) -> None:
        gx_min, gy_min = self.world_to_grid(min_wx, min_wy)
        gx_max, gy_max = self.world_to_grid(max_wx, max_wy)
        add_left = max(0, -gx_min)
        add_right = max(0, gx_max - self.width_cells + 1)
        add_bottom = max(0, -gy_min)
        add_top = max(0, gy_max - self.height_cells + 1)
        if add_left == 0 and add_right == 0 and add_bottom == 0 and add_top == 0:
            return

        if add_left > 0:
            add_left = max(add_left, pad_cells)
        if add_right > 0:
            add_right = max(add_right, pad_cells)
        if add_bottom > 0:
            add_bottom = max(add_bottom, pad_cells)
        if add_top > 0:
            add_top = max(add_top, pad_cells)

        rem_w = max(0, self.max_dim_cells - self.width_cells)
        if add_left + add_right > rem_w:
            scale = rem_w / max(1, add_left + add_right)
            add_left = int(math.floor(add_left * scale))
            add_right = max(0, rem_w - add_left)
        rem_h = max(0, self.max_dim_cells - self.height_cells)
        if add_bottom + add_top > rem_h:
            scale = rem_h / max(1, add_bottom + add_top)
            add_bottom = int(math.floor(add_bottom * scale))
            add_top = max(0, rem_h - add_bottom)
        if add_left == 0 and add_right == 0 and add_bottom == 0 and add_top == 0:
            return

        new_w = self.width_cells + add_left + add_right
        new_h = self.height_cells + add_bottom + add_top
        new_lo = np.zeros((new_h, new_w), dtype=np.float32)
        new_obs = np.zeros((new_h, new_w), dtype=bool)
        new_lo[add_bottom : add_bottom + self.height_cells, add_left : add_left + self.width_cells] = self._log_odds
        new_obs[add_bottom : add_bottom + self.height_cells, add_left : add_left + self.width_cells] = self._observed

        self._log_odds = new_lo
        self._observed = new_obs
        self.width_cells = new_w
        self.height_cells = new_h
        self.origin_x_m -= add_left * self.resolution_m
        self.origin_y_m -= add_bottom * self.resolution_m
        self._inflation_cache_key = None
        self._version += 1

    def _add_log_odds(self, gx: int, gy: int, delta: float) -> None:
        if not self.in_bounds(gx, gy):
            return
        val = float(self._log_odds[gy, gx]) + delta
        if val < self.log_odds_min:
            val = self.log_odds_min
        elif val > self.log_odds_max:
            val = self.log_odds_max
        self._log_odds[gy, gx] = val
        self._observed[gy, gx] = True

    def integrate_scan(
        self,
        pose_x_m: float,
        pose_y_m: float,
        pose_yaw_rad: float,
        ranges: Sequence[float],
        angle_min_rad: float,
        angle_increment_rad: float,
        range_min_m: float = 0.03,
        range_max_m: float = 4.00,
        sensor_offset_x_m: float = 0.050,
        sensor_offset_y_m: float = 0.000,
    ) -> None:
        cos_yaw = math.cos(pose_yaw_rad)
        sin_yaw = math.sin(pose_yaw_rad)
        sx = pose_x_m + sensor_offset_x_m * cos_yaw - sensor_offset_y_m * sin_yaw
        sy = pose_y_m + sensor_offset_x_m * sin_yaw + sensor_offset_y_m * cos_yaw
        edge_margin = 0.55
        if (
            sx < self.origin_x_m + edge_margin
            or sx > self.origin_x_m + self.width_cells * self.resolution_m - edge_margin
            or sy < self.origin_y_m + edge_margin
            or sy > self.origin_y_m + self.height_cells * self.resolution_m - edge_margin
        ):
            self.ensure_world_bounds(sx - edge_margin, sy - edge_margin, sx + edge_margin, sy + edge_margin)

        gx0, gy0 = self.world_to_grid(sx, sy)
        if not self.in_bounds(gx0, gy0):
            return

        free_clear_cap_m = min(range_max_m, 1.80)
        changed = False

        for idx, raw_r in enumerate(ranges):
            if math.isnan(raw_r):
                continue
            beam_yaw = pose_yaw_rad + angle_min_rad + idx * angle_increment_rad
            is_hit = (not math.isinf(raw_r)) and (range_min_m <= raw_r < range_max_m)
            if not is_hit and (not math.isinf(raw_r)) and raw_r < range_min_m:
                continue

            trace_dist = raw_r if is_hit else free_clear_cap_m
            ex = sx + trace_dist * math.cos(beam_yaw)
            ey = sy + trace_dist * math.sin(beam_yaw)
            if is_hit:
                gx1_chk, gy1_chk = self.world_to_grid(ex, ey)
                if not self.in_bounds(gx1_chk, gy1_chk):
                    self.ensure_world_bounds(ex - 0.25, ey - 0.25, ex + 0.25, ey + 0.25)
                    gx0, gy0 = self.world_to_grid(sx, sy)
            gx1, gy1 = self.world_to_grid(ex, ey)

            cells = bresenham_line(gx0, gy0, gx1, gy1)
            if is_hit:
                for cx, cy in cells[:-1]:
                    self._add_log_odds(cx, cy, self.log_odds_miss)
                end_x, end_y = cells[-1]
                self._add_log_odds(end_x, end_y, self.log_odds_hit)
            else:
                for cx, cy in cells:
                    if not self.in_bounds(cx, cy):
                        break
                    self._add_log_odds(cx, cy, self.log_odds_miss)
            changed = True

        if changed:
            self._version += 1

    def mark_virtual_obstacle(
        self,
        pose_x_m: float,
        pose_y_m: float,
        pose_yaw_rad: float,
        dist_m: float = 0.18,
        half_width_m: float = 0.08,
    ) -> None:
        cos_yaw = math.cos(pose_yaw_rad)
        sin_yaw = math.sin(pose_yaw_rad)
        perp_x = -sin_yaw
        perp_y = cos_yaw
        cx = pose_x_m + dist_m * cos_yaw
        cy = pose_y_m + dist_m * sin_yaw
        self.ensure_world_bounds(cx - 0.25, cy - 0.25, cx + 0.25, cy + 0.25)
        for lat in (-half_width_m, -0.5 * half_width_m, 0.0, 0.5 * half_width_m, half_width_m):
            wx = cx + lat * perp_x
            wy = cy + lat * perp_y
            gx, gy = self.world_to_grid(wx, wy)
            self._add_log_odds(gx, gy, self.log_odds_hit * 1.6)
        self._version += 1

    def integrate_wall_segment(
        self,
        x0_m: float,
        y0_m: float,
        x1_m: float,
        y1_m: float,
        weight: float = 0.55,
    ) -> None:
        """Reinforce crisp 2D wall cells from a Ferrolho-fitted vertical 3D wall plane."""
        self.ensure_world_bounds(
            min(x0_m, x1_m) - 0.25,
            min(y0_m, y1_m) - 0.25,
            max(x0_m, x1_m) + 0.25,
            max(y0_m, y1_m) + 0.25,
        )
        gx0, gy0 = self.world_to_grid(x0_m, y0_m)
        gx1, gy1 = self.world_to_grid(x1_m, y1_m)
        for cx, cy in bresenham_line(gx0, gy0, gx1, gy1):
            self._add_log_odds(cx, cy, self.log_odds_hit * weight)
        self._version += 1

    def _integrate_short_cone(
        self,
        pose_x_m: float,
        pose_y_m: float,
        cone_yaw_rad: float,
        range_mm: int,
        sensor_offset_x_m: float,
        sensor_offset_y_m: float,
        pose_yaw_rad: float,
        max_clear_m: float = 0.45,
        half_fov_rad: float = 0.0,
    ) -> None:
        del max_clear_m, half_fov_rad
        dist_m = float(range_mm) * 0.001
        if range_mm < 25 or dist_m >= 0.45:
            return

        cos_yaw = math.cos(pose_yaw_rad)
        sin_yaw = math.sin(pose_yaw_rad)
        sx = pose_x_m + sensor_offset_x_m * cos_yaw - sensor_offset_y_m * sin_yaw
        sy = pose_y_m + sensor_offset_x_m * sin_yaw + sensor_offset_y_m * cos_yaw
        gx0, gy0 = self.world_to_grid(sx, sy)
        if not self.in_bounds(gx0, gy0):
            return

        # Strict glass/dark close-range fallback: single centerline ray only (<0.45m), low weight
        ex = sx + dist_m * math.cos(cone_yaw_rad)
        ey = sy + dist_m * math.sin(cone_yaw_rad)
        gx1_chk, gy1_chk = self.world_to_grid(ex, ey)
        if not self.in_bounds(gx1_chk, gy1_chk):
            self.ensure_world_bounds(ex - 0.2, ey - 0.2, ex + 0.2, ey + 0.2)
            gx0, gy0 = self.world_to_grid(sx, sy)
        gx1, gy1 = self.world_to_grid(ex, ey)
        cells = bresenham_line(gx0, gy0, gx1, gy1)
        for cx, cy in cells[:-1]:
            self._add_log_odds(cx, cy, 0.25 * self.log_odds_miss)
        end_x, end_y = cells[-1]
        self._add_log_odds(end_x, end_y, 0.38 * self.log_odds_hit)
        self._version += 1

    def integrate_rear_range(
        self,
        pose_x_m: float,
        pose_y_m: float,
        pose_yaw_rad: float,
        rear_mm: int,
        sensor_mask: int,
        cliff_mask: int = 0,
        sensor_offset_x_m: float = -0.065,
        sensor_offset_y_m: float = 0.0,
        max_clear_m: float = 1.40,
        half_fov_rad: float = 0.20,
    ) -> None:
        has_rear = bool(sensor_mask & (AUX_SENS_L0X_REAR | AUX_SENS_US_REAR))
        has_cliff = bool((sensor_mask & AUX_SENS_CLIFF_REAR) and (cliff_mask & 1))
        if not has_rear and not has_cliff:
            return

        rear_yaw = pose_yaw_rad + math.pi
        if has_cliff:
            cos_yaw = math.cos(pose_yaw_rad)
            sin_yaw = math.sin(pose_yaw_rad)
            sx = pose_x_m + sensor_offset_x_m * cos_yaw - sensor_offset_y_m * sin_yaw
            sy = pose_y_m + sensor_offset_x_m * sin_yaw + sensor_offset_y_m * cos_yaw
            for off in (-0.18, 0.0, 0.18):
                ex = sx + 0.12 * math.cos(rear_yaw + off)
                ey = sy + 0.12 * math.sin(rear_yaw + off)
                gx1, gy1 = self.world_to_grid(ex, ey)
                self._add_log_odds(gx1, gy1, self.log_odds_hit)
            self._version += 1
            return

        self._integrate_short_cone(
            pose_x_m,
            pose_y_m,
            rear_yaw,
            rear_mm,
            sensor_offset_x_m,
            sensor_offset_y_m,
            pose_yaw_rad,
            max_clear_m=max_clear_m,
            half_fov_rad=half_fov_rad,
        )

    def integrate_front_us_range(
        self,
        pose_x_m: float,
        pose_y_m: float,
        pose_yaw_rad: float,
        front_us_mm: int,
        sensor_mask: int,
        sensor_offset_x_m: float = 0.065,
        sensor_offset_y_m: float = 0.0,
        max_clear_m: float = 1.40,
        half_fov_rad: float = 0.20,
    ) -> None:
        if not (sensor_mask & AUX_SENS_US_FRONT):
            return
        self._integrate_short_cone(
            pose_x_m,
            pose_y_m,
            pose_yaw_rad,
            front_us_mm,
            sensor_offset_x_m,
            sensor_offset_y_m,
            pose_yaw_rad,
            max_clear_m=max_clear_m,
            half_fov_rad=half_fov_rad,
        )

    def integrate_ultrasonic_pair(
        self,
        pose_x_m: float,
        pose_y_m: float,
        pose_yaw_rad: float,
        front_us_mm: int,
        rear_mm: int,
        sensor_mask: int,
        cliff_mask: int = 0,
    ) -> None:
        self.integrate_front_us_range(pose_x_m, pose_y_m, pose_yaw_rad, front_us_mm, sensor_mask)
        self.integrate_rear_range(pose_x_m, pose_y_m, pose_yaw_rad, rear_mm, sensor_mask, cliff_mask)

    def clear_local_window(self, pose_x_m: float, pose_y_m: float, radius_m: float = 0.45) -> None:
        gx, gy = self.world_to_grid(pose_x_m, pose_y_m)
        r_cells = max(1, int(math.ceil(radius_m / self.resolution_m)))
        x0 = max(0, gx - r_cells)
        x1 = min(self.width_cells, gx + r_cells + 1)
        y0 = max(0, gy - r_cells)
        y1 = min(self.height_cells, gy + r_cells + 1)
        if x0 >= x1 or y0 >= y1:
            return
        yy, xx = np.ogrid[y0:y1, x0:x1]
        mask = ((xx - gx) ** 2 + (yy - gy) ** 2) <= (r_cells * r_cells)
        patch = self._log_odds[y0:y1, x0:x1]
        decay = 0.55 * self.log_odds_hit
        pos_mask = mask & (patch > 0.0)
        patch[pos_mask] = np.maximum(0.0, patch[pos_mask] - decay)
        self._version += 1

    def get_inflated_obstacle_mask(self, inflation_radius_m: float = 0.13, occ_thresh: int = 60) -> np.ndarray:
        key = (self._version, round(inflation_radius_m, 3), occ_thresh)
        if self._inflation_cache_key == key and self._inflation_cache_mask is not None:
            return self._inflation_cache_mask

        lo_thresh = math.log(occ_thresh / max(1.0, 100.0 - occ_thresh))
        occ = self._observed & (self._log_odds >= lo_thresh)
        r_cells = max(1, int(round(inflation_radius_m / self.resolution_m)))
        if not np.any(occ):
            inflated = occ
        elif _SCIPY_NDIMAGE_OK and binary_dilation is not None:
            yy, xx = np.ogrid[-r_cells : r_cells + 1, -r_cells : r_cells + 1]
            struct_elem = (xx * xx + yy * yy) <= (r_cells * r_cells)
            inflated = binary_dilation(occ, structure=struct_elem)
        else:
            inflated = occ.copy()
            for dy in range(-r_cells, r_cells + 1):
                for dx in range(-r_cells, r_cells + 1):
                    if dx * dx + dy * dy > r_cells * r_cells:
                        continue
                    ys_src = slice(max(0, -dy), self.height_cells - max(0, dy))
                    xs_src = slice(max(0, -dx), self.width_cells - max(0, dx))
                    ys_dst = slice(max(0, dy), self.height_cells - max(0, -dy))
                    xs_dst = slice(max(0, dx), self.width_cells - max(0, -dx))
                    inflated[ys_dst, xs_dst] |= occ[ys_src, xs_src]

        self._inflation_cache_key = key
        self._inflation_cache_mask = inflated
        return inflated

    def query_rear_clearance_m(
        self,
        pose_x_m: float,
        pose_y_m: float,
        pose_yaw_rad: float,
        max_dist_m: float = 0.65,
        half_width_m: float = 0.10,
        occ_thresh: int = 60,
    ) -> float:
        lo_thresh = math.log(occ_thresh / max(1.0, 100.0 - occ_thresh))
        occ = self._observed & (self._log_odds >= lo_thresh)
        if not np.any(occ):
            return max_dist_m

        rear_yaw = pose_yaw_rad + math.pi
        cos_r = math.cos(rear_yaw)
        sin_r = math.sin(rear_yaw)
        perp_x = -sin_r
        perp_y = cos_r
        step_m = self.resolution_m * 0.75
        min_hit = max_dist_m

        for lat in (-half_width_m, 0.0, half_width_m):
            ox = pose_x_m + lat * perp_x
            oy = pose_y_m + lat * perp_y
            dist = 0.08
            while dist <= max_dist_m:
                wx = ox + dist * cos_r
                wy = oy + dist * sin_r
                gx, gy = self.world_to_grid(wx, wy)
                if self.in_bounds(gx, gy) and occ[gy, gx]:
                    if dist < min_hit:
                        min_hit = dist
                    break
                dist += step_m
        return min_hit

    def best_escape_heading_rad(
        self,
        pose_x_m: float,
        pose_y_m: float,
        preferred_yaw_rad: float | None = None,
        num_angles: int = 72,
        max_range_m: float = 2.0,
        occ_thresh: int = 60,
    ) -> tuple[float, float]:
        lo_thresh = math.log(occ_thresh / max(1.0, 100.0 - occ_thresh))
        occ = self._observed & (self._log_odds >= lo_thresh)
        best_yaw = preferred_yaw_rad if preferred_yaw_rad is not None else 0.0
        best_score = -1e9
        best_clear = 0.0
        step_m = max(0.03, self.resolution_m)

        for i in range(num_angles):
            theta = -math.pi + (2.0 * math.pi * i) / num_angles
            ct = math.cos(theta)
            st = math.sin(theta)
            px = -st
            py = ct

            corridor_clear = max_range_m
            observed_free_bonus = 0.0
            for lat in (-0.08, 0.0, 0.08):
                ox = pose_x_m + lat * px
                oy = pose_y_m + lat * py
                d = 0.10
                while d <= max_range_m:
                    gx, gy = self.world_to_grid(ox + d * ct, oy + d * st)
                    if not self.in_bounds(gx, gy):
                        break
                    if occ[gy, gx]:
                        if d < corridor_clear:
                            corridor_clear = d
                        break
                    if abs(lat) < 1e-4 and self._observed[gy, gx] and self._log_odds[gy, gx] < -0.2:
                        observed_free_bonus += 0.015
                    d += step_m

            align_bonus = 0.0
            if preferred_yaw_rad is not None:
                align_bonus = 0.18 * math.cos(wrap_angle_pi(theta - preferred_yaw_rad))
            score = corridor_clear + observed_free_bonus + align_bonus
            if score > best_score:
                best_score = score
                best_yaw = theta
                best_clear = corridor_clear

        return (wrap_angle_pi(best_yaw), best_clear)

    def plan_astar_path(
        self,
        start_x_m: float,
        start_y_m: float,
        goal_x_m: float,
        goal_y_m: float,
        inflation_radius_m: float = 0.13,
        max_expansions: int = 16000,
    ) -> list[tuple[float, float]]:
        self.ensure_world_bounds(
            min(start_x_m, goal_x_m) - 0.3,
            min(start_y_m, goal_y_m) - 0.3,
            max(start_x_m, goal_x_m) + 0.3,
            max(start_y_m, goal_y_m) + 0.3,
        )
        sx, sy = self.world_to_grid(start_x_m, start_y_m)
        gx, gy = self.world_to_grid(goal_x_m, goal_y_m)
        sx = max(0, min(self.width_cells - 1, sx))
        sy = max(0, min(self.height_cells - 1, sy))
        gx = max(0, min(self.width_cells - 1, gx))
        gy = max(0, min(self.height_cells - 1, gy))
        if (sx, sy) == (gx, gy):
            return [(goal_x_m, goal_y_m)]

        inflated = self.get_inflated_obstacle_mask(inflation_radius_m=inflation_radius_m)
        raw_occ = self._observed & (self._log_odds >= math.log(60.0 / 40.0))
        free_known = self._observed & (self._log_odds < -0.15)
        w = self.width_cells
        h = self.height_cells

        start_in_infl = bool(inflated[sy, sx])
        neighbors = (
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142),
        )
        open_heap: list[tuple[float, float, int, int]] = []
        g_score: dict[tuple[int, int], float] = {(sx, sy): 0.0}
        came_from: dict[tuple[int, int], tuple[int, int]] = {}
        h0 = math.hypot(gx - sx, gy - sy)
        heapq.heappush(open_heap, (h0, 0.0, sx, sy))
        closed: set[tuple[int, int]] = set()
        expansions = 0
        found = False

        while open_heap and expansions < max_expansions:
            _, cur_g, cx, cy = heapq.heappop(open_heap)
            if (cx, cy) in closed:
                continue
            if (cx, cy) == (gx, gy):
                found = True
                break
            closed.add((cx, cy))
            expansions += 1

            for dx, dy, step_cost in neighbors:
                nx = cx + dx
                ny = cy + dy
                if not (0 <= nx < w and 0 <= ny < h):
                    continue
                if (nx, ny) in closed:
                    continue
                if raw_occ[ny, nx]:
                    continue
                if inflated[ny, nx]:
                    if not (start_in_infl and abs(nx - sx) <= 4 and abs(ny - sy) <= 4):
                        if (nx, ny) != (gx, gy):
                            continue
                    cell_mult = 4.0
                elif free_known[ny, nx]:
                    cell_mult = 1.0
                else:
                    cell_mult = 1.5

                ng = cur_g + step_cost * cell_mult
                if ng < g_score.get((nx, ny), 1e18):
                    g_score[(nx, ny)] = ng
                    came_from[(nx, ny)] = (cx, cy)
                    f = ng + math.hypot(gx - nx, gy - ny)
                    heapq.heappush(open_heap, (f, ng, nx, ny))

        if not found:
            return []

        rev: list[tuple[int, int]] = []
        cur = (gx, gy)
        while cur != (sx, sy):
            rev.append(cur)
            cur = came_from[cur]
        rev.reverse()
        if not rev:
            return [(goal_x_m, goal_y_m)]

        waypoints: list[tuple[float, float]] = []
        step_stride = 3
        for idx in range(0, len(rev), step_stride):
            waypoints.append(self.grid_to_world(rev[idx][0], rev[idx][1]))
        waypoints[-1] = (goal_x_m, goal_y_m)
        return waypoints

    def get_occupancy_grid(self) -> list[int]:
        out = np.full((self.height_cells, self.width_cells), -1, dtype=np.int16)
        obs = self._observed
        if np.any(obs):
            probs = 1.0 / (1.0 + np.exp(-self._log_odds[obs]))
            out[obs] = np.clip(np.rint(probs * 100.0), 0, 100).astype(np.int16)
        return out.ravel().tolist()

    def count_cell_states(self, free_thresh: int = 35, occ_thresh: int = 65) -> tuple[int, int, int]:
        obs = self._observed
        total = int(self._log_odds.size)
        obs_cnt = int(np.count_nonzero(obs))
        unknown_cnt = total - obs_cnt
        if obs_cnt == 0:
            return (unknown_cnt, 0, 0)
        probs = 1.0 / (1.0 + np.exp(-self._log_odds[obs]))
        occ_vals = np.rint(probs * 100.0)
        free_cnt = int(np.count_nonzero(occ_vals <= free_thresh))
        occ_cnt = int(np.count_nonzero(occ_vals >= occ_thresh))
        return (unknown_cnt, free_cnt, occ_cnt)


class CorrelativeScanMatcher2D:
    """Lightweight vectorized Olson-style scan-to-map matcher for camera-free onboard SLAM."""

    def __init__(
        self,
        max_xy_Window_m: float = 0.12,
        xy_step_m: float = 0.03,
        max_yaw_rad: float = 0.122173,
        yaw_steps: int = 11,
        min_hit_rays: int = 4,
        min_map_occ_cells: int = 16,
    ) -> None:
        n_xy = max(1, int(round(max_xy_Window_m / max(0.01, xy_step_m))))
        offs_1d = np.linspace(-n_xy * xy_step_m, n_xy * xy_step_m, 2 * n_xy + 1, dtype=np.float64)
        dx_g, dy_g = np.meshgrid(offs_1d, offs_1d, indexing="xy")
        self._dx = dx_g.ravel()
        self._dy = dy_g.ravel()
        self._zero_xy_idx = int(np.argmin(self._dx * self._dx + self._dy * self._dy))

        ys = max(3, int(yaw_steps) | 1)
        self._dyaw = np.linspace(-float(max_yaw_rad), float(max_yaw_rad), ys, dtype=np.float64)
        self._zero_yaw_idx = ys // 2

        self._xy_pen = 8.0 * (self._dx * self._dx + self._dy * self._dy)
        self._yaw_pen = 6.0 * (self._dyaw * self._dyaw)

        self.min_hit_rays = int(min_hit_rays)
        self.min_map_occ_cells = int(min_map_occ_cells)

        self._cached_version: int = -1
        self._cached_occ_count: int = 0
        self._likelihood: np.ndarray | None = None
        self._free_pen: np.ndarray | None = None

    def reset(self) -> None:
        self._cached_version = -1
        self._cached_occ_count = 0
        self._likelihood = None
        self._free_pen = None

    def _ensure_likelihood_field(self, mapper: FallbackOccupancyMapper) -> bool:
        if self._cached_version != mapper._version or self._likelihood is None:
            lo = mapper._log_odds
            occ_mask = lo > 0.65
            self._cached_occ_count = int(np.count_nonzero(occ_mask))
            if self._cached_occ_count < self.min_map_occ_cells:
                self._cached_version = mapper._version
                self._likelihood = None
                self._free_pen = None
                return False

            norm_occ = np.clip(lo, 0.0, mapper.log_odds_max) / max(1.0, mapper.log_odds_max)
            pad = np.pad(norm_occ, 1, mode="constant", constant_values=0.0)
            by = 0.25 * pad[:-2, :] + 0.50 * pad[1:-1, :] + 0.25 * pad[2:, :]
            bxy = 0.25 * by[:, :-2] + 0.50 * by[:, 1:-1] + 0.25 * by[:, 2:]
            self._likelihood = np.maximum(norm_occ, 0.85 * bxy).astype(np.float32, copy=False)
            self._free_pen = np.where(lo < -0.75, np.clip((-lo - 0.5) / 3.5, 0.0, 0.45), 0.0).astype(np.float32, copy=False)
            self._cached_version = mapper._version
        return self._likelihood is not None and self._cached_occ_count >= self.min_map_occ_cells

    def match_scan(
        self,
        mapper: FallbackOccupancyMapper,
        prior_x_m: float,
        prior_y_m: float,
        prior_yaw_rad: float,
        ranges: Sequence[float],
        angle_min_rad: float,
        angle_increment_rad: float,
        range_min_m: float = 0.06,
        range_max_m: float = 3.20,
        sensor_offset_x_m: float = 0.050,
        sensor_offset_y_m: float = 0.000,
        front_us_mm: int | None = None,
        rear_us_mm: int | None = None,
    ) -> tuple[float, float, float, bool]:
        if not self._ensure_likelihood_field(mapper):
            return (prior_x_m, prior_y_m, prior_yaw_rad, False)
        assert self._likelihood is not None

        pts_x: list[float] = []
        pts_y: list[float] = []
        weights: list[float] = []
        for idx, raw_r in enumerate(ranges):
            if math.isnan(raw_r) or math.isinf(raw_r):
                continue
            if range_min_m <= raw_r < range_max_m:
                ang = angle_min_rad + idx * angle_increment_rad
                pts_x.append(sensor_offset_x_m + raw_r * math.cos(ang))
                pts_y.append(sensor_offset_y_m + raw_r * math.sin(ang))
                weights.append(1.0)

        if front_us_mm is not None and 60 <= front_us_mm <= 1600:
            pts_x.append(0.080 + float(front_us_mm) * 0.001)
            pts_y.append(0.0)
            weights.append(0.55)
        if rear_us_mm is not None and 60 <= rear_us_mm <= 1600:
            pts_x.append(-0.080 - float(rear_us_mm) * 0.001)
            pts_y.append(0.0)
            weights.append(0.55)

        if len(pts_x) < self.min_hit_rays:
            return (prior_x_m, prior_y_m, prior_yaw_rad, False)

        bx = np.asarray(pts_x, dtype=np.float64)
        by = np.asarray(pts_y, dtype=np.float64)
        w = np.asarray(weights, dtype=np.float64)
        w /= max(1e-6, float(np.sum(w)))

        yaws = prior_yaw_rad + self._dyaw
        cy = np.cos(yaws)[:, None]
        sy = np.sin(yaws)[:, None]

        # Shape: (A, N)
        rx = cy * bx[None, :] - sy * by[None, :] + prior_x_m
        ry = sy * bx[None, :] + cy * by[None, :] + prior_y_m

        # Shape: (A, T, N)
        wx = rx[:, None, :] + self._dx[None, :, None]
        wy = ry[:, None, :] + self._dy[None, :, None]

        inv_res = 1.0 / mapper.resolution_m
        gx = np.floor((wx - mapper.origin_x_m) * inv_res).astype(np.intp)
        gy = np.floor((wy - mapper.origin_y_m) * inv_res).astype(np.intp)

        h, wid = self._likelihood.shape
        inb = (gx >= 0) & (gx < wid) & (gy >= 0) & (gy < h)
        gx_safe = np.clip(gx, 0, wid - 1)
        gy_safe = np.clip(gy, 0, h - 1)

        vals = np.where(inb, self._likelihood[gy_safe, gx_safe], 0.0)
        pen_f = np.where(inb, self._free_pen[gy_safe, gx_safe], 0.0) if self._free_pen is not None else 0.0
        raw_scores = np.sum((vals - pen_f) * w[None, None, :], axis=2)  # (A, T)
        reg_scores = raw_scores - self._yaw_pen[:, None] - self._xy_pen[None, :]

        zero_score = float(reg_scores[self._zero_yaw_idx, self._zero_xy_idx])
        flat_idx = int(np.argmax(reg_scores))
        a_idx, t_idx = divmod(flat_idx, reg_scores.shape[1])
        best_score = float(reg_scores[a_idx, t_idx])
        best_raw = float(raw_scores[a_idx, t_idx])

        if best_raw < 0.30 or (best_score - zero_score) < 0.025:
            return (prior_x_m, prior_y_m, prior_yaw_rad, False)

        corr_x = float(self._dx[t_idx])
        corr_y = float(self._dy[t_idx])
        # Covariance / aperture guard: on single flat hallways without corners, constrain shift along wall normal only
        pts_w = np.column_stack((rx[a_idx], ry[a_idx]))
        if pts_w.shape[0] >= 4:
            centered = pts_w - np.mean(pts_w, axis=0)
            eigvals, eigvecs = np.linalg.eigh((centered.T @ centered) / max(1, pts_w.shape[0]))
            if eigvals[1] > 1e-5 and (eigvals[0] / eigvals[1]) < 0.04:
                normal_v = eigvecs[:, 0]
                proj_n = corr_x * float(normal_v[0]) + corr_y * float(normal_v[1])
                corr_x = proj_n * float(normal_v[0])
                corr_y = proj_n * float(normal_v[1])

        return (
            float(prior_x_m + corr_x),
            float(prior_y_m + corr_y),
            wrap_angle_pi(float(prior_yaw_rad + self._dyaw[a_idx])),
            True,
        )

    def match_submap(
        self,
        mapper: FallbackOccupancyMapper,
        prior_x_m: float,
        prior_y_m: float,
        prior_yaw_rad: float,
        submap_pts_world: Sequence[tuple[float, float]],
    ) -> tuple[float, float, float, bool]:
        if not self._ensure_likelihood_field(mapper):
            return (prior_x_m, prior_y_m, prior_yaw_rad, False)
        assert self._likelihood is not None
        if len(submap_pts_world) < 10:
            return (prior_x_m, prior_y_m, prior_yaw_rad, False)

        pts_arr = np.asarray(submap_pts_world, dtype=np.float64)
        dx_w = pts_arr[:, 0] - prior_x_m
        dy_w = pts_arr[:, 1] - prior_y_m
        c0 = math.cos(prior_yaw_rad)
        s0 = math.sin(prior_yaw_rad)
        lx = c0 * dx_w + s0 * dy_w
        ly = -s0 * dx_w + c0 * dy_w

        dyaws = np.linspace(-math.radians(9.0), math.radians(9.0), 13)
        dxs = np.linspace(-0.15, 0.15, 11)
        dys = np.linspace(-0.15, 0.15, 11)
        gx_off, gy_off = np.meshgrid(dxs, dys, indexing="ij")
        sdx = gx_off.ravel()
        sdy = gy_off.ravel()
        zero_a = 6
        zero_t = 60  # center of 11x11

        yaws = prior_yaw_rad + dyaws
        cy = np.cos(yaws)[:, None]
        sy = np.sin(yaws)[:, None]
        rx = cy * lx[None, :] - sy * ly[None, :] + prior_x_m
        ry = sy * lx[None, :] + cy * ly[None, :] + prior_y_m

        wx = rx[:, None, :] + sdx[None, :, None]
        wy = ry[:, None, :] + sdy[None, :, None]

        inv_res = 1.0 / mapper.resolution_m
        gx = np.floor((wx - mapper.origin_x_m) * inv_res).astype(np.intp)
        gy = np.floor((wy - mapper.origin_y_m) * inv_res).astype(np.intp)
        h, wid = self._likelihood.shape
        inb = (gx >= 0) & (gx < wid) & (gy >= 0) & (gy < h)
        gx_safe = np.clip(gx, 0, wid - 1)
        gy_safe = np.clip(gy, 0, h - 1)

        vals = np.where(inb, self._likelihood[gy_safe, gx_safe], 0.0)
        pen_f = np.where(inb, self._free_pen[gy_safe, gx_safe], 0.0) if self._free_pen is not None else 0.0
        raw_scores = np.mean(vals - pen_f, axis=2)
        yaw_pen = 0.05 * (dyaws / max(1e-6, math.radians(9.0))) ** 2
        xy_pen = 0.06 * ((sdx ** 2 + sdy ** 2) / (0.15 ** 2))
        reg_scores = raw_scores - yaw_pen[:, None] - xy_pen[None, :]

        zero_score = float(reg_scores[zero_a, zero_t])
        flat_idx = int(np.argmax(reg_scores))
        a_idx, t_idx = divmod(flat_idx, reg_scores.shape[1])
        best_score = float(reg_scores[a_idx, t_idx])
        best_raw = float(raw_scores[a_idx, t_idx])

        if best_raw < 0.25 or (best_score - zero_score) < 0.018:
            return (prior_x_m, prior_y_m, prior_yaw_rad, False)

        corr_x = float(sdx[t_idx])
        corr_y = float(sdy[t_idx])
        pts_w = np.column_stack((rx[a_idx], ry[a_idx]))
        if pts_w.shape[0] >= 6:
            centered = pts_w - np.mean(pts_w, axis=0)
            eigvals, eigvecs = np.linalg.eigh((centered.T @ centered) / max(1, pts_w.shape[0]))
            if eigvals[1] > 1e-5 and (eigvals[0] / eigvals[1]) < 0.06:
                normal_v = eigvecs[:, 0]
                proj_n = corr_x * float(normal_v[0]) + corr_y * float(normal_v[1])
                corr_x = proj_n * float(normal_v[0])
                corr_y = proj_n * float(normal_v[1])

        return (
            float(prior_x_m + corr_x),
            float(prior_y_m + corr_y),
            wrap_angle_pi(float(prior_yaw_rad + dyaws[a_idx])),
            True,
        )


class KeyframeSubmapSLAM:
    """Stop-and-sweep keyframe manager for narrow-FOV VL53L5CX mapping."""

    def __init__(
        self,
        distance_interval_m: float = 0.75,
        yaw_interval_rad: float = 0.90,
        settle_sec: float = 0.50,
        sweep_target_rad: float = math.pi * 1.15,
        sweep_w_radps: float = 1.05,
        sweep_timeout_sec: float = 4.5,
    ) -> None:
        self.distance_interval_m = float(distance_interval_m)
        self.yaw_interval_rad = float(yaw_interval_rad)
        self.settle_sec = float(settle_sec)
        self.sweep_target_rad = float(sweep_target_rad)
        self.sweep_w_radps = float(sweep_w_radps)
        self.sweep_timeout_sec = float(sweep_timeout_sec)
        self.reset()

    def reset(self, x_m: float = 0.0, y_m: float = 0.0, yaw_rad: float = 0.0) -> None:
        self.state: str = "IDLE"
        self.state_since: float = 0.0
        self.keyframe_count: int = 0
        self.last_keyframe_ts: float = 0.0
        self.last_kf_x: float = float(x_m)
        self.last_kf_y: float = float(y_m)
        self.last_kf_yaw: float = float(yaw_rad)
        self.anchor_x: float = float(x_m)
        self.anchor_y: float = float(y_m)
        self.anchor_yaw: float = float(yaw_rad)
        self._prev_sweep_yaw: float = float(yaw_rad)
        self.swept_rad: float = 0.0
        self._target_sweep_rad: float = self.sweep_target_rad
        self._local_scans: list[
            tuple[float, float, float, tuple[float, ...], float, float, float, float, float, float]
        ] = []
        self._local_wall_pts: dict[tuple[int, int], tuple[float, float]] = {}

    def needs_keyframe(self, x_m: float, y_m: float, yaw_rad: float, now: float) -> bool:
        if self.state != "IDLE":
            return False
        if self.keyframe_count == 0:
            return True
        dist = math.hypot(x_m - self.last_kf_x, y_m - self.last_kf_y)
        if dist >= self.distance_interval_m:
            return True
        dyaw = abs(wrap_angle_pi(yaw_rad - self.last_kf_yaw))
        if dyaw >= self.yaw_interval_rad and dist >= 0.35:
            return True
        return False

    def begin_sweep(
        self,
        x_m: float,
        y_m: float,
        yaw_rad: float,
        now: float,
        target_rad: float | None = None,
    ) -> None:
        self.state = "SETTLE"
        self.state_since = float(now)
        self.anchor_x = float(x_m)
        self.anchor_y = float(y_m)
        self.anchor_yaw = float(yaw_rad)
        self._prev_sweep_yaw = float(yaw_rad)
        self.swept_rad = 0.0
        self._target_sweep_rad = float(target_rad if target_rad is not None else self.sweep_target_rad)
        self._local_scans.clear()
        self._local_wall_pts.clear()

    def step_cmd(self, yaw_rad: float, now: float) -> tuple[float, float, str]:
        if self.state == "SETTLE":
            if (now - self.state_since) >= self.settle_sec:
                self.state = "SWEEP"
                self.state_since = float(now)
                self._prev_sweep_yaw = float(yaw_rad)
                self.swept_rad = 0.0
                return (0.0, self.sweep_w_radps, "SWEEP")
            return (0.0, 0.0, "SETTLE")
        if self.state == "SWEEP":
            dyaw = wrap_angle_pi(yaw_rad - self._prev_sweep_yaw)
            self._prev_sweep_yaw = float(yaw_rad)
            self.swept_rad += abs(dyaw)
            if self.swept_rad >= self._target_sweep_rad or (now - self.state_since) >= self.sweep_timeout_sec:
                return (0.0, 0.0, "READY")
            return (0.0, self.sweep_w_radps, "SWEEP")
        return (0.0, 0.0, "IDLE")

    def accumulate_scan(
        self,
        pose_x_m: float,
        pose_y_m: float,
        pose_yaw_rad: float,
        scan_ranges: Sequence[float],
        angle_min_rad: float,
        angle_increment_rad: float,
        range_min_m: float = 0.06,
        range_max_m: float = 1.80,
        sensor_offset_x_m: float = 0.050,
        sensor_offset_y_m: float = 0.0,
        wall_pts_xy: Sequence[tuple[float, float]] = (),
    ) -> None:
        if self.state != "SWEEP":
            return
        r_tup = tuple(float(r) for r in scan_ranges)
        self._local_scans.append((
            float(pose_x_m),
            float(pose_y_m),
            float(pose_yaw_rad),
            r_tup,
            float(angle_min_rad),
            float(angle_increment_rad),
            float(range_min_m),
            float(range_max_m),
            float(sensor_offset_x_m),
            float(sensor_offset_y_m),
        ))
        if wall_pts_xy:
            for wx, wy in wall_pts_xy:
                key = (int(math.floor(wx / 0.04)), int(math.floor(wy / 0.04)))
                self._local_wall_pts[key] = (float(wx), float(wy))
            return
        cy = math.cos(pose_yaw_rad)
        sy = math.sin(pose_yaw_rad)
        sx = pose_x_m + cy * sensor_offset_x_m - sy * sensor_offset_y_m
        sy_w = pose_y_m + sy * sensor_offset_x_m + cy * sensor_offset_y_m
        for idx, raw_r in enumerate(r_tup):
            if math.isnan(raw_r) or math.isinf(raw_r) or raw_r < range_min_m or raw_r >= range_max_m:
                continue
            ang = pose_yaw_rad + angle_min_rad + idx * angle_increment_rad
            wx = sx + raw_r * math.cos(ang)
            wy = sy_w + raw_r * math.sin(ang)
            key = (int(math.floor(wx / 0.04)), int(math.floor(wy / 0.04)))
            self._local_wall_pts[key] = (wx, wy)

    def register_and_reset(
        self,
        mapper: FallbackOccupancyMapper,
        scan_matcher: CorrelativeScanMatcher2D,
        ekf: PoseEkfSE2,
        pose_x_m: float,
        pose_y_m: float,
        pose_yaw_rad: float,
        now: float,
    ) -> tuple[float, float, float, bool]:
        pts_w = list(self._local_wall_pts.values())
        matched = False
        corr_x = pose_x_m
        corr_y = pose_y_m
        corr_yaw = pose_yaw_rad
        if self.keyframe_count > 0 and len(pts_w) >= 10:
            mx, my, myaw, matched = scan_matcher.match_submap(
                mapper, pose_x_m, pose_y_m, pose_yaw_rad, pts_w
            )
            if matched:
                ekf.update_odom_xy(mx, my, r_xy=0.015)
                corr_x, corr_y, corr_yaw = ekf.update_yaw(myaw, r_yaw=0.0020)

        dx_c = corr_x - pose_x_m
        dy_c = corr_y - pose_y_m
        dyaw_c = wrap_angle_pi(corr_yaw - pose_yaw_rad)
        cdy = math.cos(dyaw_c)
        sdy = math.sin(dyaw_c)

        for sx_p, sy_p, syaw_p, r_tup, a_min, a_inc, r_min, r_max, off_x, off_y in self._local_scans:
            if matched:
                rx_rel = sx_p - pose_x_m
                ry_rel = sy_p - pose_y_m
                ux = corr_x + cdy * rx_rel - sdy * ry_rel
                uy = corr_y + sdy * rx_rel + cdy * ry_rel
                uyaw = wrap_angle_pi(syaw_p + dyaw_c)
            else:
                ux, uy, uyaw = sx_p, sy_p, syaw_p
            mapper.integrate_scan(
                pose_x_m=ux,
                pose_y_m=uy,
                pose_yaw_rad=uyaw,
                ranges=r_tup,
                angle_min_rad=a_min,
                angle_increment_rad=a_inc,
                range_min_m=r_min,
                range_max_m=r_max,
                sensor_offset_x_m=off_x,
                sensor_offset_y_m=off_y,
            )

        self.keyframe_count += 1
        self.last_keyframe_ts = float(now)
        self.last_kf_x = float(corr_x)
        self.last_kf_y = float(corr_y)
        self.last_kf_yaw = float(corr_yaw)
        self.state = "IDLE"
        self._local_scans.clear()
        self._local_wall_pts.clear()
        return (float(corr_x), float(corr_y), float(corr_yaw), matched)


class FrontierExplorer2D:
    """Active frontier detector for MODE_AUTO_MAP: finds best reachable free-unknown boundary."""

    def __init__(self, min_cluster_cells: int = 4, failed_radius_m: float = 0.32) -> None:
        self.min_cluster_cells = int(min_cluster_cells)
        self.failed_radius_m = float(failed_radius_m)
        self._failed_goals: list[tuple[float, float]] = []

    def reset(self) -> None:
        self._failed_goals.clear()

    def mark_failed(self, gx_m: float, gy_m: float) -> None:
        self._failed_goals.append((float(gx_m), float(gy_m)))
        if len(self._failed_goals) > 64:
            self._failed_goals.pop(0)

    def _compute_frontier_mask(self, mapper: FallbackOccupancyMapper) -> np.ndarray | None:
        obs = mapper._observed
        if not np.any(obs):
            return None
        free = obs & (mapper._log_odds <= -0.30)
        unknown = ~obs
        if not np.any(free) or not np.any(unknown):
            return None

        adj_unk = np.zeros_like(free)
        adj_unk[1:, :] |= unknown[:-1, :]
        adj_unk[:-1, :] |= unknown[1:, :]
        adj_unk[:, 1:] |= unknown[:, :-1]
        adj_unk[:, :-1] |= unknown[:, 1:]

        occ = obs & (mapper._log_odds >= 0.45)
        near_occ = occ.copy()
        near_occ[1:, :] |= occ[:-1, :]
        near_occ[:-1, :] |= occ[1:, :]
        near_occ[:, 1:] |= occ[:, :-1]
        near_occ[:, :-1] |= occ[:, 1:]

        return free & adj_unk & (~near_occ)

    def frontier_mask(self, mapper: FallbackOccupancyMapper) -> np.ndarray | None:
        return self._compute_frontier_mask(mapper)

    def pick_next_frontier(
        self,
        mapper: FallbackOccupancyMapper,
        rover_x_m: float,
        rover_y_m: float,
    ) -> tuple[float, float, int] | None:
        frontier_mask = self._compute_frontier_mask(mapper)
        if frontier_mask is None:
            return None
        ys, xs = np.nonzero(frontier_mask)
        if xs.size == 0:
            return None

        h, w = frontier_mask.shape
        visited = np.zeros((h, w), dtype=bool)
        clusters: list[tuple[float, float, int]] = []
        for idx in range(int(xs.size)):
            sx, sy = int(xs[idx]), int(ys[idx])
            if visited[sy, sx]:
                continue
            q = [(sx, sy)]
            visited[sy, sx] = True
            sum_x = 0.0
            sum_y = 0.0
            cnt = 0
            while q:
                cx, cy = q.pop()
                wx, wy = mapper.grid_to_world(cx, cy)
                sum_x += wx
                sum_y += wy
                cnt += 1
                for nx, ny in ((cx + 1, cy), (cx - 1, cy), (cx, cy + 1), (cx, cy - 1)):
                    if 0 <= nx < w and 0 <= ny < h and not visited[ny, nx] and frontier_mask[ny, nx]:
                        visited[ny, nx] = True
                        q.append((nx, ny))
            if cnt >= self.min_cluster_cells:
                mx, my = sum_x / cnt, sum_y / cnt
                if any(math.hypot(mx - fx, my - fy) < self.failed_radius_m for fx, fy in self._failed_goals):
                    continue
                clusters.append((mx, my, cnt))

        if not clusters:
            return None

        best_score = -1e9
        best_pt = (clusters[0][0], clusters[0][1])
        for mx, my, cnt in clusters:
            dist = math.hypot(mx - rover_x_m, my - rover_y_m)
            if dist < 0.22:
                continue
            score = min(float(cnt), 45.0) / (dist + 0.65)
            if score > best_score:
                best_score = score
                best_pt = (mx, my)

        return (best_pt[0], best_pt[1], len(clusters))
