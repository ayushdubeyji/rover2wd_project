from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from .protocol_codec import (
    ROVER2WD_TOF_CELLS_4X4,
    ROVER2WD_TOF_CELLS_8X8,
    ROVER2WD_TOF_INVALID_MM,
)

DEFAULT_TOF_MOUNT_X_M = 0.050
DEFAULT_TOF_MOUNT_Y_M = 0.000
DEFAULT_TOF_MOUNT_Z_M = 0.155
DEFAULT_TOF_FOV_H_DEG = 45.0
DEFAULT_TOF_FOV_V_DEG = 45.0
DEFAULT_MIN_Z_BASE_M = 0.060
DEFAULT_MAX_Z_BASE_M = 0.450
DEFAULT_MIN_VALID_MM = 25
DEFAULT_MAX_VALID_MM = ROVER2WD_TOF_INVALID_MM
DEFAULT_WALL_MAX_RANGE_M = 1.80


@dataclass
class TofProjectionResult:
    grid_dim: int
    points_tof: list[tuple[float, float, float]]
    points_base: list[tuple[float, float, float]]
    rejected_floor_count: int
    rejected_ceiling_count: int
    angle_min: float
    angle_max: float
    angle_increment: float
    range_min: float
    range_max: float
    scan_ranges: list[float]
    min_front_mm: int
    left_clear_mm: int
    right_clear_mm: int


def build_frustum_unit_rays(
    grid_dim: int,
    fov_h_deg: float = DEFAULT_TOF_FOV_H_DEG,
    fov_v_deg: float = DEFAULT_TOF_FOV_V_DEG,
) -> tuple[list[tuple[float, float, float]], list[float]]:
    if grid_dim not in (4, 8):
        raise ValueError(f"Unsupported VL53L5CX grid_dim {grid_dim}; expected 4 or 8")
    fov_h_rad = math.radians(fov_h_deg)
    fov_v_rad = math.radians(fov_v_deg)
    step_h = fov_h_rad / grid_dim
    step_v = fov_v_rad / grid_dim
    half_idx = (grid_dim - 1) * 0.5

    col_azimuths = [(half_idx - c) * step_h for c in range(grid_dim)]
    row_elevations = [(half_idx - r) * step_v for r in range(grid_dim)]

    unit_rays: list[tuple[float, float, float]] = []
    for elev in row_elevations:
        uz = math.tan(elev)
        for azim in col_azimuths:
            uy = math.tan(azim)
            unit_rays.append((1.0, uy, uz))
    return unit_rays, col_azimuths


def _att_rot(roll_rad: float, pitch_rad: float, yaw_rad: float) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]:
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _rot_vec(m: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]], x: float, y: float, z: float) -> tuple[float, float, float]:
    return (
        m[0][0] * x + m[0][1] * y + m[0][2] * z,
        m[1][0] * x + m[1][1] * y + m[1][2] * z,
        m[2][0] * x + m[2][1] * y + m[2][2] * z,
    )


class TofFrustumProjector:
    def __init__(
        self,
        mount_x_m: float = DEFAULT_TOF_MOUNT_X_M,
        mount_y_m: float = DEFAULT_TOF_MOUNT_Y_M,
        mount_z_m: float = DEFAULT_TOF_MOUNT_Z_M,
        tof_pitch_deg: float = 0.0,
        mount_yaw_deg: float = 0.0,
        fov_h_deg: float = DEFAULT_TOF_FOV_H_DEG,
        fov_v_deg: float = DEFAULT_TOF_FOV_V_DEG,
        min_z_base_m: float = DEFAULT_MIN_Z_BASE_M,
        max_z_base_m: float = DEFAULT_MAX_Z_BASE_M,
        range_min_m: float = 0.03,
        range_max_m: float = 4.00,
        wall_max_range_m: float = DEFAULT_WALL_MAX_RANGE_M,
    ) -> None:
        self.mount_x_m = float(mount_x_m)
        self.mount_y_m = float(mount_y_m)
        self.mount_z_m = float(mount_z_m)
        self.tof_pitch_deg = float(tof_pitch_deg)
        self.mount_yaw_deg = float(mount_yaw_deg)
        self.fov_h_deg = float(fov_h_deg)
        self.fov_v_deg = float(fov_v_deg)
        self.min_z_base_m = float(min_z_base_m)
        self.max_z_base_m = float(max_z_base_m)
        self.range_min_m = float(range_min_m)
        self.range_max_m = float(range_max_m)
        self.wall_max_range_m = float(wall_max_range_m)

        self._rays_4, self._azim_4 = build_frustum_unit_rays(4, self.fov_h_deg, self.fov_v_deg)
        self._rays_8, self._azim_8 = build_frustum_unit_rays(8, self.fov_h_deg, self.fov_v_deg)

    def set_pitch_deg(self, tof_pitch_deg: float) -> None:
        self.tof_pitch_deg = float(tof_pitch_deg)

    def set_yaw_deg(self, mount_yaw_deg: float) -> None:
        self.mount_yaw_deg = float(mount_yaw_deg)

    def project(
        self,
        tof_mm: Sequence[float],
        tof_resolution: int | None = None,
        tof_pitch_deg: float | None = None,
        roll_deg: float = 0.0,
        pitch_deg: float = 0.0,
    ) -> TofProjectionResult:
        if tof_resolution is None:
            tof_resolution = ROVER2WD_TOF_CELLS_4X4 if len(tof_mm) == ROVER2WD_TOF_CELLS_4X4 else ROVER2WD_TOF_CELLS_8X8
        if tof_resolution == ROVER2WD_TOF_CELLS_4X4:
            grid_dim = 4
            rays = self._rays_4
            col_azims = self._azim_4
        elif tof_resolution == ROVER2WD_TOF_CELLS_8X8:
            grid_dim = 8
            rays = self._rays_8
            col_azims = self._azim_8
        else:
            raise ValueError(f"Unsupported tof_resolution {tof_resolution}; expected 16 or 64")

        cell_count = grid_dim * grid_dim
        if len(tof_mm) < cell_count:
            raise ValueError(f"Expected at least {cell_count} ToF cells, got {len(tof_mm)}")

        pitch_rad = math.radians(self.tof_pitch_deg if tof_pitch_deg is None else tof_pitch_deg)
        yaw_rad = math.radians(self.mount_yaw_deg)
        body_roll_rad = math.radians(float(roll_deg))
        body_pitch_rad = math.radians(float(pitch_deg))
        r_body = _att_rot(body_roll_rad, body_pitch_rad, 0.0)
        r_mount = _att_rot(0.0, pitch_rad, yaw_rad)
        cos_y = math.cos(yaw_rad)
        sin_y = math.sin(yaw_rad)
        mx_b = self.mount_x_m * cos_y - self.mount_y_m * sin_y
        my_b = self.mount_x_m * sin_y + self.mount_y_m * cos_y
        mx_w, my_w, mz_w = _rot_vec(r_body, mx_b, my_b, self.mount_z_m)

        points_tof: list[tuple[float, float, float]] = []
        points_base: list[tuple[float, float, float]] = []
        rejected_floor = 0
        rejected_ceiling = 0

        col_min_horiz_m = [math.nan] * grid_dim
        col_has_open_ray = [False] * grid_dim
        col_clear_mm = [float(DEFAULT_MAX_VALID_MM)] * grid_dim

        for idx in range(cell_count):
            col = idx % grid_dim
            d_mm = float(tof_mm[idx])
            if d_mm < DEFAULT_MIN_VALID_MM:
                continue

            ux, uy, uz = rays[idx]
            rx_m, ry_m, rz_m = _rot_vec(r_mount, ux, uy, uz)
            wx_u, wy_u, wz_u = _rot_vec(r_body, rx_m, ry_m, rz_m)
            if d_mm >= DEFAULT_MAX_VALID_MM:
                z_probe = mz_w + 1.2 * wz_u
                z_far = mz_w + 2.5 * wz_u
                if self.min_z_base_m <= z_probe <= self.max_z_base_m and z_far >= 0.0:
                    col_has_open_ray[col] = True
                continue

            dist_m = d_mm * 0.001
            x_tof = dist_m * ux
            y_tof = dist_m * uy
            z_tof = dist_m * uz

            x_rot = dist_m * wx_u
            y_rot = dist_m * wy_u
            z_rot = dist_m * wz_u

            x_base = mx_w + x_rot
            y_base = my_w + y_rot
            z_base = mz_w + z_rot

            if z_base < self.min_z_base_m:
                rejected_floor += 1
                continue
            if z_base > self.max_z_base_m:
                rejected_ceiling += 1
                continue

            points_tof.append((x_tof, y_tof, z_tof))
            points_base.append((x_base, y_base, z_base))

            horiz_m = math.hypot(x_rot, y_rot)
            if horiz_m > self.wall_max_range_m:
                col_has_open_ray[col] = True
            elif horiz_m >= self.range_min_m and (math.isnan(col_min_horiz_m[col]) or horiz_m < col_min_horiz_m[col]):
                col_min_horiz_m[col] = horiz_m
            horiz_mm = horiz_m * 1000.0
            if horiz_mm < col_clear_mm[col]:
                col_clear_mm[col] = horiz_mm

        for col in range(grid_dim):
            if math.isnan(col_min_horiz_m[col]) and col_has_open_ray[col]:
                col_min_horiz_m[col] = math.inf

        step_rad = math.radians(self.fov_h_deg) / grid_dim
        angle_min = col_azims[-1] + yaw_rad
        angle_max = col_azims[0] + yaw_rad
        scan_ranges = [col_min_horiz_m[grid_dim - 1 - i] for i in range(grid_dim)]

        half_cols = grid_dim // 2
        if grid_dim == 4:
            center_cols = (1, 2)
        else:
            center_cols = (2, 3, 4, 5)
        left_cols = range(0, half_cols)
        right_cols = range(half_cols, grid_dim)

        min_front_mm = int(round(min(col_clear_mm[c] for c in center_cols)))
        left_clear_mm = int(round(sum(col_clear_mm[c] for c in left_cols) / len(left_cols)))
        right_clear_mm = int(round(sum(col_clear_mm[c] for c in right_cols) / len(right_cols)))

        return TofProjectionResult(
            grid_dim=grid_dim,
            points_tof=points_tof,
            points_base=points_base,
            rejected_floor_count=rejected_floor,
            rejected_ceiling_count=rejected_ceiling,
            angle_min=angle_min,
            angle_max=angle_max,
            angle_increment=step_rad,
            range_min=self.range_min_m,
            range_max=self.range_max_m,
            scan_ranges=scan_ranges,
            min_front_mm=max(0, min(DEFAULT_MAX_VALID_MM, min_front_mm)),
            left_clear_mm=max(0, min(DEFAULT_MAX_VALID_MM, left_clear_mm)),
            right_clear_mm=max(0, min(DEFAULT_MAX_VALID_MM, right_clear_mm)),
        )
