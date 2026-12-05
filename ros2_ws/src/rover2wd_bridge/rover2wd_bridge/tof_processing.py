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
DEFAULT_MIN_Z_BASE_M = 0.035
DEFAULT_MAX_Z_BASE_M = 0.450
DEFAULT_MIN_VALID_MM = 25
DEFAULT_MAX_VALID_MM = ROVER2WD_TOF_INVALID_MM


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
            inv_norm = 1.0 / math.sqrt(1.0 + uy * uy + uz * uz)
            unit_rays.append((inv_norm, uy * inv_norm, uz * inv_norm))
    return unit_rays, col_azimuths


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
        cos_p = math.cos(pitch_rad)
        sin_p = math.sin(pitch_rad)
        yaw_rad = math.radians(self.mount_yaw_deg)
        cos_y = math.cos(yaw_rad)
        sin_y = math.sin(yaw_rad)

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
            if d_mm >= DEFAULT_MAX_VALID_MM:
                bx = ux * cos_p + uz * sin_p
                bz = -ux * sin_p + uz * cos_p
                z_probe = self.mount_z_m + 1.2 * bz
                z_far = self.mount_z_m + 2.5 * bz
                if bx > 0.1 and self.min_z_base_m <= z_probe <= self.max_z_base_m and z_far >= 0.0:
                    col_has_open_ray[col] = True
                continue

            dist_m = d_mm * 0.001
            x_tof = dist_m * ux
            y_tof = dist_m * uy
            z_tof = dist_m * uz

            x_rot = x_tof * cos_p + z_tof * sin_p
            y_rot = y_tof
            z_rot = -x_tof * sin_p + z_tof * cos_p

            x_b = x_rot * cos_y - y_rot * sin_y
            y_b = x_rot * sin_y + y_rot * cos_y
            x_base = self.mount_x_m * cos_y - self.mount_y_m * sin_y + x_b
            y_base = self.mount_x_m * sin_y + self.mount_y_m * cos_y + y_b
            z_base = self.mount_z_m + z_rot

            if z_base < self.min_z_base_m:
                rejected_floor += 1
                continue
            if z_base > self.max_z_base_m:
                rejected_ceiling += 1
                continue

            points_tof.append((x_tof, y_tof, z_tof))
            points_base.append((x_base, y_base, z_base))

            horiz_m = math.hypot(x_rot, y_rot)
            if horiz_m >= self.range_min_m and (math.isnan(col_min_horiz_m[col]) or horiz_m < col_min_horiz_m[col]):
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
