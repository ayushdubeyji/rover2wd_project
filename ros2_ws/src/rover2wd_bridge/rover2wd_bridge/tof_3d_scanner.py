from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import cv2
import imufusion
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree
from shapely.geometry import LineString
from shapely.ops import linemerge, unary_union
from skimage.measure import marching_cubes
from skimage.morphology import thin
from skimage.transform import probabilistic_hough_line
from sklearn.cluster import DBSCAN

TOF_FOV_DEG = 45.0
TOF_INVALID_MM = 3950.0
TOF_MIN_M = 0.06
TOF_MAX_M = 3.50
TOF_WALL_MAX_M = 1.80
GRAVITY_MPS2 = 9.80665


def build_ray_lut(dim: int = 8, fov_deg: float = TOF_FOV_DEG) -> np.ndarray:
    """Row-major planar optical-axis projection vectors (dim*dim, 3) in sensor frame (+X fwd Z_s, +Y left, +Z up)."""
    step = math.radians(fov_deg) / float(dim)
    half = 0.5 * (dim - 1)
    rays = np.empty((dim * dim, 3), dtype=np.float64)
    idx = 0
    for r in range(dim):
        tz = math.tan((half - r) * step)
        for c in range(dim):
            ty = math.tan((half - c) * step)
            rays[idx] = (1.0, ty, tz)
            idx += 1
    return rays


RAY_LUT_8X8 = build_ray_lut(8)
RAY_LUT_4X4 = build_ray_lut(4)
RAY_LUT_16X16 = build_ray_lut(16)
RAY_LUT_32X32 = build_ray_lut(32)


def euler_to_rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def _wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class PlanarPatch3D:
    centroid: np.ndarray
    normal: np.ndarray
    u_axis: np.ndarray
    v_axis: np.ndarray
    half_w: float
    half_h: float
    corners: np.ndarray
    rms_m: float
    inlier_count: int
    inlier_ratio: float
    kind: str
    confidence: float = 1.0
    hits: int = 1

    def to_compact_dict(self) -> dict[str, Any]:
        return {
            "c": [round(float(v), 3) for v in self.centroid],
            "n": [round(float(v), 3) for v in self.normal],
            "corners": [[round(float(v), 3) for v in pt] for pt in self.corners],
            "hw": round(float(self.half_w), 3),
            "hh": round(float(self.half_h), 3),
            "rms": round(float(self.rms_m), 4),
            "conf": round(float(self.confidence), 2),
            "kind": self.kind,
        }


def _make_basis(normal: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    ref = np.array([0.0, 0.0, 1.0], dtype=np.float64) if abs(normal[2]) < 0.85 else np.array([1.0, 0.0, 0.0], dtype=np.float64)
    u = np.cross(ref, normal)
    u = u / max(1e-9, float(np.linalg.norm(u)))
    v = np.cross(normal, u)
    v = v / max(1e-9, float(np.linalg.norm(v)))
    return u, v


def _patch_from_inliers(pts: np.ndarray, sensor_pos: np.ndarray, total_valid: int) -> PlanarPatch3D | None:
    if pts.shape[0] < 6:
        return None
    centroid = np.mean(pts, axis=0)
    centered = pts - centroid
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    normal = vh[2].astype(np.float64)
    n_norm = float(np.linalg.norm(normal))
    if n_norm < 1e-9:
        return None
    normal /= n_norm
    if float(np.dot(normal, sensor_pos - centroid)) < 0.0:
        normal = -normal
    residuals = centered @ normal
    rms = float(np.sqrt(np.mean(residuals * residuals)))
    if rms > 0.055:
        return None
    u, v = _make_basis(normal)
    s_proj = centered @ u
    t_proj = centered @ v
    s_lo, s_hi = float(np.percentile(s_proj, 5)), float(np.percentile(s_proj, 95))
    t_lo, t_hi = float(np.percentile(t_proj, 5)), float(np.percentile(t_proj, 95))
    hw = max(0.04, 0.5 * (s_hi - s_lo))
    hh = max(0.04, 0.5 * (t_hi - t_lo))
    center_adj = centroid + 0.5 * (s_lo + s_hi) * u + 0.5 * (t_lo + t_hi) * v
    corners = np.array(
        [
            center_adj - hw * u - hh * v,
            center_adj + hw * u - hh * v,
            center_adj + hw * u + hh * v,
            center_adj - hw * u + hh * v,
        ],
        dtype=np.float64,
    )
    nz = abs(float(normal[2]))
    kind = "wall" if nz < 0.35 else ("floor" if (normal[2] > 0.80 and center_adj[2] < 0.08) else "surface")
    inlier_ratio = float(pts.shape[0]) / max(1.0, float(total_valid))
    conf = min(1.0, max(0.15, inlier_ratio * (1.0 - rms / 0.06)))
    return PlanarPatch3D(
        centroid=center_adj,
        normal=normal,
        u_axis=u,
        v_axis=v,
        half_w=hw,
        half_h=hh,
        corners=corners,
        rms_m=rms,
        inlier_count=int(pts.shape[0]),
        inlier_ratio=inlier_ratio,
        kind=kind,
        confidence=conf,
        hits=1,
    )


def fit_planes_ransac_svd(
    pts_world: np.ndarray,
    sensor_pos: np.ndarray,
    max_planes: int = 2,
    n_trials: int = 48,
    inlier_thresh_m: float = 0.035,
    min_inliers: int = 10,
    rng: np.random.Generator | None = None,
) -> tuple[list[PlanarPatch3D], list[np.ndarray]]:
    """Sequential RANSAC + SVD plane segmentation kept for structural priors and compatibility."""
    n_total = int(pts_world.shape[0])
    if n_total < min_inliers:
        return [], []
    if rng is None:
        rng = np.random.default_rng(42)

    remaining_idx = np.arange(n_total, dtype=np.intp)
    patches: list[PlanarPatch3D] = []
    inlier_masks: list[np.ndarray] = []

    for _ in range(max_planes):
        rem_n = int(remaining_idx.size)
        if rem_n < min_inliers:
            break
        pts = pts_world[remaining_idx]
        idx_a = rng.integers(0, rem_n, size=n_trials)
        idx_b = (idx_a + rng.integers(1, max(2, rem_n // 2), size=n_trials)) % rem_n
        idx_c = (idx_b + rng.integers(1, max(2, rem_n // 2), size=n_trials)) % rem_n
        pa, pb, pc = pts[idx_a], pts[idx_b], pts[idx_c]
        normals = np.cross(pb - pa, pc - pa)
        norms = np.linalg.norm(normals, axis=1)
        good = norms > 1e-5
        if not np.any(good):
            break
        normals = normals[good] / norms[good, None]
        offsets = -np.sum(normals * pa[good], axis=1)
        inlier_bool = np.abs(normals @ pts.T + offsets[:, None]) <= inlier_thresh_m
        counts = np.sum(inlier_bool, axis=1)
        best_k = int(np.argmax(counts))
        if int(counts[best_k]) < min_inliers:
            break
        local_inliers = inlier_bool[best_k]
        patch = _patch_from_inliers(pts[local_inliers], sensor_pos, total_valid=n_total)
        if patch is None:
            break
        tight_local = np.abs((pts - patch.centroid) @ patch.normal) <= inlier_thresh_m
        if int(np.count_nonzero(tight_local)) >= min_inliers:
            patch2 = _patch_from_inliers(pts[tight_local], sensor_pos, total_valid=n_total)
            if patch2 is not None:
                patch = patch2
                local_inliers = tight_local
        global_mask = np.zeros(n_total, dtype=bool)
        global_mask[remaining_idx[local_inliers]] = True
        patches.append(patch)
        inlier_masks.append(global_mask)
        remaining_idx = remaining_idx[~local_inliers]
    return patches, inlier_masks


class ImuHostFusion:
    """State-of-the-art host IMU fusion via xioTechnologies imufusion (AHRS + bias + earth-accel ZUPT)."""

    def __init__(self, sample_rate_hz: float = 20.0) -> None:
        self._rate = float(sample_rate_hz)
        self._ahrs = imufusion.Ahrs()
        self._bias = imufusion.Bias()
        self.reset()

    def reset(self) -> None:
        self._ahrs = imufusion.Ahrs()
        self._ahrs.set_settings(
            imufusion.AhrsSettings(
                self._rate,
                imufusion.CONVENTION_NWU,
                0.55,
                2000.0,
                10.0,
                10.0,
                4.0,
            )
        )
        self._ahrs.set_sample_period(1.0 / max(5.0, self._rate))
        self._bias = imufusion.Bias()
        self._bias.set_settings(imufusion.BiasSettings(self._rate, 2.5, 1.0))
        self._initialized = False
        self.earth_accel_mps2 = np.zeros(3, dtype=np.float64)
        self.stationary_zupt = False
        self.accel_rejected = False
        self.gyro_bias_dps = np.zeros(3, dtype=np.float64)

    def step(
        self,
        dt_sec: float,
        roll_deg: float,
        pitch_deg: float,
        yaw_rad: float,
        gyro_xyz_radps: tuple[float, float, float] | None,
        accel_xyz_mps2: tuple[float, float, float] | None,
    ) -> np.ndarray:
        dt = max(0.005, min(0.25, float(dt_sec)))
        use_raw = False
        if gyro_xyz_radps is not None and accel_xyz_mps2 is not None:
            ac = np.asarray(accel_xyz_mps2, dtype=np.float32)
            a_norm = float(np.linalg.norm(ac))
            gy = np.asarray(gyro_xyz_radps, dtype=np.float32)
            is_s3_placeholder = (
                abs(float(gy[0])) < 1e-6
                and abs(float(gy[1])) < 1e-6
                and abs(float(ac[0])) < 1e-6
                and abs(float(ac[1])) < 1e-6
                and abs(float(ac[2]) - GRAVITY_MPS2) < 1e-3
            )
            if (not is_s3_placeholder) and 2.0 < a_norm < 30.0 and np.all(np.isfinite(ac)) and np.all(np.isfinite(gy)):
                use_raw = True
                if not self._initialized:
                    q_init = euler_to_rot(math.radians(roll_deg), math.radians(pitch_deg), yaw_rad)
                    tr = float(np.trace(q_init))
                    w = math.sqrt(max(1e-6, 1.0 + tr)) * 0.5
                    s = 0.25 / max(1e-6, w)
                    q_vec = np.array(
                        [
                            w,
                            (q_init[2, 1] - q_init[1, 2]) * s,
                            (q_init[0, 2] - q_init[2, 0]) * s,
                            (q_init[1, 0] - q_init[0, 1]) * s,
                        ],
                        dtype=np.float32,
                    )
                    self._ahrs.set_quaternion(q_vec / max(1e-6, float(np.linalg.norm(q_vec))))
                    self._ahrs.skip_startup()
                    self._initialized = True
                self._ahrs.set_sample_period(dt)
                gyro_dps = self._bias.update(np.degrees(gy).astype(np.float32))
                accel_g = (ac / GRAVITY_MPS2).astype(np.float32)
                self._ahrs.update_external_heading(gyro_dps, accel_g, math.degrees(yaw_rad))
                self.gyro_bias_dps = np.asarray(self._bias.get_offset(), dtype=np.float64)
                self.earth_accel_mps2 = np.asarray(self._ahrs.get_earth_acceleration(), dtype=np.float64) * GRAVITY_MPS2
                states = self._ahrs.get_internal_states()
                self.accel_rejected = bool(states.accelerometer_ignored)
                omega_norm = float(np.linalg.norm(gy))
                ea_norm = float(np.linalg.norm(self.earth_accel_mps2))
                self.stationary_zupt = (omega_norm < 0.08) and (ea_norm < 0.45)
                return imufusion.quaternion_to_matrix(self._ahrs.get_quaternion()).astype(np.float64)

        self.earth_accel_mps2.fill(0.0)
        self.accel_rejected = False
        if gyro_xyz_radps is not None:
            self.stationary_zupt = abs(float(gyro_xyz_radps[2])) < 0.08
        else:
            self.stationary_zupt = False
        return euler_to_rot(math.radians(roll_deg), math.radians(pitch_deg), float(yaw_rad))


class ParallaxKeyframeBuffer:
    """Multi-baseline parallax buffer using SciPy cKDTree + sklearn DBSCAN outlier culling."""

    def __init__(self, max_keyframes: int = 28) -> None:
        self.max_keyframes = int(max_keyframes)
        self._frames: list[tuple[np.ndarray, float, np.ndarray]] = []
        self._frame_counter = 0
        self._last_kf_frame = -999

    def reset(self) -> None:
        self._frames.clear()
        self._frame_counter = 0
        self._last_kf_frame = -999

    def filter_and_weight(
        self,
        pts_world: np.ndarray,
        sensor_pos: np.ndarray,
        yaw_rad: float,
    ) -> tuple[np.ndarray, np.ndarray]:
        self._frame_counter += 1
        n_pts = int(pts_world.shape[0])
        if n_pts == 0:
            return np.ones(0, dtype=bool), np.ones(0, dtype=np.float64)

        keep = np.ones(n_pts, dtype=bool)
        parallax_hits = np.zeros(n_pts, dtype=np.int32)

        distinct_pts: list[np.ndarray] = []
        for kf_pos, kf_yaw, kf_pts in self._frames:
            baseline_m = float(np.linalg.norm(sensor_pos[:2] - kf_pos[:2]))
            dyaw = abs(_wrap_pi(yaw_rad - kf_yaw))
            if baseline_m >= 0.035 or dyaw >= 0.07:
                distinct_pts.append(kf_pts)
                tree = cKDTree(kf_pts)
                dists, _ = tree.query(pts_world, distance_upper_bound=0.095)
                parallax_hits += (dists <= 0.095).astype(np.int32)

        if n_pts >= 4:
            if distinct_pts:
                ref_cloud = np.vstack([pts_world] + distinct_pts[-4:])
                labels = DBSCAN(eps=0.145, min_samples=3).fit_predict(ref_cloud)
                keep = labels[:n_pts] >= 0
            else:
                labels = DBSCAN(eps=0.16, min_samples=2).fit_predict(pts_world)
                keep = labels >= 0

        if not np.any(keep):
            keep[:] = True

        pts_clean = pts_world[keep]
        should_add = len(self._frames) < 3 and (self._frame_counter - self._last_kf_frame) >= 4
        if not should_add and self._frames:
            last_pos, last_yaw, _ = self._frames[-1]
            if float(np.linalg.norm(sensor_pos - last_pos)) >= 0.035 or abs(_wrap_pi(yaw_rad - last_yaw)) >= 0.087:
                should_add = True
        elif not self._frames:
            should_add = True

        if should_add and pts_clean.shape[0] >= 4:
            self._frames.append((sensor_pos.copy(), float(yaw_rad), pts_clean.copy()))
            self._last_kf_frame = self._frame_counter
            if len(self._frames) > self.max_keyframes:
                self._frames.pop(0)

        weights = np.clip(0.55 + 0.45 * np.minimum(parallax_hits[keep], 3), 0.55, 1.90)
        return keep, weights


class TsdfVoxelMap3D:
    """Ray-carved 3D Truncated Signed Distance Field + Marching-Cubes surface reconstruction."""

    def __init__(
        self,
        voxel_m: float = 0.050,
        xy_span_m: float = 8.8,
        z_min_m: float = -0.06,
        z_max_m: float = 0.78,
        trunc_m: float = 0.14,
    ) -> None:
        self.voxel_m = float(voxel_m)
        self.nx = int(round(xy_span_m / self.voxel_m))
        self.ny = int(round(xy_span_m / self.voxel_m))
        self.nz = int(round((z_max_m - z_min_m) / self.voxel_m))
        self.ox = -0.5 * self.nx * self.voxel_m
        self.oy = -0.5 * self.ny * self.voxel_m
        self.oz = float(z_min_m)
        self.trunc_m = float(trunc_m)
        self._wsum = np.zeros((self.nz, self.ny, self.nx), dtype=np.float32)
        self._w = np.zeros((self.nz, self.ny, self.nx), dtype=np.float32)
        self._dirty = False
        self._cached_mesh: dict[str, Any] = {"v": [], "i": []}

    def reset(self) -> None:
        self._wsum.fill(0.0)
        self._w.fill(0.0)
        self._dirty = False
        self._cached_mesh = {"v": [], "i": []}

    def integrate_rays(
        self,
        origin_xyz: np.ndarray,
        ray_dirs_world: np.ndarray,
        dists_m: np.ndarray,
        is_hit: np.ndarray,
        point_weights: np.ndarray,
    ) -> None:
        if ray_dirs_world.shape[0] == 0:
            return
        step = self.voxel_m * 0.90
        inv_v = 1.0 / self.voxel_m
        max_clear_m = 1.80

        for idx in range(ray_dirs_world.shape[0]):
            d_meas = float(dists_m[idx])
            hit = bool(is_hit[idx])
            raw_ray = ray_dirs_world[idx]
            r_norm = float(np.linalg.norm(raw_ray))
            if r_norm < 1e-6:
                continue
            ray = raw_ray / r_norm
            d_ray = d_meas * r_norm
            w_pt = float(point_weights[idx]) if idx < len(point_weights) else 1.0

            d_end = min(TOF_WALL_MAX_M + self.trunc_m, d_ray + self.trunc_m) if hit else max_clear_m
            if d_end <= 0.14:
                continue
            ts = np.arange(0.14, d_end, step, dtype=np.float64)
            if ts.size == 0:
                continue
            pts = origin_xyz[None, :] + ts[:, None] * ray[None, :]
            gx = np.floor((pts[:, 0] - self.ox) * inv_v).astype(np.intp)
            gy = np.floor((pts[:, 1] - self.oy) * inv_v).astype(np.intp)
            gz = np.floor((pts[:, 2] - self.oz) * inv_v).astype(np.intp)
            inb = (gx >= 0) & (gx < self.nx) & (gy >= 0) & (gy < self.ny) & (gz >= 0) & (gz < self.nz)
            if not np.any(inb):
                continue

            ts = ts[inb]
            gx, gy, gz = gx[inb], gy[inb], gz[inb]
            if hit:
                sdf = np.clip((d_ray - ts) / self.trunc_m, -1.0, 1.0).astype(np.float32)
                near = ts >= (d_ray - self.trunc_m)
                range_conf = 1.0 / (0.45 + 0.35 * d_ray * d_ray)
                dw = np.where(near, w_pt * range_conf, 0.22).astype(np.float32)
            else:
                sdf = np.ones(ts.shape[0], dtype=np.float32)
                dw = np.full(ts.shape[0], 0.16, dtype=np.float32)

            np.add.at(self._wsum, (gz, gy, gx), sdf * dw)
            np.add.at(self._w, (gz, gy, gx), dw)
        self._dirty = True

    def wall_projection_with_heights(self, z_lo_m: float = 0.08, z_hi_m: float = 0.45) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Return (wall_score_2d [ny, nx], z_low_2d, z_high_2d) in XY plane."""
        k0 = max(0, int(math.floor((z_lo_m - self.oz) / self.voxel_m)))
        k1 = min(self.nz, int(math.ceil((z_hi_m - self.oz) / self.voxel_m)))
        if k1 <= k0:
            z0 = np.zeros((self.ny, self.nx), dtype=np.float32)
            return z0, z0, z0
        w_sub = self._w[k0:k1]
        obs = w_sub >= 0.90
        tsdf_sub = np.divide(self._wsum[k0:k1], np.maximum(w_sub, 1e-6))
        surf = obs & (tsdf_sub <= 0.25) & (tsdf_sub >= -0.45)
        score_2d = np.sum(np.where(surf, np.minimum(w_sub, 3.0), 0.0), axis=0)
        zs = (np.arange(k0, k1, dtype=np.float32) * self.voxel_m + self.oz)[:, None, None]
        z_masked_lo = np.where(surf, zs, 9.9)
        z_masked_hi = np.where(surf, zs + self.voxel_m, -9.9)
        z_lo_2d = np.min(z_masked_lo, axis=0)
        z_hi_2d = np.max(z_masked_hi, axis=0)
        return score_2d, z_lo_2d, z_hi_2d

    def extract_surface_mesh(self, min_weight: float = 0.75, max_tris: int = 1100) -> dict[str, Any]:
        if not self._dirty:
            return self._cached_mesh
        self._dirty = False

        obs = self._w >= min_weight
        if int(np.count_nonzero(obs)) < 16:
            self._cached_mesh = {"v": [], "i": []}
            return self._cached_mesh

        zs, ys, xs = np.nonzero(obs)
        z0, z1 = max(0, int(zs.min()) - 1), min(self.nz, int(zs.max()) + 2)
        y0, y1 = max(0, int(ys.min()) - 1), min(self.ny, int(ys.max()) + 2)
        x0, x1 = max(0, int(xs.min()) - 1), min(self.nx, int(xs.max()) + 2)
        if (z1 - z0) < 2 or (y1 - y0) < 2 or (x1 - x0) < 2:
            self._cached_mesh = {"v": [], "i": []}
            return self._cached_mesh

        w_sub = self._w[z0:z1, y0:y1, x0:x1]
        mask_sub = w_sub >= min_weight
        tsdf_sub = np.where(w_sub > 1e-4, self._wsum[z0:z1, y0:y1, x0:x1] / np.maximum(w_sub, 1e-4), 1.0).astype(np.float32)
        smooth = ndimage.gaussian_filter(tsdf_sub, sigma=0.55)
        vals = smooth[mask_sub]
        if vals.size == 0 or float(vals.min()) >= 0.0 or float(vals.max()) <= 0.0:
            self._cached_mesh = {"v": [], "i": []}
            return self._cached_mesh

        try:
            verts_zyx, faces, _, _ = marching_cubes(
                smooth,
                level=0.0,
                spacing=(self.voxel_m, self.voxel_m, self.voxel_m),
                allow_degenerate=False,
                mask=mask_sub,
            )
        except Exception:
            self._cached_mesh = {"v": [], "i": []}
            return self._cached_mesh

        if faces.shape[0] == 0:
            self._cached_mesh = {"v": [], "i": []}
            return self._cached_mesh

        verts_xyz = np.empty_like(verts_zyx)
        verts_xyz[:, 0] = self.ox + x0 * self.voxel_m + verts_zyx[:, 2]
        verts_xyz[:, 1] = self.oy + y0 * self.voxel_m + verts_zyx[:, 1]
        verts_xyz[:, 2] = self.oz + z0 * self.voxel_m + verts_zyx[:, 0]

        if faces.shape[0] > max_tris:
            stride = int(math.ceil(faces.shape[0] / float(max_tris)))
            faces = faces[::stride]
            used, inv = np.unique(faces.reshape(-1), return_inverse=True)
            verts_xyz = verts_xyz[used]
            faces = inv.reshape(-1, 3)

        self._cached_mesh = {
            "v": [round(float(val), 3) for val in verts_xyz.reshape(-1)],
            "i": [int(idx) for idx in faces.reshape(-1)],
        }
        return self._cached_mesh


def extract_architectural_walls(
    tsdf: TsdfVoxelMap3D,
    occ_grid: dict[str, Any] | None = None,
) -> list[dict[str, Any]]:
    """Extract clean 2D wall polylines + measured 3D height using scikit-image Hough + OpenCV + Shapely."""
    score_2d, z_lo_2d, z_hi_2d = tsdf.wall_projection_with_heights()
    wall_bin = (score_2d >= 1.50).astype(np.uint8)

    if occ_grid and occ_grid.get("data"):
        gw = int(occ_grid["width"])
        gh = int(occ_grid["height"])
        gres = float(occ_grid["resolution"])
        gox = float(occ_grid["origin"]["x"])
        goy = float(occ_grid["origin"]["y"])
        arr = np.asarray(occ_grid["data"], dtype=np.int16).reshape(gh, gw)
        oy_occ, ox_occ = np.nonzero(arr >= 78)
        if ox_occ.size > 0:
            wx = gox + (ox_occ + 0.5) * gres
            wy = goy + (oy_occ + 0.5) * gres
            gx = np.floor((wx - tsdf.ox) / tsdf.voxel_m).astype(np.intp)
            gy = np.floor((wy - tsdf.oy) / tsdf.voxel_m).astype(np.intp)
            ok = (gx >= 0) & (gx < tsdf.nx) & (gy >= 0) & (gy < tsdf.ny)
            occ_on_tsdf = np.zeros_like(wall_bin)
            occ_on_tsdf[gy[ok], gx[ok]] = 1
            wall_bin = np.where((wall_bin > 0) | ((occ_on_tsdf > 0) & (score_2d >= 1.05)), 1, 0).astype(np.uint8)

    if int(np.count_nonzero(wall_bin)) < 6:
        return []

    edges = thin(wall_bin > 0)
    raw_lines = probabilistic_hough_line(
        edges,
        threshold=4,
        line_length=4,
        line_gap=1,
    )
    if not raw_lines:
        return []

    k_mid0 = max(0, int(math.floor((0.14 - tsdf.oz) / tsdf.voxel_m)))
    k_mid1 = min(tsdf.nz, int(math.ceil((0.36 - tsdf.oz) / tsdf.voxel_m)))
    w_mid = np.sum(tsdf._w[k_mid0:k_mid1], axis=0)
    tsdf_mid = np.divide(np.sum(tsdf._wsum[k_mid0:k_mid1], axis=0), np.maximum(w_mid, 1e-6))
    carved_air_2d = (w_mid >= 1.5) & (tsdf_mid > 0.42) & (score_2d < 0.7)

    def _seg_support_frac(p0: np.ndarray, p1: np.ndarray) -> float:
        seg_l = float(np.linalg.norm(p1 - p0))
        ns = max(5, int(math.ceil(seg_l / tsdf.voxel_m)))
        ts = np.linspace(0.0, 1.0, ns)[:, None]
        pts_l = p0[None, :] * (1.0 - ts) + p1[None, :] * ts
        gxs = np.clip(np.floor((pts_l[:, 0] - tsdf.ox) / tsdf.voxel_m).astype(np.intp), 0, tsdf.nx - 1)
        gys = np.clip(np.floor((pts_l[:, 1] - tsdf.oy) / tsdf.voxel_m).astype(np.intp), 0, tsdf.ny - 1)
        if float(np.mean(carved_air_2d[gys, gxs])) > 0.25:
            return 0.0
        return float(np.mean(score_2d[gys, gxs] >= 0.85))

    raw_segs: list[tuple[np.ndarray, np.ndarray, float]] = []
    for (x0c, y0c), (x1c, y1c) in raw_lines:
        p0 = np.array([tsdf.ox + (x0c + 0.5) * tsdf.voxel_m, tsdf.oy + (y0c + 0.5) * tsdf.voxel_m], dtype=np.float64)
        p1 = np.array([tsdf.ox + (x1c + 0.5) * tsdf.voxel_m, tsdf.oy + (y1c + 0.5) * tsdf.voxel_m], dtype=np.float64)
        length = float(np.linalg.norm(p1 - p0))
        if length >= 0.18 and _seg_support_frac(p0, p1) >= 0.65:
            raw_segs.append((p0, p1, length))

    if not raw_segs:
        return []

    # Soft Manhattan orientation snapping (align walls within +/- 7 deg of dominant room axes)
    ang_bins = np.zeros(90, dtype=np.float64)
    for p0, p1, length in raw_segs:
        ang = math.degrees(math.atan2(p1[1] - p0[1], p1[0] - p0[0])) % 90.0
        ang_bins[int(ang) % 90] += length
    dom_deg = float(np.argmax(ang_bins))

    snapped: list[tuple[np.ndarray, np.ndarray, float, float]] = []
    for p0, p1, length in raw_segs:
        vec = p1 - p0
        ang_deg = math.degrees(math.atan2(vec[1], vec[0]))
        diff90 = ((ang_deg - dom_deg + 45.0) % 90.0) - 45.0
        if abs(diff90) <= 7.0:
            mid = 0.5 * (p0 + p1)
            snap_rad = math.radians(ang_deg - diff90)
            dir_v = np.array([math.cos(snap_rad), math.sin(snap_rad)], dtype=np.float64)
            p0 = mid - 0.5 * length * dir_v
            p1 = mid + 0.5 * length * dir_v
        ang_rad = math.atan2(p1[1] - p0[1], p1[0] - p0[0]) % math.pi
        snapped.append((p0, p1, ang_rad, length))

    # Merge collinear overlapping/adjacent wall segments into unified architectural walls
    snapped.sort(key=lambda s: -s[3])
    clusters: list[list[tuple[np.ndarray, np.ndarray, float, float]]] = []
    for seg in snapped:
        p0, p1, ang_r, _ = seg
        mid = 0.5 * (p0 + p1)
        placed = False
        for cl in clusters:
            c0, c1, c_ang, _ = cl[0]
            d_ang = abs(((ang_r - c_ang + math.pi * 0.5) % math.pi) - math.pi * 0.5)
            if d_ang > math.radians(9.0):
                continue
            axis = np.array([math.cos(c_ang), math.sin(c_ang)], dtype=np.float64)
            perp = np.array([-axis[1], axis[0]], dtype=np.float64)
            c_pts = np.vstack([np.vstack((a, b)) for a, b, _, _ in cl])
            c_mean = np.mean(c_pts, axis=0)
            if abs(float(np.dot(mid - c_mean, perp))) > 0.14:
                continue
            t_c = c_pts @ axis
            t_seg0 = float(np.dot(p0, axis))
            t_seg1 = float(np.dot(p1, axis))
            lo_s, hi_s = min(t_seg0, t_seg1), max(t_seg0, t_seg1)
            lo_c, hi_c = float(np.min(t_c)), float(np.max(t_c))
            if hi_s < lo_c - 0.25 or lo_s > hi_c + 0.25:
                continue
            cl.append(seg)
            placed = True
            break
        if not placed:
            clusters.append([seg])

    final_pairs: list[tuple[np.ndarray, np.ndarray]] = []
    for cl in clusters:
        pts_all = np.vstack([np.vstack((a, b)) for a, b, _, _ in cl])
        mean_p = np.mean(pts_all, axis=0)
        _, _, vh = np.linalg.svd(pts_all - mean_p, full_matrices=False)
        axis = vh[0]
        perp = vh[1]
        # Shift center slightly using score-weighted mean perpendicular offset
        t_vals = (pts_all - mean_p) @ axis
        q0 = mean_p + float(np.min(t_vals)) * axis
        q1 = mean_p + float(np.max(t_vals)) * axis
        # Snap near-orthogonal perpendicular drift cleanly
        if _seg_support_frac(q0, q1) >= 0.60 and float(np.linalg.norm(q1 - q0)) >= 0.18:
            final_pairs.append((q0, q1))

    # Shapely deduplication: suppress short duplicates subsumed inside a longer buffered wall
    final_pairs.sort(key=lambda ab: -float(np.linalg.norm(ab[1] - ab[0])))
    kept_polys: list[Any] = []
    walls_out: list[dict[str, Any]] = []
    for q0, q1 in final_pairs:
        ls = LineString([(float(q0[0]), float(q0[1])), (float(q1[0]), float(q1[1]))])
        if any(kp.contains(ls) or (kp.intersection(ls).length / max(1e-6, ls.length) > 0.72) for kp in kept_polys):
            continue
        kept_polys.append(ls.buffer(0.11, cap_style=2))
        seg_len = float(np.linalg.norm(q1 - q0))
        n_samples = max(4, int(math.ceil(seg_len / tsdf.voxel_m)))
        ts = np.linspace(0.0, 1.0, n_samples)[:, None]
        pts_line = q0[None, :] * (1.0 - ts) + q1[None, :] * ts
        gx = np.clip(np.floor((pts_line[:, 0] - tsdf.ox) / tsdf.voxel_m).astype(np.intp), 0, tsdf.nx - 1)
        gy = np.clip(np.floor((pts_line[:, 1] - tsdf.oy) / tsdf.voxel_m).astype(np.intp), 0, tsdf.ny - 1)
        scores = score_2d[gy, gx]
        valid_col = scores >= 0.4
        z_lo = max(0.0, float(np.min(z_lo_2d[gy[valid_col], gx[valid_col]]))) if np.any(valid_col) else 0.0
        z_hi = min(0.75, max(0.24, float(np.max(z_hi_2d[gy[valid_col], gx[valid_col]])))) if np.any(valid_col) else 0.32
        if z_lo > 0.14:
            z_lo = 0.0
        conf = min(1.0, float(np.mean(scores)) / 2.5) if scores.size > 0 else 0.5
        walls_out.append(
            {
                "x0": round(float(q0[0]), 3),
                "y0": round(float(q0[1]), 3),
                "x1": round(float(q1[0]), 3),
                "y1": round(float(q1[1]), 3),
                "z0": round(z_lo, 3),
                "z1": round(z_hi, 3),
                "conf": round(conf, 2),
            }
        )
        if len(walls_out) >= 36:
            break
    return walls_out


class SurfelMap3D:
    """Clean architectural & TSDF world map wrapper with GLB/PLY mesh export."""

    def __init__(self, max_surfels: int = 450) -> None:
        self.max_surfels = int(max_surfels)
        self.surfels: list[PlanarPatch3D] = []
        self._export_walls: list[dict[str, Any]] = []
        self._export_mesh_data: dict[str, Any] = {"v": [], "i": []}

    def reset(self) -> None:
        self.surfels.clear()
        self._export_walls.clear()
        self._export_mesh_data = {"v": [], "i": []}

    def update_exports(self, walls_3d: list[dict[str, Any]], tsdf_mesh: dict[str, Any]) -> None:
        self._export_walls = list(walls_3d)
        self._export_mesh_data = tsdf_mesh

    def fuse_patch(self, patch: PlanarPatch3D) -> None:
        if patch.kind == "floor":
            return
        for existing in self.surfels:
            if existing.kind != patch.kind or float(np.dot(existing.normal, patch.normal)) < 0.94:
                continue
            if abs(float(np.dot(patch.centroid - existing.centroid, existing.normal))) > 0.055:
                continue
            delta = patch.centroid - existing.centroid
            if abs(float(np.dot(delta, existing.u_axis))) > (existing.half_w + patch.half_w + 0.12):
                continue
            if abs(float(np.dot(delta, existing.v_axis))) > (existing.half_h + patch.half_h + 0.12):
                continue
            w_old = float(existing.hits) * existing.confidence
            w_tot = max(1e-6, w_old + patch.confidence)
            n_merged = (existing.normal * w_old + patch.normal * patch.confidence) / w_tot
            n_merged /= max(1e-9, float(np.linalg.norm(n_merged)))
            u_m, v_m = _make_basis(n_merged)
            c_raw = (existing.centroid * w_old + patch.centroid * patch.confidence) / w_tot
            rel = np.vstack((existing.corners, patch.corners)) - c_raw
            s_vals, t_vals = rel @ u_m, rel @ v_m
            s_lo, s_hi = float(np.min(s_vals)), float(np.max(s_vals))
            t_lo, t_hi = float(np.min(t_vals)), float(np.max(t_vals))
            hw = min(0.85, max(0.05, 0.5 * (s_hi - s_lo)))
            hh = min(0.55, max(0.05, 0.5 * (t_hi - t_lo)))
            c_adj = c_raw + 0.5 * (s_lo + s_hi) * u_m + 0.5 * (t_lo + t_hi) * v_m
            existing.centroid, existing.normal, existing.u_axis, existing.v_axis = c_adj, n_merged, u_m, v_m
            existing.half_w, existing.half_h = hw, hh
            existing.corners = np.array(
                [
                    c_adj - hw * u_m - hh * v_m,
                    c_adj + hw * u_m - hh * v_m,
                    c_adj + hw * u_m + hh * v_m,
                    c_adj - hw * u_m + hh * v_m,
                ],
                dtype=np.float64,
            )
            existing.hits += 1
            existing.confidence = min(1.0, existing.confidence + 0.08)
            return

        if len(self.surfels) >= self.max_surfels:
            worst_idx = min(range(len(self.surfels)), key=lambda i: (self.surfels[i].hits, self.surfels[i].confidence))
            self.surfels[worst_idx] = patch
        else:
            self.surfels.append(patch)

    def snapshot_compact(self, limit: int = 120) -> list[dict[str, Any]]:
        ordered = sorted(self.surfels, key=lambda s: (s.hits, s.confidence), reverse=True)
        return [s.to_compact_dict() for s in ordered[:limit]]

    def export_mesh(self, out_path: Path, fmt: str = "glb") -> Path:
        import trimesh

        meshes: list[trimesh.Trimesh] = []
        for w in self._export_walls:
            dx = float(w["x1"]) - float(w["x0"])
            dy = float(w["y1"]) - float(w["y0"])
            seg_len = math.hypot(dx, dy)
            h = max(0.15, float(w.get("z1", 0.32)) - float(w.get("z0", 0.0)))
            if seg_len < 0.05:
                continue
            box = trimesh.creation.box(extents=[seg_len, 0.045, h])
            ang = math.atan2(dy, dx)
            tf = np.eye(4)
            tf[0, 0], tf[0, 1] = math.cos(ang), -math.sin(ang)
            tf[1, 0], tf[1, 1] = math.sin(ang), math.cos(ang)
            tf[0, 3] = 0.5 * (float(w["x0"]) + float(w["x1"]))
            tf[1, 3] = 0.5 * (float(w["y0"]) + float(w["y1"]))
            tf[2, 3] = float(w.get("z0", 0.0)) + 0.5 * h
            box.apply_transform(tf)
            box.visual.vertex_colors = [34, 211, 238, 220]
            meshes.append(box)

        tsdf_v = self._export_mesh_data.get("v", [])
        tsdf_i = self._export_mesh_data.get("i", [])
        if tsdf_v and tsdf_i:
            va = np.asarray(tsdf_v, dtype=np.float64).reshape(-1, 3)
            fa = np.asarray(tsdf_i, dtype=np.int64).reshape(-1, 3)
            m_tsdf = trimesh.Trimesh(vertices=va, faces=fa, process=False)
            m_tsdf.visual.vertex_colors = [56, 189, 248, 200]
            meshes.append(m_tsdf)

        out_path.parent.mkdir(parents=True, exist_ok=True)
        if meshes:
            combined = trimesh.util.concatenate(meshes)
        else:
            combined = trimesh.creation.box(extents=[0.1, 0.1, 0.02])
        combined.export(str(out_path), file_type=fmt)
        return out_path


class Tof3DScanner:
    """State-of-the-art IMU + Parallax Keyframe + Ray-Carved TSDF + Architectural 2D/3D Wall Engine."""

    def __init__(
        self,
        tof_offset_xyz: tuple[float, float, float] = (0.050, 0.0, 0.155),
        tof_yaw_deg: float = 0.0,
        max_surfels: int = 320,
    ) -> None:
        self.tof_offset = np.asarray(tof_offset_xyz, dtype=np.float64)
        self.tof_yaw_deg = float(tof_yaw_deg)
        self.imu_fusion = ImuHostFusion(sample_rate_hz=20.0)
        self.parallax = ParallaxKeyframeBuffer(max_keyframes=28)
        self.tsdf = TsdfVoxelMap3D(voxel_m=0.050, xy_span_m=8.8)
        self.surfel_map = SurfelMap3D(max_surfels=max_surfels)
        self._ema_grid: np.ndarray | None = None
        self._stationary_ring: deque[np.ndarray] = deque(maxlen=3)
        self._rng = np.random.default_rng(1337)
        self.latest_live_planes: list[PlanarPatch3D] = []
        self.latest_walls_3d: list[dict[str, Any]] = []
        self.latest_tsdf_mesh: dict[str, Any] = {"v": [], "i": []}
        self.latest_parallax_pts: list[list[float]] = []
        self.latest_depth_32x32_m: np.ndarray | None = None
        self.latest_depth_16x16_mm: list[int] = []
        self.frame_count: int = 0

    def reset(self) -> None:
        self.imu_fusion.reset()
        self.parallax.reset()
        self.tsdf.reset()
        self.surfel_map.reset()
        self._ema_grid = None
        self._stationary_ring.clear()
        self.latest_live_planes.clear()
        self.latest_walls_3d.clear()
        self.latest_tsdf_mesh = {"v": [], "i": []}
        self.latest_parallax_pts.clear()
        self.latest_depth_32x32_m = None
        self.latest_depth_16x16_mm = []
        self.frame_count = 0

    def _filter_depth_grid(
        self,
        tof_mm: Sequence[float],
        dim: int,
        stationary: bool,
    ) -> tuple[np.ndarray, np.ndarray]:
        raw_m = np.asarray(tof_mm[: dim * dim], dtype=np.float32).reshape(dim, dim) * 0.001
        valid = np.isfinite(raw_m) & (raw_m >= TOF_MIN_M) & (raw_m <= TOF_MAX_M) & (raw_m < TOF_INVALID_MM * 0.001)
        if not np.any(valid):
            return raw_m, valid

        fill_val = float(np.median(raw_m[valid]))
        filled = np.where(valid, raw_m, fill_val).astype(np.float32)

        if stationary:
            if len(self._stationary_ring) > 0 and self._stationary_ring[-1].shape != (dim, dim):
                self._stationary_ring.clear()
            self._stationary_ring.append(filled)
            if len(self._stationary_ring) >= 2:
                filled = np.median(np.stack(list(self._stationary_ring), axis=0), axis=0).astype(np.float32)
        else:
            self._stationary_ring.clear()

        if self._ema_grid is None or self._ema_grid.shape != (dim, dim):
            self._ema_grid = filled.copy()
        else:
            alpha = 0.22 if stationary else 0.48
            jump = np.abs(filled - self._ema_grid) > 0.24
            eff_alpha = np.where(jump, 0.78, alpha).astype(np.float32)
            self._ema_grid = np.where(valid, (1.0 - eff_alpha) * self._ema_grid + eff_alpha * filled, self._ema_grid)

        bilat = cv2.bilateralFilter(self._ema_grid.astype(np.float32), d=3, sigmaColor=0.09, sigmaSpace=1.3)
        return bilat, valid

    def upsample_depth_32x32(
        self,
        filtered_grid_m: np.ndarray,
        valid_mask: np.ndarray,
        planes_sensor: list[PlanarPatch3D],
    ) -> np.ndarray:
        up_raw = cv2.resize(filtered_grid_m.astype(np.float32), (32, 32), interpolation=cv2.INTER_CUBIC)
        up_valid = cv2.resize(valid_mask.astype(np.float32), (32, 32), interpolation=cv2.INTER_LINEAR) >= 0.45
        up_smooth = cv2.bilateralFilter(up_raw, d=5, sigmaColor=0.08, sigmaSpace=2.2)

        if planes_sensor:
            rays = RAY_LUT_32X32
            flat_d = up_smooth.reshape(-1).astype(np.float64)
            flat_v = up_valid.reshape(-1)
            for pl in planes_sensor:
                if pl.rms_m > 0.032:
                    continue
                denom = rays @ pl.normal
                numer = float(np.dot(pl.centroid, pl.normal))
                ok_ray = flat_v & (np.abs(denom) > 0.15)
                if not np.any(ok_ray):
                    continue
                t_hit = np.zeros_like(flat_d)
                t_hit[ok_ray] = numer / denom[ok_ray]
                in_plane = ok_ray & (t_hit >= TOF_MIN_M) & (t_hit <= TOF_MAX_M) & (np.abs(t_hit - flat_d) <= 0.055)
                if np.any(in_plane):
                    flat_d[in_plane] = 0.65 * t_hit[in_plane] + 0.35 * flat_d[in_plane]
            up_smooth = flat_d.reshape(32, 32).astype(np.float32)

        return np.where(up_valid, np.clip(up_smooth, TOF_MIN_M, TOF_MAX_M), 0.0).astype(np.float32)

    def process_frame(
        self,
        tof_mm: Sequence[float],
        tof_resolution: int,
        pose_x_m: float,
        pose_y_m: float,
        pose_yaw_rad: float,
        roll_deg: float = 0.0,
        pitch_deg: float = 0.0,
        tof_pitch_deg: float = 0.0,
        linear_vel_mps: float = 0.0,
        angular_vel_radps: float = 0.0,
        fuse_into_map: bool = True,
        gyro_xyz_radps: tuple[float, float, float] | None = None,
        accel_xyz_mps2: tuple[float, float, float] | None = None,
        dt_sec: float = 0.05,
        occ_grid: dict[str, Any] | None = None,
        extract_surfaces: bool = True,
        force_extract: bool = False,
    ) -> dict[str, Any]:
        dim = 4 if int(tof_resolution) == 16 else 8
        if len(tof_mm) < dim * dim:
            return {"live_planes": [], "wall_segments": [], "walls_3d": [], "depth_16x16_mm": []}

        r_world_base = self.imu_fusion.step(
            dt_sec=dt_sec,
            roll_deg=roll_deg,
            pitch_deg=pitch_deg,
            yaw_rad=pose_yaw_rad,
            gyro_xyz_radps=gyro_xyz_radps,
            accel_xyz_mps2=accel_xyz_mps2,
        )
        stationary = self.imu_fusion.stationary_zupt or (abs(linear_vel_mps) < 0.025 and abs(angular_vel_radps) < 0.15)

        filtered_m, valid_mask = self._filter_depth_grid(tof_mm, dim, stationary=stationary)
        self.frame_count += 1

        rays_lut = RAY_LUT_4X4 if dim == 4 else RAY_LUT_8X8
        raw_m = np.asarray(tof_mm[: dim * dim], dtype=np.float64).reshape(-1) * 0.001
        valid_flat = valid_mask.reshape(-1)
        open_flat = (~valid_flat) & (raw_m >= TOF_INVALID_MM * 0.001)
        valid_idx = np.flatnonzero(valid_flat)

        yaw_tof_rad = math.radians(self.tof_yaw_deg)
        cy_t, sy_t = math.cos(yaw_tof_rad), math.sin(yaw_tof_rad)
        offset_local = np.array(
            [
                self.tof_offset[0] * cy_t - self.tof_offset[1] * sy_t,
                self.tof_offset[0] * sy_t + self.tof_offset[1] * cy_t,
                self.tof_offset[2],
            ],
            dtype=np.float64,
        )
        r_tof_mount = euler_to_rot(0.0, math.radians(float(tof_pitch_deg)), yaw_tof_rad)
        r_world_tof = r_world_base @ r_tof_mount
        t_world_tof = np.array([float(pose_x_m), float(pose_y_m), 0.0], dtype=np.float64) + (r_world_base @ offset_local)
        rays_world_all = rays_lut @ r_world_tof.T

        if valid_idx.size < 4:
            self.latest_live_planes = []
            if fuse_into_map and np.any(open_flat):
                open_idx = np.flatnonzero(open_flat)
                self.tsdf.integrate_rays(
                    t_world_tof,
                    rays_world_all[open_idx],
                    np.zeros(open_idx.size, dtype=np.float64),
                    np.zeros(open_idx.size, dtype=bool),
                    np.ones(open_idx.size, dtype=np.float64),
                )
            return {"live_planes": [], "wall_segments": [], "walls_3d": self.latest_walls_3d, "depth_16x16_mm": []}

        d_valid = filtered_m.reshape(-1)[valid_idx].astype(np.float64)
        pts_world = (rays_world_all[valid_idx] * d_valid[:, None]) + t_world_tof

        keep_mask, parallax_w = self.parallax.filter_and_weight(pts_world, t_world_tof, pose_yaw_rad)
        pts_clean = pts_world[keep_mask]
        clean_idx = valid_idx[keep_mask]
        d_clean = d_valid[keep_mask]

        high_blur = self.imu_fusion.accel_rejected or abs(angular_vel_radps) > 2.25
        motion_w = 0.35 if abs(angular_vel_radps) > 0.95 else 1.0
        if fuse_into_map and not high_blur:
            hit_mask = d_clean <= TOF_WALL_MAX_M
            far_open_idx = clean_idx[~hit_mask]
            near_hit_idx = clean_idx[hit_mask]
            near_hit_d = d_clean[hit_mask]
            near_hit_w = parallax_w[hit_mask] * motion_w
            open_idx = np.concatenate((np.flatnonzero(open_flat), far_open_idx)) if far_open_idx.size > 0 else np.flatnonzero(open_flat)
            if near_hit_idx.size > 0 and open_idx.size > 0:
                all_idx = np.concatenate((near_hit_idx, open_idx))
                all_d = np.concatenate((near_hit_d, np.zeros(open_idx.size, dtype=np.float64)))
                all_hit = np.concatenate((np.ones(near_hit_idx.size, dtype=bool), np.zeros(open_idx.size, dtype=bool)))
                all_w = np.concatenate((near_hit_w, np.ones(open_idx.size, dtype=np.float64)))
                self.tsdf.integrate_rays(t_world_tof, rays_world_all[all_idx], all_d, all_hit, all_w)
            elif near_hit_idx.size > 0:
                self.tsdf.integrate_rays(t_world_tof, rays_world_all[near_hit_idx], near_hit_d, np.ones(near_hit_idx.size, dtype=bool), near_hit_w)
            elif open_idx.size > 0:
                self.tsdf.integrate_rays(t_world_tof, rays_world_all[open_idx], np.zeros(open_idx.size, dtype=np.float64), np.zeros(open_idx.size, dtype=bool), np.ones(open_idx.size, dtype=np.float64))

        if not extract_surfaces:
            return {
                "live_planes": [],
                "wall_segments": [],
                "walls_3d": self.latest_walls_3d,
                "depth_16x16_mm": self.latest_depth_16x16_mm,
            }

        min_in = 5 if dim == 4 else 9
        patches_world, _ = fit_planes_ransac_svd(
            pts_clean,
            sensor_pos=t_world_tof,
            max_planes=2,
            n_trials=36,
            inlier_thresh_m=0.032,
            min_inliers=min_in,
            rng=self._rng,
        )

        r_tof_world = r_world_tof.T
        patches_sensor: list[PlanarPatch3D] = []
        for pw in patches_world:
            patches_sensor.append(
                PlanarPatch3D(
                    centroid=r_tof_world @ (pw.centroid - t_world_tof),
                    normal=r_tof_world @ pw.normal,
                    u_axis=r_tof_world @ pw.u_axis,
                    v_axis=r_tof_world @ pw.v_axis,
                    half_w=pw.half_w,
                    half_h=pw.half_h,
                    corners=(pw.corners - t_world_tof) @ r_tof_world.T,
                    rms_m=pw.rms_m,
                    inlier_count=pw.inlier_count,
                    inlier_ratio=pw.inlier_ratio,
                    kind=pw.kind,
                    confidence=pw.confidence,
                )
            )
            if fuse_into_map and not high_blur and abs(angular_vel_radps) <= 1.25:
                self.surfel_map.fuse_patch(pw)

        if force_extract or (fuse_into_map and (self.frame_count % 4 == 0 or not self.latest_walls_3d)):
            self.latest_walls_3d = extract_architectural_walls(self.tsdf, occ_grid=occ_grid)
            self.latest_tsdf_mesh = self.tsdf.extract_surface_mesh()
            self.surfel_map.update_exports(self.latest_walls_3d, self.latest_tsdf_mesh)

        non_floor = pts_clean[(pts_clean[:, 2] >= 0.05) & (pts_clean[:, 2] <= 0.65)]
        if non_floor.shape[0] > 0:
            step_pt = max(1, non_floor.shape[0] // 24)
            new_pts = [[round(float(p[0]), 3), round(float(p[1]), 3), round(float(p[2]), 3)] for p in non_floor[::step_pt]]
            self.latest_parallax_pts = (self.latest_parallax_pts + new_pts)[-360:]

        wall_segments = [
            (float(w["x0"]), float(w["y0"]), float(w["x1"]), float(w["y1"]))
            for w in self.latest_walls_3d
            if w.get("conf", 0.0) >= 0.45
        ]

        self.latest_live_planes = patches_world
        depth_32 = self.upsample_depth_32x32(filtered_m, valid_mask, patches_sensor)
        self.latest_depth_32x32_m = depth_32
        depth_16 = cv2.resize(depth_32, (16, 16), interpolation=cv2.INTER_AREA)
        self.latest_depth_16x16_mm = [int(round(v * 1000.0)) for v in depth_16.reshape(-1)]

        return {
            "live_planes": [p.to_compact_dict() for p in patches_world],
            "wall_segments": wall_segments,
            "walls_3d": self.latest_walls_3d,
            "depth_16x16_mm": self.latest_depth_16x16_mm,
        }

    def snapshot_scene_3d(self, max_surfels: int = 120) -> dict[str, Any]:
        return {
            "type": "scene_3d",
            "frame": self.frame_count,
            "tof_yaw_deg": round(self.tof_yaw_deg, 1),
            "walls_3d": list(self.latest_walls_3d),
            "tsdf_mesh": self.latest_tsdf_mesh,
            "parallax_pts": list(self.latest_parallax_pts),
            "imu_fusion": {
                "zupt": bool(self.imu_fusion.stationary_zupt),
                "accel_rej": bool(self.imu_fusion.accel_rejected),
                "earth_acc": [round(float(v), 2) for v in self.imu_fusion.earth_accel_mps2],
            },
            "live_planes": [p.to_compact_dict() for p in self.latest_live_planes],
            "surfels": self.surfel_map.snapshot_compact(limit=max_surfels),
            "surfel_count": len(self.surfel_map.surfels) + len(self.latest_walls_3d),
            "depth_16x16_mm": list(self.latest_depth_16x16_mm),
        }
