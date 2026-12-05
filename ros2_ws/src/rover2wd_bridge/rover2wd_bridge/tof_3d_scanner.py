from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import cv2
import numpy as np

TOF_FOV_DEG = 45.0
TOF_INVALID_MM = 3950.0
TOF_MIN_M = 0.06
TOF_MAX_M = 3.50


def build_ray_lut(dim: int = 8, fov_deg: float = TOF_FOV_DEG) -> np.ndarray:
    """Row-major unit rays (dim*dim, 3) in sensor frame (+X fwd, +Y left, +Z up)."""
    step = math.radians(fov_deg) / float(dim)
    half = 0.5 * (dim - 1)
    rays = np.empty((dim * dim, 3), dtype=np.float64)
    idx = 0
    for r in range(dim):
        tz = math.tan((half - r) * step)
        for c in range(dim):
            ty = math.tan((half - c) * step)
            inv = 1.0 / math.sqrt(1.0 + ty * ty + tz * tz)
            rays[idx] = (inv, ty * inv, tz * inv)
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


@dataclass
class PlanarPatch3D:
    centroid: np.ndarray  # (3,) world ROS meters
    normal: np.ndarray  # (3,) unit normal facing sensor
    u_axis: np.ndarray  # (3,) tangent U
    v_axis: np.ndarray  # (3,) tangent V
    half_w: float
    half_h: float
    corners: np.ndarray  # (4, 3) world ROS meters
    rms_m: float
    inlier_count: int
    inlier_ratio: float
    kind: str  # "wall" | "floor" | "surface"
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
    un = float(np.linalg.norm(u))
    u = u / max(1e-9, un)
    v = np.cross(normal, u)
    v = v / max(1e-9, float(np.linalg.norm(v)))
    return u, v


def _patch_from_inliers(
    pts: np.ndarray,
    sensor_pos: np.ndarray,
    total_valid: int,
) -> PlanarPatch3D | None:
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

    s_mid = 0.5 * (s_lo + s_hi)
    t_mid = 0.5 * (t_lo + t_hi)
    hw = max(0.04, 0.5 * (s_hi - s_lo))
    hh = max(0.04, 0.5 * (t_hi - t_lo))
    center_adj = centroid + s_mid * u + t_mid * v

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
    if nz < 0.35:
        kind = "wall"
    elif normal[2] > 0.80 and center_adj[2] < 0.08:
        kind = "floor"
    else:
        kind = "surface"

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
    """Henrique Ferrolho-style sequential RANSAC + SVD Total Least Squares plane fitting."""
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

        pa = pts[idx_a]
        pb = pts[idx_b]
        pc = pts[idx_c]
        normals = np.cross(pb - pa, pc - pa)
        norms = np.linalg.norm(normals, axis=1)
        good = norms > 1e-5
        if not np.any(good):
            break

        normals = normals[good] / norms[good, None]
        pa_g = pa[good]
        offsets = -np.sum(normals * pa_g, axis=1)

        dists = np.abs(normals @ pts.T + offsets[:, None])
        inlier_bool = dists <= inlier_thresh_m
        counts = np.sum(inlier_bool, axis=1)
        best_k = int(np.argmax(counts))
        if int(counts[best_k]) < min_inliers:
            break

        local_inliers = inlier_bool[best_k]
        patch = _patch_from_inliers(pts[local_inliers], sensor_pos, total_valid=n_total)
        if patch is None:
            break

        refined_d = np.abs((pts - patch.centroid) @ patch.normal)
        tight_local = refined_d <= inlier_thresh_m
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


class SurfelMap3D:
    """Persistent world-frame planar surfel fusion engine with .glb/.ply export."""

    def __init__(self, max_surfels: int = 450) -> None:
        self.max_surfels = int(max_surfels)
        self.surfels: list[PlanarPatch3D] = []

    def reset(self) -> None:
        self.surfels.clear()

    def fuse_patch(self, patch: PlanarPatch3D) -> None:
        if patch.kind == "floor":
            return
        for existing in self.surfels:
            if existing.kind != patch.kind:
                continue
            if float(np.dot(existing.normal, patch.normal)) < 0.93:
                continue
            plane_dist = abs(float(np.dot(patch.centroid - existing.centroid, existing.normal)))
            if plane_dist > 0.065:
                continue
            delta = patch.centroid - existing.centroid
            du = abs(float(np.dot(delta, existing.u_axis)))
            dv = abs(float(np.dot(delta, existing.v_axis)))
            if du > (existing.half_w + patch.half_w + 0.14) or dv > (existing.half_h + patch.half_h + 0.14):
                continue

            w_old = float(existing.hits) * existing.confidence
            w_new = patch.confidence
            w_tot = max(1e-6, w_old + w_new)
            n_merged = (existing.normal * w_old + patch.normal * w_new) / w_tot
            n_merged /= max(1e-9, float(np.linalg.norm(n_merged)))

            u_m, v_m = _make_basis(n_merged)
            all_corners = np.vstack((existing.corners, patch.corners))
            c_raw = (existing.centroid * w_old + patch.centroid * w_new) / w_tot
            rel = all_corners - c_raw
            s_vals = rel @ u_m
            t_vals = rel @ v_m
            s_lo, s_hi = float(np.min(s_vals)), float(np.max(s_vals))
            t_lo, t_hi = float(np.min(t_vals)), float(np.max(t_vals))

            hw = min(0.95, max(0.05, 0.5 * (s_hi - s_lo)))
            hh = min(0.65, max(0.05, 0.5 * (t_hi - t_lo)))
            c_adj = c_raw + 0.5 * (s_lo + s_hi) * u_m + 0.5 * (t_lo + t_hi) * v_m

            existing.centroid = c_adj
            existing.normal = n_merged
            existing.u_axis = u_m
            existing.v_axis = v_m
            existing.half_w = hw
            existing.half_h = hh
            existing.corners = np.array(
                [
                    c_adj - hw * u_m - hh * v_m,
                    c_adj + hw * u_m - hh * v_m,
                    c_adj + hw * u_m + hh * v_m,
                    c_adj - hw * u_m + hh * v_m,
                ],
                dtype=np.float64,
            )
            existing.rms_m = (existing.rms_m * w_old + patch.rms_m * w_new) / w_tot
            existing.hits += 1
            existing.confidence = min(1.0, existing.confidence + 0.08)
            return

        if len(self.surfels) >= self.max_surfels:
            worst_idx = min(range(len(self.surfels)), key=lambda i: (self.surfels[i].hits, self.surfels[i].confidence))
            self.surfels[worst_idx] = patch
        else:
            self.surfels.append(patch)

    def snapshot_compact(self, limit: int = 240) -> list[dict[str, Any]]:
        ordered = sorted(self.surfels, key=lambda s: (s.hits, s.confidence), reverse=True)
        return [s.to_compact_dict() for s in ordered[:limit]]

    def export_mesh(self, out_path: Path, fmt: str = "glb") -> Path:
        import trimesh

        verts: list[np.ndarray] = []
        faces: list[list[int]] = []
        colors: list[list[int]] = []
        for s in self.surfels:
            base = len(verts)
            for pt in s.corners:
                verts.append(pt)
            faces.append([base, base + 1, base + 2])
            faces.append([base, base + 2, base + 3])
            faces.append([base, base + 2, base + 1])
            faces.append([base, base + 3, base + 2])
            col = [56, 189, 248, 220] if s.kind == "wall" else [251, 191, 36, 220]
            colors.extend([col] * 4)

        out_path.parent.mkdir(parents=True, exist_ok=True)
        if not verts:
            mesh = trimesh.creation.box(extents=[0.1, 0.1, 0.02])
        else:
            mesh = trimesh.Trimesh(
                vertices=np.asarray(verts, dtype=np.float64),
                faces=np.asarray(faces, dtype=np.int64),
                vertex_colors=np.asarray(colors, dtype=np.uint8),
                process=False,
            )
        mesh.export(str(out_path), file_type=fmt)
        return out_path


class Tof3DScanner:
    """Native-PC 3D ToF scanner: temporal/bilateral filter + Ferrolho flat-square RANSAC + 32x32 smooth depth + surfel fusion."""

    def __init__(
        self,
        tof_offset_xyz: tuple[float, float, float] = (0.090, 0.0, 0.155),
        max_surfels: int = 450,
    ) -> None:
        self.tof_offset = np.asarray(tof_offset_xyz, dtype=np.float64)
        self.surfel_map = SurfelMap3D(max_surfels=max_surfels)
        self._ema_grid: np.ndarray | None = None
        self._rng = np.random.default_rng(1337)
        self.latest_live_planes: list[PlanarPatch3D] = []
        self.latest_depth_32x32_m: np.ndarray | None = None
        self.latest_depth_16x16_mm: list[int] = []
        self.frame_count: int = 0

    def reset(self) -> None:
        self.surfel_map.reset()
        self._ema_grid = None
        self.latest_live_planes.clear()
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

        if self._ema_grid is None or self._ema_grid.shape != (dim, dim):
            self._ema_grid = filled.copy()
        else:
            alpha = 0.25 if stationary else 0.50
            jump = np.abs(filled - self._ema_grid) > 0.28
            eff_alpha = np.where(jump, 0.78, alpha).astype(np.float32)
            self._ema_grid = np.where(valid, (1.0 - eff_alpha) * self._ema_grid + eff_alpha * filled, self._ema_grid)

        bilat = cv2.bilateralFilter(self._ema_grid.astype(np.float32), d=3, sigmaColor=0.10, sigmaSpace=1.4)
        return bilat, valid

    def upsample_depth_32x32(
        self,
        filtered_grid_m: np.ndarray,
        valid_mask: np.ndarray,
        planes_sensor: list[PlanarPatch3D],
    ) -> np.ndarray:
        """Edge-preserving 32x32 depth map using OpenCV bilateral + Ferrolho plane-guided snapping."""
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
    ) -> dict[str, Any]:
        dim = 4 if int(tof_resolution) == 16 else 8
        if len(tof_mm) < dim * dim:
            return {"live_planes": [], "wall_segments": [], "depth_16x16_mm": []}

        stationary = abs(linear_vel_mps) < 0.025 and abs(angular_vel_radps) < 0.15
        filtered_m, valid_mask = self._filter_depth_grid(tof_mm, dim, stationary=stationary)
        self.frame_count += 1

        rays_lut = RAY_LUT_4X4 if dim == 4 else RAY_LUT_8X8
        valid_flat = valid_mask.reshape(-1)
        valid_idx = np.flatnonzero(valid_flat)
        if valid_idx.size < 6:
            self.latest_live_planes = []
            return {"live_planes": [], "wall_segments": [], "depth_16x16_mm": []}

        d_valid = filtered_m.reshape(-1)[valid_idx].astype(np.float64)
        pts_sensor = rays_lut[valid_idx] * d_valid[:, None]

        r_tof_pitch = euler_to_rot(0.0, math.radians(float(tof_pitch_deg)), 0.0)
        r_world_base = euler_to_rot(
            math.radians(float(roll_deg)),
            math.radians(float(pitch_deg)),
            float(pose_yaw_rad),
        )
        r_world_tof = r_world_base @ r_tof_pitch
        t_world_tof = np.array([float(pose_x_m), float(pose_y_m), 0.0], dtype=np.float64) + (r_world_base @ self.tof_offset)
        pts_world = (pts_sensor @ r_world_tof.T) + t_world_tof

        min_in = 6 if dim == 4 else 10
        patches_world, _ = fit_planes_ransac_svd(
            pts_world,
            sensor_pos=t_world_tof,
            max_planes=2,
            n_trials=48,
            inlier_thresh_m=0.035,
            min_inliers=min_in,
            rng=self._rng,
        )

        r_tof_world = r_world_tof.T
        patches_sensor: list[PlanarPatch3D] = []
        wall_segments: list[tuple[float, float, float, float]] = []
        for pw in patches_world:
            c_s = r_tof_world @ (pw.centroid - t_world_tof)
            n_s = r_tof_world @ pw.normal
            patches_sensor.append(
                PlanarPatch3D(
                    centroid=c_s,
                    normal=n_s,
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
            if fuse_into_map and abs(angular_vel_radps) <= 0.85:
                self.surfel_map.fuse_patch(pw)
                if pw.kind == "wall" and pw.rms_m <= 0.032 and pw.inlier_count >= min_in:
                    c_xy = pw.corners[:, :2]
                    d_xy = c_xy - pw.centroid[:2]
                    tang = np.array([-pw.normal[1], pw.normal[0]], dtype=np.float64)
                    tn = float(np.linalg.norm(tang))
                    if tn > 1e-6:
                        tang /= tn
                        proj = d_xy @ tang
                        p0 = pw.centroid[:2] + float(np.min(proj)) * tang
                        p1 = pw.centroid[:2] + float(np.max(proj)) * tang
                        wall_segments.append((float(p0[0]), float(p0[1]), float(p1[0]), float(p1[1])))

        self.latest_live_planes = patches_world
        depth_32 = self.upsample_depth_32x32(filtered_m, valid_mask, patches_sensor)
        self.latest_depth_32x32_m = depth_32
        depth_16 = cv2.resize(depth_32, (16, 16), interpolation=cv2.INTER_AREA)
        self.latest_depth_16x16_mm = [int(round(v * 1000.0)) for v in depth_16.reshape(-1)]

        return {
            "live_planes": [p.to_compact_dict() for p in patches_world],
            "wall_segments": wall_segments,
            "depth_16x16_mm": self.latest_depth_16x16_mm,
        }

    def snapshot_scene_3d(self, max_surfels: int = 240) -> dict[str, Any]:
        return {
            "type": "scene_3d",
            "frame": self.frame_count,
            "live_planes": [p.to_compact_dict() for p in self.latest_live_planes],
            "surfels": self.surfel_map.snapshot_compact(limit=max_surfels),
            "surfel_count": len(self.surfel_map.surfels),
            "depth_16x16_mm": list(self.latest_depth_16x16_mm),
        }
