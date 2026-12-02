#pragma once

#include <math.h>
#include <stdint.h>

namespace ImuYawMath {

static constexpr float PI_F = 3.14159265359f;
static constexpr float TWO_PI_F = 6.28318530718f;

inline float wrapPi(float a) {
  while (a > PI_F) a -= TWO_PI_F;
  while (a < -PI_F) a += TWO_PI_F;
  return a;
}

inline float quatYaw(float qw, float qx, float qy, float qz) {
  return atan2f(2.0f * (qw * qz + qx * qy),
                1.0f - 2.0f * (qy * qy + qz * qz));
}

inline void rotateQuatYaw(float delta_yaw_rad, float& qw, float& qx, float& qy, float& qz) {
  const float half = 0.5f * delta_yaw_rad;
  const float cz = cosf(half);
  const float sz = sinf(half);
  const float nw = cz * qw - sz * qz;
  const float nx = cz * qx - sz * qy;
  const float ny = cz * qy + sz * qx;
  const float nz = cz * qz + sz * qw;
  const float n = sqrtf(nw * nw + nx * nx + ny * ny + nz * nz);
  if (n > 1e-6f) {
    const float inv = 1.0f / n;
    qw = nw * inv;
    qx = nx * inv;
    qy = ny * inv;
    qz = nz * inv;
  }
}

inline void setQuatYaw(float target_yaw_rad, float& qw, float& qx, float& qy, float& qz) {
  const float cur_yaw = quatYaw(qw, qx, qy, qz);
  rotateQuatYaw(wrapPi(target_yaw_rad - cur_yaw), qw, qx, qy, qz);
}

struct DualYawTracker {
  float yaw_out_rad = 0.0f;
  float yaw_6dof_rad = 0.0f;
  float mag_offset_rad = 0.0f;
  bool mag_offset_initialized = false;
  bool prev_use_9dof = false;

  void reset() {
    yaw_out_rad = 0.0f;
    yaw_6dof_rad = 0.0f;
    mag_offset_rad = 0.0f;
    mag_offset_initialized = false;
    prev_use_9dof = false;
  }

  void zeroYaw(float& q6_w, float& q6_x, float& q6_y, float& q6_z, bool mag_ready, float q9_yaw) {
    yaw_out_rad = 0.0f;
    yaw_6dof_rad = 0.0f;
    setQuatYaw(0.0f, q6_w, q6_x, q6_y, q6_z);
    if (mag_ready) {
      mag_offset_rad = wrapPi(q9_yaw);
      mag_offset_initialized = true;
    } else {
      mag_offset_initialized = false;
    }
  }

  void step(bool want_9dof,
            bool mag_ready,
            float gz_eff,
            float dt,
            float q6_w,
            float q6_x,
            float q6_y,
            float q6_z,
            float q9_w,
            float q9_x,
            float q9_y,
            float q9_z,
            float& out_qw,
            float& out_qx,
            float& out_qy,
            float& out_qz) {
    const bool active_9dof = want_9dof && mag_ready;
    const float q9_yaw = mag_ready ? quatYaw(q9_w, q9_x, q9_y, q9_z) : 0.0f;

    if (active_9dof) {
      if (!prev_use_9dof || !mag_offset_initialized) {
        mag_offset_rad = wrapPi(q9_yaw - yaw_out_rad);
        mag_offset_initialized = true;
      }
      yaw_out_rad = wrapPi(q9_yaw - mag_offset_rad);
      yaw_6dof_rad = yaw_out_rad;
      out_qw = q9_w;
      out_qx = q9_x;
      out_qy = q9_y;
      out_qz = q9_z;
      setQuatYaw(yaw_out_rad, out_qw, out_qx, out_qy, out_qz);
    } else {
      if (prev_use_9dof) {
        yaw_6dof_rad = yaw_out_rad;
      }
      yaw_6dof_rad = wrapPi(yaw_6dof_rad + gz_eff * dt);
      yaw_out_rad = yaw_6dof_rad;
      if (mag_ready) {
        mag_offset_rad = wrapPi(q9_yaw - yaw_out_rad);
        mag_offset_initialized = true;
      }
      out_qw = q6_w;
      out_qx = q6_x;
      out_qy = q6_y;
      out_qz = q6_z;
      setQuatYaw(yaw_out_rad, out_qw, out_qx, out_qy, out_qz);
    }

    prev_use_9dof = active_9dof;
  }
};

struct MagCalibrator {
  static constexpr uint8_t MAX_CAL_PTS = 24u;
  float min_x = 0.0f, max_x = 0.0f;
  float min_y = 0.0f, max_y = 0.0f;
  float min_z = 0.0f, max_z = 0.0f;
  float bias_x = 0.0f, bias_y = 0.0f, bias_z = 0.0f;
  float ref_norm = 0.0f;
  float pts_x[MAX_CAL_PTS] = {0};
  float pts_y[MAX_CAL_PTS] = {0};
  uint8_t pts_count = 0;
  uint16_t samples = 0;
  bool calibrated = false;
  bool factory_calibrated = false;

  void reset(bool is_factory_calibrated) {
    min_x = max_x = 0.0f;
    min_y = max_y = 0.0f;
    min_z = max_z = 0.0f;
    bias_x = bias_y = bias_z = 0.0f;
    ref_norm = 0.0f;
    pts_count = 0;
    samples = 0;
    calibrated = is_factory_calibrated;
    factory_calibrated = is_factory_calibrated;
  }

  bool updateAndFilter(float& mx, float& my, float& mz, float min_span) {
    if (factory_calibrated) {
      const float n = sqrtf(mx * mx + my * my + mz * mz);
      if (n < 1.0f) return false;
      if (ref_norm < 1.0f) {
        ref_norm = n;
      } else if (n < 0.45f * ref_norm || n > 1.85f * ref_norm) {
        return false;
      } else {
        ref_norm += 0.02f * (n - ref_norm);
      }
      calibrated = true;
      return true;
    }

    if (samples == 0) {
      min_x = max_x = mx;
      min_y = max_y = my;
      min_z = max_z = mz;
      pts_x[0] = mx;
      pts_y[0] = my;
      pts_count = 1;
      samples = 1;
      return false;
    }
    if (calibrated) {
      const float cx = mx - bias_x;
      const float cy = my - bias_y;
      const float cz = mz - bias_z;
      const float n = sqrtf(cx * cx + cy * cy + cz * cz);
      if (n < 0.45f * ref_norm || n > 1.85f * ref_norm) {
        return false;
      }
      if (n <= 1.35f * ref_norm) {
        bool box_changed = false;
        if (mx < min_x) { min_x = mx; box_changed = true; }
        if (mx > max_x) { max_x = mx; box_changed = true; }
        if (my < min_y) { min_y = my; box_changed = true; }
        if (my > max_y) { max_y = my; box_changed = true; }
        if (mz < min_z) { min_z = mz; box_changed = true; }
        if (mz > max_z) { max_z = mz; box_changed = true; }
        if (box_changed) {
          bias_x = 0.5f * (min_x + max_x);
          bias_y = 0.5f * (min_y + max_y);
          bias_z = 0.5f * (min_z + max_z);
          ref_norm = 0.25f * ((max_x - min_x) + (max_y - min_y));
        }
      }
      mx -= bias_x;
      my -= bias_y;
      mz -= bias_z;
      return true;
    }
    if (samples < 60000u) ++samples;
    if (mx < min_x) min_x = mx;
    if (mx > max_x) max_x = mx;
    if (my < min_y) min_y = my;
    if (my > max_y) max_y = my;
    if (mz < min_z) min_z = mz;
    if (mz > max_z) max_z = mz;

    const float sx = max_x - min_x;
    const float sy = max_y - min_y;
    const float hi = (sx > sy) ? sx : sy;
    const float lo = (sx < sy) ? sx : sy;
    const float min_step = (0.12f * hi > 0.20f * min_span) ? (0.12f * hi) : (0.20f * min_span);
    if (pts_count < MAX_CAL_PTS) {
      const float dx = mx - pts_x[pts_count - 1];
      const float dy = my - pts_y[pts_count - 1];
      if (hypotf(dx, dy) >= min_step) {
        pts_x[pts_count] = mx;
        pts_y[pts_count] = my;
        ++pts_count;
      }
    }

    if (sx >= min_span && sy >= min_span && hi > 1e-3f && (lo / hi) >= 0.75f && pts_count >= 10u) {
      const float cx = 0.5f * (min_x + max_x);
      const float cy = 0.5f * (min_y + max_y);
      const float r_min = 0.28f * hi;
      uint8_t oct_mask = 0;
      for (uint8_t i = 0; i < pts_count; ++i) {
        const float px = pts_x[i] - cx;
        const float py = pts_y[i] - cy;
        if (hypotf(px, py) >= r_min) {
          const float ang = atan2f(py, px) + PI_F;
          int oct = static_cast<int>((ang / TWO_PI_F) * 8.0f);
          if (oct < 0) oct = 0;
          if (oct > 7) oct = 7;
          oct_mask |= static_cast<uint8_t>(1u << oct);
        }
      }
      int oct_cnt = 0;
      for (int b = 0; b < 8; ++b) {
        if ((oct_mask & (1u << b)) != 0u) ++oct_cnt;
      }
      if (oct_cnt >= 7) {
        bias_x = cx;
        bias_y = cy;
        bias_z = 0.5f * (min_z + max_z);
        ref_norm = 0.25f * (sx + sy);
        calibrated = true;
        mx -= bias_x;
        my -= bias_y;
        mz -= bias_z;
        const float n = sqrtf(mx * mx + my * my + mz * mz);
        return (n >= 0.45f * ref_norm) && (n <= 1.85f * ref_norm);
      }
    }
    return false;
  }
};

}  // namespace ImuYawMath
