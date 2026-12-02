#pragma once

#include <math.h>
#include <stdint.h>

#include "protocol.h"
#include "rover_pins_config.h"

namespace TofProjection {

static constexpr float DEG2RAD_F = 0.01745329252f;
static constexpr float TOF_MOUNT_X_MM = 50.0f;

inline void unitRay(int grid_n, int row, int col, float& ux, float& uy, float& uz) {
  const float fov_rad = RoverConfig::TOF_FOV_DEG * DEG2RAD_F;
  const float step = fov_rad / static_cast<float>(grid_n);
  const float half_idx = 0.5f * static_cast<float>(grid_n - 1);
  const float elev = (half_idx - static_cast<float>(row)) * step;
  const float azim = (half_idx - static_cast<float>(col)) * step;
  const float ty = tanf(azim);
  const float tz = tanf(elev);
  const float inv_norm = 1.0f / sqrtf(1.0f + ty * ty + tz * tz);
  ux = inv_norm;
  uy = ty * inv_norm;
  uz = tz * inv_norm;
}

inline bool projectCell(int grid_n,
                        int row,
                        int col,
                        uint16_t d_mm,
                        float tof_pitch_deg,
                        float& out_x_rover_mm,
                        float& out_y_rover_mm,
                        float& out_z_base_mm,
                        float& out_horiz_mm) {
  if (d_mm < 15u || d_mm >= ROVER2WD_TOF_INVALID_MM) {
    return false;
  }
  float ux = 1.0f, uy = 0.0f, uz = 0.0f;
  unitRay(grid_n, row, col, ux, uy, uz);
  const float pitch_rad = tof_pitch_deg * DEG2RAD_F;
  const float cos_p = cosf(pitch_rad);
  const float sin_p = sinf(pitch_rad);
  const float rx = ux * cos_p + uz * sin_p;
  const float ry = uy;
  const float rz = -ux * sin_p + uz * cos_p;
  const float df = static_cast<float>(d_mm);
  out_x_rover_mm = TOF_MOUNT_X_MM + df * rx;
  out_y_rover_mm = df * ry;
  out_z_base_mm = RoverConfig::TOF_MOUNT_Z_MM + df * rz;
  out_horiz_mm = df * hypotf(rx, ry);
  return true;
}

inline void computeClearances(const uint16_t cells[64],
                              bool tof_ok,
                              bool is_4x4,
                              float tof_pitch_deg,
                              uint16_t out_col_min[8],
                              uint16_t& min_front_mm,
                              uint16_t& left_clear_mm,
                              uint16_t& right_clear_mm) {
  for (int c = 0; c < 8; ++c) {
    out_col_min[c] = ROVER2WD_TOF_INVALID_MM;
  }
  if (!tof_ok) {
    min_front_mm = ROVER2WD_TOF_INVALID_MM;
    left_clear_mm = ROVER2WD_TOF_INVALID_MM;
    right_clear_mm = ROVER2WD_TOF_INVALID_MM;
    return;
  }

  const int grid_n = is_4x4 ? 4 : 8;
  for (int r = 0; r < grid_n; ++r) {
    for (int c = 0; c < grid_n; ++c) {
      const uint16_t d_mm = cells[r * grid_n + c];
      float x_mm = 0.0f, y_mm = 0.0f, z_mm = 0.0f, horiz_mm = 0.0f;
      if (!projectCell(grid_n, r, c, d_mm, tof_pitch_deg, x_mm, y_mm, z_mm, horiz_mm)) {
        continue;
      }
      if (z_mm <= RoverConfig::GROUND_FILTER_MARGIN_MM) {
        continue;
      }
      const float clamped_h = (horiz_mm < 15.0f) ? 15.0f : horiz_mm;
      const uint16_t h_u16 = (clamped_h >= static_cast<float>(ROVER2WD_TOF_INVALID_MM))
                                 ? ROVER2WD_TOF_INVALID_MM
                                 : static_cast<uint16_t>(lroundf(clamped_h));
      if (h_u16 < out_col_min[c]) {
        out_col_min[c] = h_u16;
      }
    }
  }

  const int half_n = grid_n / 2;
  const int center_start = grid_n / 4;
  const int center_end = grid_n - center_start;

  uint16_t front_min = ROVER2WD_TOF_INVALID_MM;
  for (int c = center_start; c < center_end; ++c) {
    if (out_col_min[c] < front_min) {
      front_min = out_col_min[c];
    }
  }

  uint16_t left_min = ROVER2WD_TOF_INVALID_MM;
  uint32_t left_sum = 0;
  for (int c = 0; c < half_n; ++c) {
    const uint16_t v = (out_col_min[c] < 2000u) ? out_col_min[c] : 2000u;
    left_sum += v;
    if (out_col_min[c] < left_min) left_min = out_col_min[c];
  }

  uint16_t right_min = ROVER2WD_TOF_INVALID_MM;
  uint32_t right_sum = 0;
  for (int c = half_n; c < grid_n; ++c) {
    const uint16_t v = (out_col_min[c] < 2000u) ? out_col_min[c] : 2000u;
    right_sum += v;
    if (out_col_min[c] < right_min) right_min = out_col_min[c];
  }

  const uint16_t left_mean = static_cast<uint16_t>(left_sum / static_cast<uint32_t>(half_n));
  const uint16_t right_mean = static_cast<uint16_t>(right_sum / static_cast<uint32_t>(half_n));
  min_front_mm = front_min;
  left_clear_mm = (left_min >= ROVER2WD_TOF_INVALID_MM)
                      ? ROVER2WD_TOF_INVALID_MM
                      : static_cast<uint16_t>(0.65f * left_min + 0.35f * left_mean);
  right_clear_mm = (right_min >= ROVER2WD_TOF_INVALID_MM)
                       ? ROVER2WD_TOF_INVALID_MM
                       : static_cast<uint16_t>(0.65f * right_min + 0.35f * right_mean);
}

}  // namespace TofProjection
