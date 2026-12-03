#include "local_map_2d.h"

#include <math.h>
#include <string.h>

#include "rover_pins_config.h"
#include "tof_projection.h"

namespace {

static constexpr float PI_F = 3.14159265359f;
static constexpr float TWO_PI_F = 6.28318530718f;

float wrapPiMap(float a) {
  while (a > PI_F) a -= TWO_PI_F;
  while (a < -PI_F) a += TWO_PI_F;
  return a;
}

int32_t floorCell(float coord_m) {
  return static_cast<int32_t>(floorf(coord_m / LocalMap2D::CELL_SIZE_M));
}

}  // namespace

LocalMap2D::LocalMap2D() : origin_ix_(0), origin_iy_(0) {
  reset(0.0f, 0.0f);
}

void LocalMap2D::reset(float rover_x_m, float rover_y_m) {
  origin_ix_ = floorCell(rover_x_m) - (GRID_DIM / 2);
  origin_iy_ = floorCell(rover_y_m) - (GRID_DIM / 2);
  memset(cells_, 0, sizeof(cells_));
  memset(visited_, 0, sizeof(visited_));
}

void LocalMap2D::recenterAround(float rover_x_m, float rover_y_m) {
  const int32_t rx = floorCell(rover_x_m) - origin_ix_;
  const int32_t ry = floorCell(rover_y_m) - origin_iy_;
  if (rx >= 10 && rx <= (GRID_DIM - 11) && ry >= 10 && ry <= (GRID_DIM - 11)) {
    return;
  }
  const int32_t shift_x = rx - (GRID_DIM / 2);
  const int32_t shift_y = ry - (GRID_DIM / 2);
  if (shift_x >= GRID_DIM || shift_x <= -GRID_DIM ||
      shift_y >= GRID_DIM || shift_y <= -GRID_DIM) {
    reset(rover_x_m, rover_y_m);
    return;
  }

  int8_t next[GRID_DIM * GRID_DIM];
  uint8_t next_vis[GRID_DIM * GRID_DIM];
  memset(next, 0, sizeof(next));
  memset(next_vis, 0, sizeof(next_vis));
  for (int ny = 0; ny < GRID_DIM; ++ny) {
    const int oy = ny + static_cast<int>(shift_y);
    if (oy < 0 || oy >= GRID_DIM) continue;
    for (int nx = 0; nx < GRID_DIM; ++nx) {
      const int ox = nx + static_cast<int>(shift_x);
      if (ox < 0 || ox >= GRID_DIM) continue;
      next[ny * GRID_DIM + nx] = cells_[oy * GRID_DIM + ox];
      next_vis[ny * GRID_DIM + nx] = visited_[oy * GRID_DIM + ox];
    }
  }
  memcpy(cells_, next, sizeof(cells_));
  memcpy(visited_, next_vis, sizeof(visited_));
  origin_ix_ += shift_x;
  origin_iy_ += shift_y;
}

bool LocalMap2D::worldToGrid(float wx_m, float wy_m, int& gx, int& gy) const {
  const int32_t ix = floorCell(wx_m) - origin_ix_;
  const int32_t iy = floorCell(wy_m) - origin_iy_;
  if (ix < 0 || ix >= GRID_DIM || iy < 0 || iy >= GRID_DIM) {
    return false;
  }
  gx = static_cast<int>(ix);
  gy = static_cast<int>(iy);
  return true;
}

void LocalMap2D::addLogOdds(int gx, int gy, int8_t delta) {
  int val = static_cast<int>(cells_[gy * GRID_DIM + gx]) + static_cast<int>(delta);
  if (val < LOG_MIN) val = LOG_MIN;
  if (val > LOG_MAX) val = LOG_MAX;
  cells_[gy * GRID_DIM + gx] = static_cast<int8_t>(val);
}

int8_t LocalMap2D::getCellWorld(float wx_m, float wy_m) const {
  int gx = 0, gy = 0;
  if (!worldToGrid(wx_m, wy_m, gx, gy)) {
    return 0;
  }
  return cells_[gy * GRID_DIM + gx];
}

void LocalMap2D::setCellWorldForTest(float wx_m, float wy_m, int8_t log_odds) {
  int gx = 0, gy = 0;
  if (worldToGrid(wx_m, wy_m, gx, gy)) {
    cells_[gy * GRID_DIM + gx] = log_odds;
  }
}

void LocalMap2D::markVisited(float rover_x_m, float rover_y_m, uint8_t amount) {
  int gx = 0, gy = 0;
  if (!worldToGrid(rover_x_m, rover_y_m, gx, gy)) {
    return;
  }
  for (int dy = -1; dy <= 1; ++dy) {
    const int ny = gy + dy;
    if (ny < 0 || ny >= GRID_DIM) continue;
    for (int dx = -1; dx <= 1; ++dx) {
      const int nx = gx + dx;
      if (nx < 0 || nx >= GRID_DIM) continue;
      const uint16_t inc = (dx == 0 && dy == 0) ? amount : static_cast<uint16_t>(amount / 2u);
      const uint16_t next = static_cast<uint16_t>(visited_[ny * GRID_DIM + nx]) + inc;
      visited_[ny * GRID_DIM + nx] = (next > 255u) ? 255u : static_cast<uint8_t>(next);
    }
  }
}

void LocalMap2D::decayVisited(uint8_t amount) {
  for (int i = 0; i < GRID_DIM * GRID_DIM; ++i) {
    visited_[i] = (visited_[i] > amount) ? static_cast<uint8_t>(visited_[i] - amount) : 0u;
  }
}

uint8_t LocalMap2D::getVisitedWorld(float wx_m, float wy_m) const {
  int gx = 0, gy = 0;
  if (!worldToGrid(wx_m, wy_m, gx, gy)) {
    return 0u;
  }
  return visited_[gy * GRID_DIM + gx];
}

void LocalMap2D::markVirtualHazardAhead(float rover_x_m, float rover_y_m, float rover_yaw_rad, float dist_m) {
  recenterAround(rover_x_m, rover_y_m);
  const float wx = rover_x_m + dist_m * cosf(rover_yaw_rad);
  const float wy = rover_y_m + dist_m * sinf(rover_yaw_rad);
  int gx = 0, gy = 0;
  if (worldToGrid(wx, wy, gx, gy)) {
    addLogOdds(gx, gy, 60);
  }
}

void LocalMap2D::raytraceRay(float x0_m, float y0_m, float x1_m, float y1_m, bool mark_hit_occupied) {
  const float dx = x1_m - x0_m;
  const float dy = y1_m - y0_m;
  const float len = hypotf(dx, dy);
  if (len < 0.02f) {
    if (mark_hit_occupied) {
      int gx = 0, gy = 0;
      if (worldToGrid(x1_m, y1_m, gx, gy)) addLogOdds(gx, gy, DELTA_OCC);
    }
    return;
  }

  int end_gx = -1, end_gy = -1;
  const bool end_valid = worldToGrid(x1_m, y1_m, end_gx, end_gy);

  const int steps = static_cast<int>(ceilf(len / 0.06f));
  int prev_gx = -1, prev_gy = -1;
  for (int s = 0; s < steps; ++s) {
    const float t = static_cast<float>(s) / static_cast<float>(steps);
    const float px = x0_m + dx * t;
    const float py = y0_m + dy * t;
    int gx = 0, gy = 0;
    if (!worldToGrid(px, py, gx, gy)) continue;
    if (gx == prev_gx && gy == prev_gy) continue;
    if (mark_hit_occupied && end_valid && gx == end_gx && gy == end_gy) continue;
    prev_gx = gx;
    prev_gy = gy;
    addLogOdds(gx, gy, DELTA_FREE);
  }

  if (mark_hit_occupied && end_valid) {
    addLogOdds(end_gx, end_gy, DELTA_OCC);
  }
}

void LocalMap2D::updateFromSensors(float rover_x_m,
                                   float rover_y_m,
                                   float rover_yaw_rad,
                                   const uint16_t tof_mm[64],
                                   bool tof_ok,
                                   uint8_t tof_resolution,
                                   float tof_pitch_deg,
                                   uint16_t rear_mm,
                                   bool rear_ok,
                                   uint16_t front_us_mm,
                                   bool front_us_ok) {
  recenterAround(rover_x_m, rover_y_m);
  const float cy = cosf(rover_yaw_rad);
  const float sy = sinf(rover_yaw_rad);

  if (tof_ok && tof_mm != nullptr) {
    const int grid_n = (tof_resolution == ROVER2WD_TOF_CELLS_4X4) ? 4 : 8;
    const float start_x = rover_x_m + 0.050f * cy;
    const float start_y = rover_y_m + 0.050f * sy;

    for (int c = 0; c < grid_n; ++c) {
      bool has_hit = false;
      float best_horiz_mm = 1e9f;
      float hit_rx_m = 0.0f;
      float hit_ry_m = 0.0f;
      bool open_horizon = false;

      for (int r = 0; r < grid_n; ++r) {
        const uint16_t d_mm = tof_mm[r * grid_n + c];
        if (d_mm >= ROVER2WD_TOF_INVALID_MM) {
          if (r >= (grid_n / 2 - 1) && r <= (grid_n / 2)) {
            open_horizon = true;
          }
          continue;
        }
        float rx_mm = 0.0f, ry_mm = 0.0f, rz_mm = 0.0f, horiz_mm = 0.0f;
        if (!TofProjection::projectCell(grid_n, r, c, d_mm, tof_pitch_deg, rx_mm, ry_mm, rz_mm, horiz_mm)) {
          continue;
        }
        if (rz_mm <= RoverConfig::GROUND_FILTER_MARGIN_MM || rz_mm > 480.0f) {
          continue;
        }
        if (horiz_mm < best_horiz_mm) {
          best_horiz_mm = horiz_mm;
          hit_rx_m = rx_mm * 0.001f;
          hit_ry_m = ry_mm * 0.001f;
          has_hit = true;
        }
      }

      if (has_hit) {
        const float wx = rover_x_m + hit_rx_m * cy - hit_ry_m * sy;
        const float wy = rover_y_m + hit_rx_m * sy + hit_ry_m * cy;
        raytraceRay(start_x, start_y, wx, wy, true);
      } else if (open_horizon) {
        float ux = 1.0f, uy = 0.0f, uz = 0.0f;
        TofProjection::unitRay(grid_n, grid_n / 2, c, ux, uy, uz);
        const float free_dist = 1.80f;
        const float fx = 0.050f + free_dist * ux;
        const float fy = free_dist * uy;
        const float wx = rover_x_m + fx * cy - fy * sy;
        const float wy = rover_y_m + fx * sy + fy * cy;
        raytraceRay(start_x, start_y, wx, wy, false);
      }
    }
  }

  auto integrateSinglePoint = [&](float mount_x_m, float mount_y_m, float dir_x, float dir_y,
                                  uint16_t dist_mm, bool ok, float clear_free_m) {
    if (!ok) return;
    const float sx = rover_x_m + mount_x_m * cy - mount_y_m * sy;
    const float sy_w = rover_y_m + mount_x_m * sy + mount_y_m * cy;
    const float dx_w = dir_x * cy - dir_y * sy;
    const float dy_w = dir_x * sy + dir_y * cy;
    if (dist_mm >= 20u && dist_mm < 2000u) {
      const float dm = static_cast<float>(dist_mm) * 0.001f;
      raytraceRay(sx, sy_w, sx + dm * dx_w, sy_w + dm * dy_w, true);
    } else if (dist_mm >= ROVER2WD_TOF_INVALID_MM) {
      raytraceRay(sx, sy_w, sx + clear_free_m * dx_w, sy_w + clear_free_m * dy_w, false);
    }
  };

  integrateSinglePoint(0.075f, 0.0f, 1.0f, 0.0f, front_us_mm, front_us_ok, 0.85f);
  integrateSinglePoint(-0.075f, 0.0f, -1.0f, 0.0f, rear_mm, rear_ok, 0.85f);
}

CorridorScoreResult LocalMap2D::scoreBestCorridor(float rover_x_m,
                                                  float rover_y_m,
                                                  float current_yaw_rad,
                                                  float min_clear_m) const {
  CorridorScoreResult best = {current_yaw_rad, 0.0f, -1e9f, false};

  for (int deg = 0; deg < 360; ++deg) {
    const float theta = wrapPiMap(static_cast<float>(deg) * (PI_F / 180.0f));
    const float dir_x = cosf(theta);
    const float dir_y = sinf(theta);
    const float perp_x = -dir_y * 0.10f;
    const float perp_y = dir_x * 0.10f;

    float clear_m = 1.80f;
    int free_center = 0;
    int free_flanks = 0;
    int unknown_frontier = 0;
    uint32_t visited_sum = 0;
    for (int step = 1; step <= 18; ++step) {
      const float r = static_cast<float>(step) * 0.10f;
      const float cx = rover_x_m + r * dir_x;
      const float cy = rover_y_m + r * dir_y;
      const int8_t c_val = getCellWorld(cx, cy);
      const int8_t l_val = getCellWorld(cx + perp_x, cy + perp_y);
      const int8_t r_val = getCellWorld(cx - perp_x, cy - perp_y);
      if (c_val >= OCC_THRESH || l_val >= OCC_THRESH || r_val >= OCC_THRESH) {
        clear_m = r - 0.10f;
        break;
      }
      if (c_val <= FREE_THRESH) ++free_center;
      else if (c_val > FREE_THRESH && c_val < OCC_THRESH && step >= 4) ++unknown_frontier;
      if (l_val <= FREE_THRESH) ++free_flanks;
      if (r_val <= FREE_THRESH) ++free_flanks;
      visited_sum += getVisitedWorld(cx, cy);
    }

    const float turn_cost = fabsf(wrapPiMap(theta - current_yaw_rad));
    const float visit_penalty = static_cast<float>(visited_sum) * 0.045f;
    const float frontier_bonus = static_cast<float>(unknown_frontier) * 2.5f;
    const float score = clear_m * 100.0f +
                        static_cast<float>(free_center) * 8.0f +
                        static_cast<float>(free_flanks) * 2.0f +
                        frontier_bonus -
                        visit_penalty -
                        turn_cost * 3.0f;
    if (score > best.best_score) {
      best.best_score = score;
      best.best_yaw_rad = theta;
      best.best_clear_m = clear_m;
      best.found_clear = (clear_m >= min_clear_m);
    }
  }

  return best;
}

void LocalMap2D::countStates(int& free_cnt, int& occ_cnt, int& unknown_cnt) const {
  free_cnt = 0;
  occ_cnt = 0;
  unknown_cnt = 0;
  for (int i = 0; i < GRID_DIM * GRID_DIM; ++i) {
    if (cells_[i] <= FREE_THRESH) ++free_cnt;
    else if (cells_[i] >= OCC_THRESH) ++occ_cnt;
    else ++unknown_cnt;
  }
}
