#pragma once

#include <stdint.h>

#include "protocol.h"

struct CorridorScoreResult {
  float best_yaw_rad;
  float best_clear_m;
  float best_score;
  bool found_clear;
};

class LocalMap2D {
 public:
  static constexpr int GRID_DIM = 48;
  static constexpr float CELL_SIZE_M = 0.10f;
  static constexpr int8_t LOG_MIN = -100;
  static constexpr int8_t LOG_MAX = 100;
  static constexpr int8_t FREE_THRESH = -10;
  static constexpr int8_t OCC_THRESH = 20;
  static constexpr int8_t DELTA_FREE = -10;
  static constexpr int8_t DELTA_OCC = 30;

  LocalMap2D();

  void reset(float rover_x_m = 0.0f, float rover_y_m = 0.0f);
  void recenterAround(float rover_x_m, float rover_y_m);

  int8_t getCellWorld(float wx_m, float wy_m) const;
  void setCellWorldForTest(float wx_m, float wy_m, int8_t log_odds);
  void markVirtualHazardAhead(float rover_x_m, float rover_y_m, float rover_yaw_rad, float dist_m = 0.18f);
  void markVisited(float rover_x_m, float rover_y_m, uint8_t amount = 8u);
  void decayVisited(uint8_t amount = 1u);
  uint8_t getVisitedWorld(float wx_m, float wy_m) const;

  void raytraceRay(float x0_m, float y0_m, float x1_m, float y1_m, bool mark_hit_occupied);

  void updateFromSensors(float rover_x_m,
                         float rover_y_m,
                         float rover_yaw_rad,
                         const uint16_t tof_mm[64],
                         bool tof_ok,
                         uint8_t tof_resolution,
                         float tof_pitch_deg,
                         uint16_t rear_mm,
                         bool rear_ok,
                         uint16_t front_us_mm = ROVER2WD_TOF_INVALID_MM,
                         bool front_us_ok = false);

  CorridorScoreResult scoreBestCorridor(float rover_x_m,
                                        float rover_y_m,
                                        float current_yaw_rad,
                                        float min_clear_m = 0.30f) const;

  void countStates(int& free_cnt, int& occ_cnt, int& unknown_cnt) const;

 private:
  int32_t origin_ix_;
  int32_t origin_iy_;
  int8_t cells_[GRID_DIM * GRID_DIM];
  uint8_t visited_[GRID_DIM * GRID_DIM];

  bool worldToGrid(float wx_m, float wy_m, int& gx, int& gy) const;
  void addLogOdds(int gx, int gy, int8_t delta);
};
