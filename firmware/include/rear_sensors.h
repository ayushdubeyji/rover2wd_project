#pragma once

#include <stdint.h>

struct RearSensorSnapshot {
  uint16_t rear_mm;
  uint16_t front_us_mm;
  uint16_t side_left_mm;
  uint16_t side_right_mm;
  uint8_t sensor_mask;
  uint8_t cliff_mask;
  bool rear_ok;
  bool front_ok;
  float front_range_rate_mmps;
  float rear_range_rate_mmps;
  bool front_floor_clutter;
  bool rear_floor_clutter;
  bool front_blocked;
  bool rear_blocked;
};

namespace RearSensors {

void begin();
void update(uint32_t now_ms,
            RearSensorSnapshot& out,
            float pitch_deg = 0.0f,
            bool is_stationary = false,
            bool tof_ok = false,
            uint16_t tof_min_front_mm = 4000u,
            int16_t cmd_fwd_pm = 0,
            bool rear_guard_enabled = true);

}  // namespace RearSensors
