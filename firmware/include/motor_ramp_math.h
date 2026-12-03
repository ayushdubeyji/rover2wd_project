#pragma once

#include <math.h>
#include <stdint.h>

#include "rover_pins_config.h"

namespace MotorRampMath {

inline float clampFloat(float val, float lo, float hi) {
  if (val < lo) return lo;
  if (val > hi) return hi;
  return val;
}

inline void applyBrownoutThrottle(float& max_cap, float& accel_ramp_ms, uint8_t brownout_level) {
  const uint8_t lvl = (brownout_level > 4u) ? 4u : brownout_level;
  if (lvl == 0u) {
    return;
  }
  const float scale = clampFloat(1.0f - 0.18f * static_cast<float>(lvl), 0.45f, 1.0f);
  max_cap = fmaxf(400.0f, max_cap * scale);
  accel_ramp_ms = clampFloat(accel_ramp_ms + 150.0f * static_cast<float>(lvl),
                             static_cast<float>(RoverConfig::DRV_SOFT_START_RAMP_MS), 950.0f);
}

inline float rampChannel(float current,
                         float target,
                         float max_cap,
                         float dt_sec,
                         uint32_t now_ms,
                         uint32_t& rev_hold_until_ms,
                         float accel_ramp_ms = static_cast<float>(RoverConfig::DRV_SOFT_START_RAMP_MS)) {
  if (static_cast<int32_t>(rev_hold_until_ms - now_ms) > 0) {
    return 0.0f;
  }
  const float dt = clampFloat(dt_sec, 0.0005f, 0.050f);
  if ((current > 100.0f && target < -1.0f) || (current < -100.0f && target > 1.0f)) {
    rev_hold_until_ms = now_ms + RoverConfig::DRV_REVERSE_DEADTIME_MS;
    return 0.0f;
  }
  if ((current > 0.0f && target < -1.0f) || (current < 0.0f && target > 1.0f)) {
    current = 0.0f;
  }
  const float eff_target = (fabsf(target) < 1.0f) ? 0.0f : target;
  if (fabsf(eff_target) <= fabsf(current)) {
    const float decel_sec = static_cast<float>(RoverConfig::DRV_DECEL_RAMP_MS) * 0.001f;
    const float decel_step = (max_cap / fmaxf(0.05f, decel_sec)) * dt;
    const float diff = eff_target - current;
    if (fabsf(diff) <= decel_step) {
      return eff_target;
    }
    return current + ((diff > 0.0f) ? decel_step : -decel_step);
  }
  const float accel_sec = fmaxf(0.05f, accel_ramp_ms * 0.001f);
  // Two-stage high-current S-curve feathering above 58% duty to prevent LDO/ToF sag
  const float torque_scale = (fabsf(current) >= 580.0f) ? 0.38f : 1.0f;
  const float max_step = (max_cap / accel_sec) * dt * torque_scale;
  const float diff = eff_target - current;
  if (fabsf(diff) <= max_step) {
    return eff_target;
  }
  return current + ((diff > 0.0f) ? max_step : -max_step);
}

struct DualRampState {
  float left = 0.0f;
  float right = 0.0f;
  uint32_t left_hold_until_ms = 0;
  uint32_t right_hold_until_ms = 0;
  uint32_t right_stagger_until_ms = 0;
  bool stagger_armed = false;

  void reset() {
    left = 0.0f;
    right = 0.0f;
    left_hold_until_ms = 0;
    right_hold_until_ms = 0;
    right_stagger_until_ms = 0;
    stagger_armed = false;
  }

  void step(float target_left,
            float target_right,
            float max_cap,
            float dt_sec,
            uint32_t now_ms,
            bool req_active_brake,
            bool& out_hw_brake,
            uint8_t brownout_level = 0u) {
    float eff_cap = max_cap;
    float accel_ms = static_cast<float>(RoverConfig::DRV_SOFT_START_RAMP_MS);
    applyBrownoutThrottle(eff_cap, accel_ms, brownout_level);
    const float cl_left = clampFloat(target_left, -eff_cap, eff_cap);
    const float cl_right = clampFloat(target_right, -eff_cap, eff_cap);

    if (req_active_brake) {
      const bool at_speed = (fabsf(left) > 100.0f) || (fabsf(right) > 100.0f);
      if (at_speed) {
        left = 0.0f;
        right = 0.0f;
        left_hold_until_ms = now_ms + RoverConfig::DRV_REVERSE_DEADTIME_MS;
        right_hold_until_ms = now_ms + RoverConfig::DRV_REVERSE_DEADTIME_MS;
        stagger_armed = false;
        out_hw_brake = false;
        return;
      }
      const bool holding = (static_cast<int32_t>(left_hold_until_ms - now_ms) > 0) ||
                           (static_cast<int32_t>(right_hold_until_ms - now_ms) > 0);
      left = 0.0f;
      right = 0.0f;
      stagger_armed = false;
      out_hw_brake = !holding;
      return;
    }

    out_hw_brake = false;
    const bool both_from_zero = (fabsf(left) < 1.0f) && (fabsf(right) < 1.0f);
    const bool both_launching = (fabsf(cl_left) >= 25.0f) && (fabsf(cl_right) >= 25.0f);
    if (both_from_zero && both_launching && !stagger_armed) {
      stagger_armed = true;
      right_stagger_until_ms = now_ms + RoverConfig::DRV_LAUNCH_STAGGER_MS;
    } else if (!both_launching) {
      stagger_armed = false;
    }

    left = rampChannel(left, cl_left, eff_cap, dt_sec, now_ms, left_hold_until_ms, accel_ms);

    float eff_target_right = cl_right;
    if (stagger_armed && static_cast<int32_t>(right_stagger_until_ms - now_ms) > 0) {
      eff_target_right = 0.0f;
    } else if (stagger_armed && static_cast<int32_t>(right_stagger_until_ms - now_ms) <= 0) {
      stagger_armed = false;
    }
    right = rampChannel(right, eff_target_right, eff_cap, dt_sec, now_ms, right_hold_until_ms, accel_ms);

    // Combined dual-motor current ceiling: cap |L| + |R| <= 1.55 * eff_cap so simultaneous
    // full-throttle draw cannot exceed battery C-rate and trip the ESP32 brownout detector.
    const float sum_abs = fabsf(left) + fabsf(right);
    const float dual_budget = eff_cap * 1.55f;
    if (sum_abs > dual_budget && sum_abs > 1.0f) {
      const float k = dual_budget / sum_abs;
      left *= k;
      right *= k;
    }
  }
};

}  // namespace MotorRampMath
