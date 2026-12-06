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
  const float scale = clampFloat(1.0f - 0.16f * static_cast<float>(lvl), 0.48f, 1.0f);
  max_cap = fmaxf(400.0f, max_cap * scale);
  accel_ramp_ms = clampFloat(accel_ramp_ms + 130.0f * static_cast<float>(lvl),
                             static_cast<float>(RoverConfig::DRV_SOFT_START_RAMP_MS), 800.0f);
}

inline float applyBackEmfEnvelope(float eff_cap, float wheel_speed_mps, uint8_t brownout_level) {
  if (wheel_speed_mps < 0.0f) {
    return eff_cap;
  }
  const float stall_safe = (brownout_level > 0u) ? 520.0f : 590.0f;
  const float bemf_frac = clampFloat(fabsf(wheel_speed_mps) / 0.50f, 0.0f, 1.0f);
  return fminf(eff_cap, stall_safe + bemf_frac * fmaxf(0.0f, eff_cap - stall_safe));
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
  const float torque_scale = (fabsf(current) >= 560.0f) ? 0.50f : 1.0f;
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
            uint8_t brownout_level = 0u,
            float wheel_speed_mps = -1.0f) {
    float eff_cap = max_cap;
    float accel_ms = static_cast<float>(RoverConfig::DRV_SOFT_START_RAMP_MS);
    applyBrownoutThrottle(eff_cap, accel_ms, brownout_level);
    const float bemf_cap = applyBackEmfEnvelope(eff_cap, wheel_speed_mps, brownout_level);
    const float cl_left = clampFloat(target_left, -bemf_cap, bemf_cap);
    const float cl_right = clampFloat(target_right, -bemf_cap, bemf_cap);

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

    const float sum_abs = fabsf(left) + fabsf(right);
    float dual_budget = eff_cap * ((brownout_level > 0u) ? 1.45f : 1.86f);
    if (wheel_speed_mps >= 0.0f) {
      const float bemf_frac = clampFloat(fabsf(wheel_speed_mps) / 0.50f, 0.0f, 1.0f);
      const float stall_dual = (brownout_level > 0u) ? 960.0f : 1140.0f;
      dual_budget = fminf(dual_budget, stall_dual + 560.0f * bemf_frac);
    }
    if (sum_abs > dual_budget && sum_abs > 1.0f) {
      const float k = dual_budget / sum_abs;
      left *= k;
      right *= k;
    }
  }
};

}  // namespace MotorRampMath
