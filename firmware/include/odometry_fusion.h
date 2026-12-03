#pragma once

#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#include "protocol.h"

namespace OdometryFusion {

static constexpr float PI_F = 3.14159265359f;
static constexpr float TWO_PI_F = 6.28318530718f;

inline float wrapPi(float angle) {
  while (angle > PI_F) angle -= TWO_PI_F;
  while (angle < -PI_F) angle += TWO_PI_F;
  return angle;
}

inline float clampFloat(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

struct Input {
  float dt_sec = 0.01f;
  int32_t d_left_ticks = 0;
  int32_t d_right_ticks = 0;
  float meters_per_tick = 0.01021f;
  float wheel_sep_m = 0.136f;
  int16_t applied_left_pm = 0;
  int16_t applied_right_pm = 0;
  bool single_enc_flag = false;
  bool imu_ok = false;
  float imu_yaw_rad = 0.0f;
  float gyro_z_radps = 0.0f;
  float accel_x_mps2 = 0.0f;
  float accel_y_mps2 = 0.0f;
  bool tof_ok = false;
  uint16_t tof_min_front_mm = ROVER2WD_TOF_INVALID_MM;
  bool external_slip_freeze = false;
};

struct Output {
  float ds_center_m = 0.0f;
  float d_yaw_rad = 0.0f;
  float odom_yaw_rad = 0.0f;
  float angular_vel_radps = 0.0f;
  float omega_enc_radps = 0.0f;
  bool left_fault = false;
  bool right_fault = false;
  bool both_fault = false;
  uint8_t active_tier = 1u;  // 1=dual_enc, 2=single_enc_gyro, 3=imu_tof_pwm_fallback
  bool motion_frozen = false;
};

struct State {
  uint32_t total_ticks = 0;
  bool ever_saw_ticks = false;
  bool left_seen = false;
  bool right_seen = false;
  bool left_fault = false;
  bool right_fault = false;
  uint16_t left_drive_ms = 0;
  uint16_t right_drive_ms = 0;

  float odom_yaw_rad = 0.0f;
  float angular_vel_radps = 0.0f;
  float accel_dc_x = 0.0f;
  float accel_dc_y = 0.0f;
  float accel_hp_ema = 0.0f;
  bool accel_init = false;

  uint16_t prev_tof_mm = ROVER2WD_TOF_INVALID_MM;
  bool has_prev_tof = false;
  float tof_vel_ema = 0.0f;

  void reset() {
    total_ticks = 0;
    ever_saw_ticks = false;
    left_seen = false;
    right_seen = false;
    left_fault = false;
    right_fault = false;
    left_drive_ms = 0;
    right_drive_ms = 0;
    odom_yaw_rad = 0.0f;
    angular_vel_radps = 0.0f;
    accel_dc_x = 0.0f;
    accel_dc_y = 0.0f;
    accel_hp_ema = 0.0f;
    accel_init = false;
    prev_tof_mm = ROVER2WD_TOF_INVALID_MM;
    has_prev_tof = false;
    tof_vel_ema = 0.0f;
  }

  Output step(const Input& in) {
    Output out{};
    const float dt = clampFloat(in.dt_sec, 0.001f, 0.050f);
    const uint16_t dt_ms = static_cast<uint16_t>(lroundf(dt * 1000.0f));
    const float wheel_sep = fmaxf(0.05f, in.wheel_sep_m);

    if (!accel_init) {
      accel_dc_x = in.accel_x_mps2;
      accel_dc_y = in.accel_y_mps2;
      accel_init = true;
    } else {
      accel_dc_x = 0.92f * accel_dc_x + 0.08f * in.accel_x_mps2;
      accel_dc_y = 0.92f * accel_dc_y + 0.08f * in.accel_y_mps2;
    }
    const float hp_mag = hypotf(in.accel_x_mps2 - accel_dc_x, in.accel_y_mps2 - accel_dc_y);
    accel_hp_ema = 0.70f * accel_hp_ema + 0.30f * hp_mag;

    const int32_t abs_dl = abs(in.d_left_ticks);
    const int32_t abs_dr = abs(in.d_right_ticks);
    total_ticks += static_cast<uint32_t>(abs_dl + abs_dr);
    if (total_ticks >= 2u) {
      ever_saw_ticks = true;
    }

    if (in.d_left_ticks != 0) {
      left_seen = true;
      left_fault = false;
      left_drive_ms = 0u;
    }
    if (in.d_right_ticks != 0) {
      right_seen = true;
      right_fault = false;
      right_drive_ms = 0u;
    }

    const bool imu_motion_hint = in.imu_ok && ((fabsf(in.gyro_z_radps) > 0.25f) || (accel_hp_ema > 0.35f));

    if (abs(in.applied_left_pm) > 240 && in.d_left_ticks == 0) {
      if (left_drive_ms < 2000u) left_drive_ms = static_cast<uint16_t>(left_drive_ms + dt_ms);
      if (left_drive_ms >= 420u && (abs_dr >= 4 || imu_motion_hint)) {
        left_fault = true;
      }
    } else {
      left_drive_ms = 0u;
    }

    if (abs(in.applied_right_pm) > 240 && in.d_right_ticks == 0) {
      if (right_drive_ms < 2000u) right_drive_ms = static_cast<uint16_t>(right_drive_ms + dt_ms);
      if (right_drive_ms >= 420u && (abs_dl >= 4 || imu_motion_hint)) {
        right_fault = true;
      }
    } else {
      right_drive_ms = 0u;
    }

    const bool left_ok = left_seen && !left_fault;
    const bool right_ok = right_seen && !right_fault;
    const bool dual_ok = ever_saw_ticks && !in.single_enc_flag && left_ok && right_ok;
    const bool single_ok = ever_saw_ticks && !dual_ok && (left_ok || right_ok);

    float tof_v = 0.0f;
    bool tof_v_valid = false;
    if (in.tof_ok && in.tof_min_front_mm >= 180u && in.tof_min_front_mm <= 2500u) {
      if (has_prev_tof) {
        const float raw_v = -static_cast<float>(static_cast<int32_t>(in.tof_min_front_mm) -
                                                static_cast<int32_t>(prev_tof_mm)) *
                            0.001f / dt;
        tof_vel_ema = 0.65f * tof_vel_ema + 0.35f * clampFloat(raw_v, -1.2f, 1.2f);
        tof_v = tof_vel_ema;
        tof_v_valid = true;
      }
      prev_tof_mm = in.tof_min_front_mm;
      has_prev_tof = true;
    } else {
      has_prev_tof = false;
      tof_vel_ema = 0.0f;
    }

    const float ds_left = static_cast<float>(in.d_left_ticks) * in.meters_per_tick;
    const float ds_right = static_cast<float>(in.d_right_ticks) * in.meters_per_tick;

    float d_yaw = 0.0f;
    if (in.imu_ok) {
      const float new_yaw = wrapPi(in.imu_yaw_rad);
      d_yaw = wrapPi(new_yaw - odom_yaw_rad);
      odom_yaw_rad = new_yaw;
      angular_vel_radps = in.gyro_z_radps;
    } else if (dual_ok) {
      d_yaw = (ds_right - ds_left) / wheel_sep;
      odom_yaw_rad = wrapPi(odom_yaw_rad + d_yaw);
      angular_vel_radps = 0.75f * angular_vel_radps + 0.25f * (d_yaw / dt);
    } else if (!ever_saw_ticks) {
      const float est_vl = (static_cast<float>(in.applied_left_pm) / 1000.0f) * 0.44f;
      const float est_vr = (static_cast<float>(in.applied_right_pm) / 1000.0f) * 0.44f;
      d_yaw = ((est_vr - est_vl) / wheel_sep) * dt;
      odom_yaw_rad = wrapPi(odom_yaw_rad + d_yaw);
      angular_vel_radps = 0.75f * angular_vel_radps + 0.25f * (d_yaw / dt);
    } else {
      d_yaw = 0.0f;
      angular_vel_radps *= 0.8f;
    }

    const float omega_enc = dual_ok ? ((ds_right - ds_left) / (wheel_sep * dt)) : angular_vel_radps;
    float ds_center = 0.0f;

    if (dual_ok) {
      out.active_tier = 1u;
      ds_center = 0.5f * (ds_left + ds_right);
      if (in.imu_ok && fabsf(omega_enc - in.gyro_z_radps) > 0.9f) {
        ds_center *= 0.25f;
      }
    } else if (single_ok) {
      out.active_tier = 2u;
      if (left_ok && !right_ok) {
        ds_center = ds_left + 0.5f * wheel_sep * d_yaw;
      } else {
        ds_center = ds_right - 0.5f * wheel_sep * d_yaw;
      }
    } else {
      out.active_tier = 3u;
      const float avg_pm = 0.5f * static_cast<float>(in.applied_left_pm + in.applied_right_pm);
      const float v_pwm = (fabsf(avg_pm) >= 180.0f) ? ((avg_pm / 1000.0f) * 0.44f) : 0.0f;
      const bool imu_moving = (accel_hp_ema > 0.22f) || (fabsf(in.gyro_z_radps) > 0.12f);
      const bool tof_moving = tof_v_valid && (fabsf(tof_v) > 0.03f);
      if (in.imu_ok && !imu_moving && !tof_moving) {
        ds_center = 0.0f;
        out.motion_frozen = true;
      } else if (tof_v_valid && (!in.imu_ok || fabsf(in.gyro_z_radps) < 0.35f) &&
                 ((v_pwm >= 0.0f && tof_v >= -0.02f) || (v_pwm <= 0.0f && tof_v <= 0.02f))) {
        ds_center = (0.45f * tof_v + 0.55f * v_pwm) * dt;
      } else {
        ds_center = v_pwm * dt;
      }
    }

    out.ds_center_m = ds_center;
    if (in.external_slip_freeze) {
      out.ds_center_m = 0.0f;
      out.motion_frozen = true;
    }
    out.d_yaw_rad = d_yaw;
    out.odom_yaw_rad = odom_yaw_rad;
    out.angular_vel_radps = angular_vel_radps;
    out.omega_enc_radps = omega_enc;
    out.left_fault = left_fault;
    out.right_fault = right_fault;
    out.both_fault = left_fault && right_fault;
    return out;
  }
};

}  // namespace OdometryFusion