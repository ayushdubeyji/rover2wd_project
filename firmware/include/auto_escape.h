#pragma once

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "local_map_2d.h"
#include "protocol.h"
#include "rover_pins_config.h"

namespace AutoEscape {

static constexpr float PI_F = 3.14159265359f;
static constexpr float TWO_PI_F = 6.28318530718f;
static constexpr float GRAVITY_MPS2 = 9.80665f;

inline float wrapPi(float a) {
  while (a > PI_F) a -= TWO_PI_F;
  while (a < -PI_F) a += TWO_PI_F;
  return a;
}

inline float clampF(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

inline int16_t clampPm(float v) {
  if (v < -1000.0f) return -1000;
  if (v > 1000.0f) return 1000;
  return static_cast<int16_t>(lroundf(v));
}

struct CasterStuckMonitor {
  float vib_ema = 0.0f;
  float prev_ax = 0.0f;
  float prev_ay = 0.0f;
  float prev_gz = 0.0f;
  bool has_prev_imu = false;

  uint16_t ref_col_mm[8] = {0};
  uint16_t ref_front_us_mm = ROVER2WD_TOF_INVALID_MM;
  uint16_t ref_rear_us_mm = ROVER2WD_TOF_INVALID_MM;
  bool ref_front_us_ok = false;
  bool ref_rear_us_ok = false;

  float ref_yaw_rad = 0.0f;
  float last_yaw_rad = 0.0f;
  bool has_last_yaw = false;
  float yaw_spin_accum_rad = 0.0f;
  float a_lin_x_dc = 0.0f;
  bool a_lin_dc_init = false;
  float ckpt_x_m = 0.0f;
  float ckpt_y_m = 0.0f;
  float enc_travel_accum_m = 0.0f;
  float imu_dv_x_accum = 0.0f;
  float yaw_innov_ema = 0.0f;

  uint32_t window_start_ms = 0;
  bool window_armed = false;
  bool slip_suspected = false;

  bool isSlipSuspected() const {
    return slip_suspected;
  }

  void resetWindow() {
    window_start_ms = 0;
    window_armed = false;
    slip_suspected = false;
    has_last_yaw = false;
    yaw_spin_accum_rad = 0.0f;
    enc_travel_accum_m = 0.0f;
    imu_dv_x_accum = 0.0f;
    yaw_innov_ema = 0.0f;
  }

  void reset() {
    vib_ema = 0.0f;
    prev_ax = 0.0f;
    prev_ay = 0.0f;
    prev_gz = 0.0f;
    has_prev_imu = false;
    a_lin_x_dc = 0.0f;
    a_lin_dc_init = false;
    ref_front_us_mm = ROVER2WD_TOF_INVALID_MM;
    ref_rear_us_mm = ROVER2WD_TOF_INVALID_MM;
    ref_front_us_ok = false;
    ref_rear_us_ok = false;
    ref_yaw_rad = 0.0f;
    last_yaw_rad = 0.0f;
    has_last_yaw = false;
    yaw_spin_accum_rad = 0.0f;
    ckpt_x_m = 0.0f;
    ckpt_y_m = 0.0f;
    memset(ref_col_mm, 0, sizeof(ref_col_mm));
    resetWindow();
  }

  void armWindow(uint32_t now_ms,
                 float odom_x_m,
                 float odom_y_m,
                 float odom_yaw_rad,
                 bool tof_alive,
                 const uint16_t col_min_mm[8],
                 bool front_us_ok,
                 uint16_t front_us_mm,
                 bool rear_us_ok,
                 uint16_t rear_us_mm) {
    window_start_ms = now_ms;
    ref_yaw_rad = odom_yaw_rad;
    last_yaw_rad = odom_yaw_rad;
    has_last_yaw = true;
    yaw_spin_accum_rad = 0.0f;
    ckpt_x_m = odom_x_m;
    ckpt_y_m = odom_y_m;
    enc_travel_accum_m = 0.0f;
    imu_dv_x_accum = 0.0f;
    yaw_innov_ema = 0.0f;
    ref_front_us_ok = front_us_ok;
    ref_front_us_mm = front_us_mm;
    ref_rear_us_ok = rear_us_ok;
    ref_rear_us_mm = rear_us_mm;
    if (tof_alive && col_min_mm != nullptr) {
      memcpy(ref_col_mm, col_min_mm, sizeof(ref_col_mm));
    } else {
      for (int c = 0; c < 8; ++c) ref_col_mm[c] = ROVER2WD_TOF_INVALID_MM;
    }
    window_armed = true;
  }

  bool update(uint32_t now_ms,
              float dt_sec,
              bool imu_ok,
              float ax,
              float ay,
              float gz,
              float qw,
              float qx,
              float qy,
              float qz,
              float odom_x_m,
              float odom_y_m,
              float odom_yaw_rad,
              int16_t applied_left,
              int16_t applied_right,
              bool ever_saw_enc_ticks,
              bool dual_enc_healthy,
              float linear_vel_mps,
              float ds_center_m,
              float omega_enc_radps,
              bool tof_alive,
              const uint16_t col_min_mm[8],
              bool front_us_ok,
              uint16_t front_us_mm,
              bool rear_us_ok,
              uint16_t rear_us_mm,
              bool& out_rollback,
              float& out_ckpt_x_m,
              float& out_ckpt_y_m) {
    out_rollback = false;
    out_ckpt_x_m = odom_x_m;
    out_ckpt_y_m = odom_y_m;

    float a_lin_x = 0.0f;
    if (imu_ok) {
      if (has_prev_imu) {
        const float d_vib = fabsf(ax - prev_ax) + fabsf(ay - prev_ay) + 2.0f * fabsf(gz - prev_gz);
        vib_ema = 0.80f * vib_ema + 0.20f * d_vib;
      }
      prev_ax = ax;
      prev_ay = ay;
      prev_gz = gz;
      has_prev_imu = true;

      const float grav_x = GRAVITY_MPS2 * 2.0f * (qx * qz - qw * qy);
      const float raw_lin_x = ax - grav_x;
      if (!a_lin_dc_init) {
        a_lin_x_dc = raw_lin_x;
        a_lin_dc_init = true;
      } else {
        a_lin_x_dc = 0.96f * a_lin_x_dc + 0.04f * raw_lin_x;
      }
      a_lin_x = raw_lin_x - a_lin_x_dc;
    }

    const float mean_drive = 0.5f * fabsf(static_cast<float>(applied_left + applied_right));
    const float diff_drive = fabsf(static_cast<float>(applied_right - applied_left));
    const bool intended_straight =
        ((applied_left > 170 && applied_right > 170) || (applied_left < -170 && applied_right < -170)) &&
        (diff_drive <= 280.0f);
    const bool intended_pivot = (diff_drive >= 300.0f) && (mean_drive <= 200.0f);
    const bool driving_strongly = (mean_drive > 220.0f) || (diff_drive > 300.0f);

    if (!driving_strongly) {
      resetWindow();
      return false;
    }

    if (!window_armed) {
      armWindow(now_ms, odom_x_m, odom_y_m, odom_yaw_rad,
                tof_alive, col_min_mm, front_us_ok, front_us_mm, rear_us_ok, rear_us_mm);
      return false;
    }

    enc_travel_accum_m += fabsf(ds_center_m);
    if (has_last_yaw) {
      yaw_spin_accum_rad += fabsf(wrapPi(odom_yaw_rad - last_yaw_rad));
    }
    last_yaw_rad = odom_yaw_rad;
    has_last_yaw = true;

    if (imu_ok) {
      imu_dv_x_accum += a_lin_x * dt_sec;
      if (dual_enc_healthy) {
        const float innov = fabsf(omega_enc_radps - gz);
        yaw_innov_ema = 0.75f * yaw_innov_ema + 0.25f * innov;
      }
    }

    // Only reset translational comparison baselines during INTENTIONAL pivot turns (not jammed-caster straight spins!)
    const float net_yaw_change = fabsf(wrapPi(odom_yaw_rad - ref_yaw_rad));
    const bool uncommanded_straight_spin =
        intended_straight && imu_ok && ((net_yaw_change >= 0.22f) || (yaw_spin_accum_rad >= 0.28f));

    if (!intended_straight && (net_yaw_change >= 0.16f)) {
      armWindow(now_ms, odom_x_m, odom_y_m, odom_yaw_rad,
                tof_alive, col_min_mm, front_us_ok, front_us_mm, rear_us_ok, rear_us_mm);
      return false;
    }

    const uint32_t win_elapsed = now_ms - window_start_ms;
    if (win_elapsed < 220u) {
      return false;
    }

    uint16_t col_deltas[8];
    uint8_t valid_cols = 0;
    if (tof_alive && col_min_mm != nullptr) {
      for (int c = 0; c < 8; ++c) {
        if (col_min_mm[c] < ROVER2WD_TOF_INVALID_MM && ref_col_mm[c] < ROVER2WD_TOF_INVALID_MM) {
          const uint16_t d = (col_min_mm[c] > ref_col_mm[c])
                                 ? static_cast<uint16_t>(col_min_mm[c] - ref_col_mm[c])
                                 : static_cast<uint16_t>(ref_col_mm[c] - col_min_mm[c]);
          col_deltas[valid_cols++] = d;
        }
      }
    }
    uint16_t median_col_delta = 65535u;
    if (valid_cols >= 2u) {
      for (uint8_t i = 1; i < valid_cols; ++i) {
        const uint16_t key = col_deltas[i];
        int j = static_cast<int>(i) - 1;
        while (j >= 0 && col_deltas[j] > key) {
          col_deltas[j + 1] = col_deltas[j];
          --j;
        }
        col_deltas[j + 1] = key;
      }
      median_col_delta = col_deltas[valid_cols / 2u];
    }

    const bool tof_stationary = tof_alive && (valid_cols >= 2u) && (median_col_delta < 35u);
    const bool front_us_stationary =
        (!front_us_ok || !ref_front_us_ok) ||
        (abs(static_cast<int>(front_us_mm) - static_cast<int>(ref_front_us_mm)) < 25);
    const bool rear_us_stationary =
        (!rear_us_ok || !ref_rear_us_ok) ||
        (abs(static_cast<int>(rear_us_mm) - static_cast<int>(ref_rear_us_mm)) < 25);
    const bool sensors_stationary = tof_stationary && front_us_stationary && rear_us_stationary;
    const bool us_stationary = front_us_stationary && rear_us_stationary;

    // Early 220ms zero-slip freeze: halt phantom on-screen odometry immediately when wheels spin or caster pirouettes in place
    const bool early_tof_freeze =
        tof_alive && (valid_cols >= 2u) && (median_col_delta < 30u) && us_stationary &&
        ((enc_travel_accum_m >= 0.04f) || (yaw_innov_ema > 0.40f));
    const bool early_open_freeze =
        (valid_cols < 2u) && us_stationary && (vib_ema > 0.55f) &&
        (fabsf(imu_dv_x_accum) < 0.12f) && ((enc_travel_accum_m >= 0.04f) || (yaw_innov_ema > 0.40f));
    slip_suspected = early_tof_freeze || early_open_freeze || uncommanded_straight_spin;

    if (win_elapsed < 450u) {
      return false;
    }

    const bool locked_enc_stall = ever_saw_enc_ticks && !intended_pivot && (fabsf(linear_vel_mps) < 0.04f);
    const bool pivot_wedged = intended_pivot && imu_ok && (fabsf(gz) < 0.22f) && (net_yaw_change < 0.12f);
    const bool wheel_slip_travel = ever_saw_enc_ticks && (enc_travel_accum_m >= 0.08f) &&
                                   (fabsf(imu_dv_x_accum) < 0.10f);
    const bool yaw_slip = dual_enc_healthy && (yaw_innov_ema > 0.45f);
    const bool imu_vib_slip = (vib_ema > 0.45f);
    const bool closed_room_slip = sensors_stationary && (imu_vib_slip || wheel_slip_travel || yaw_slip);
    const bool open_room_slip = (valid_cols < 2u) && us_stationary &&
                                (yaw_slip || (wheel_slip_travel && vib_ema > 0.40f));
    const bool slip_or_vib_stuck = closed_room_slip || open_room_slip || uncommanded_straight_spin || pivot_wedged;

    if (locked_enc_stall || slip_or_vib_stuck) {
      out_rollback = true;
      out_ckpt_x_m = ckpt_x_m;
      out_ckpt_y_m = ckpt_y_m;
      resetWindow();
      return true;
    }

    armWindow(now_ms, odom_x_m, odom_y_m, odom_yaw_rad,
              tof_alive, col_min_mm, front_us_ok, front_us_mm, rear_us_ok, rear_us_mm);
    return false;
  }
};

enum class Phase : uint8_t {
  NONE = 0,
  COAST,
  REVERSE,
  PIVOT,
  SCAN_360,
  TURN_TO_BEST
};

struct Input {
  uint32_t now_ms;
  float dt_sec;
  bool imu_ok;
  bool enc_alive;
  float odom_x_m;
  float odom_y_m;
  float odom_yaw_rad;
  float linear_vel_mps;
  float angular_vel_radps;
  int16_t applied_left_permille;
  int16_t applied_right_permille;
  uint16_t min_front_mm;
  uint16_t left_clear_mm;
  uint16_t right_clear_mm;
  uint16_t stop_mm;
  float max_cap;
  bool rear_ok;
  uint16_t rear_mm;
  bool rear_blocked;
  bool caster_stuck;
  LocalMap2D* map;
};

struct State {
  Phase phase = Phase::NONE;
  uint32_t phase_start_ms = 0;
  float pivot_start_yaw = 0.0f;
  float target_yaw_rad = 0.0f;
  float scan_accum_rad = 0.0f;
  float scan_last_yaw = 0.0f;
  bool turn_ccw = true;
  bool scan_after_reverse = false;
  bool caster_unwedge_rev = false;
  uint32_t reverse_duration_ms = RoverConfig::SCURVE_REVERSE_ESCAPE_MS;
  uint32_t stall_since_ms = 0;
  uint32_t rev_stall_since_ms = 0;
  uint32_t rot_stall_since_ms = 0;
  uint32_t last_escape_ms = 0;
  uint32_t clean_drive_since_ms = 0;
  uint32_t cooldown_until_ms = 0;
  float min_pivot_turn_rad = 1.00f;
  uint8_t repeat_count = 0;

  void reset() {
    phase = Phase::NONE;
    phase_start_ms = 0;
    pivot_start_yaw = 0.0f;
    target_yaw_rad = 0.0f;
    scan_accum_rad = 0.0f;
    scan_last_yaw = 0.0f;
    turn_ccw = true;
    scan_after_reverse = false;
    caster_unwedge_rev = false;
    reverse_duration_ms = RoverConfig::SCURVE_REVERSE_ESCAPE_MS;
    stall_since_ms = 0;
    rev_stall_since_ms = 0;
    rot_stall_since_ms = 0;
    last_escape_ms = 0;
    clean_drive_since_ms = 0;
    cooldown_until_ms = 0;
    min_pivot_turn_rad = 1.00f;
    repeat_count = 0;
  }

  bool isCoasting() const {
    return phase == Phase::COAST;
  }

  void startScan360(const Input& in) {
    phase = Phase::SCAN_360;
    phase_start_ms = in.now_ms;
    scan_accum_rad = 0.0f;
    scan_last_yaw = in.odom_yaw_rad;
    rot_stall_since_ms = 0;
  }

  bool step(const Input& in, int16_t& out_left, int16_t& out_right, bool& out_brake) {
    out_left = 0;
    out_right = 0;
    out_brake = false;

    const bool rear_tight = in.rear_blocked ||
                            (in.rear_ok && in.rear_mm < RoverConfig::REAR_GUARD_CLEAR_MIN_MM);
    const bool sides_tight =
        (in.left_clear_mm < static_cast<uint16_t>(in.stop_mm + 120u)) &&
        (in.right_clear_mm < static_cast<uint16_t>(in.stop_mm + 120u));

    if (phase == Phase::NONE) {
      const float mean_drive = 0.5f * fabsf(static_cast<float>(in.applied_left_permille + in.applied_right_permille));
      const float diff_drive = fabsf(static_cast<float>(in.applied_right_permille - in.applied_left_permille));
      const bool fwd_or_curve_drive =
          (mean_drive > 190.0f) ||
          (abs(in.applied_left_permille) > 250 && abs(in.applied_right_permille) > 80) ||
          (abs(in.applied_right_permille) > 250 && abs(in.applied_left_permille) > 80);
      const bool enc_stalled = in.enc_alive && fwd_or_curve_drive &&
                               (fabsf(in.linear_vel_mps) < 0.030f) &&
                               (fabsf(in.angular_vel_radps) < 0.14f);
      const bool turn_stalled = in.imu_ok && (diff_drive > 300.0f) &&
                                (fabsf(in.angular_vel_radps) < 0.09f);

      if (enc_stalled || turn_stalled) {
        if (stall_since_ms == 0) stall_since_ms = in.now_ms;
      } else {
        stall_since_ms = 0;
      }

      const bool stall_in_cooldown = (cooldown_until_ms != 0u) &&
                                     (static_cast<int32_t>(cooldown_until_ms - in.now_ms) > 0);
      const bool stall_tripped =
          !stall_in_cooldown &&
          (stall_since_ms != 0) && ((in.now_ms - stall_since_ms) >= RoverConfig::SCURVE_STALL_DETECT_MS);
      const bool front_blocked = (in.min_front_mm < in.stop_mm);

      if (front_blocked || stall_tripped || in.caster_stuck) {
        if (last_escape_ms != 0 && (in.now_ms - last_escape_ms) <= 7500u) {
          if (repeat_count < 10u) ++repeat_count;
        } else {
          repeat_count = 1;
        }
        last_escape_ms = in.now_ms;
        stall_since_ms = 0;
        rev_stall_since_ms = 0;
        clean_drive_since_ms = 0;
        if (in.map != nullptr) {
          const CorridorScoreResult assessed =
              in.map->scoreBestCorridor(in.odom_x_m, in.odom_y_m, in.odom_yaw_rad, 0.35f);
          if (assessed.found_clear && fabsf(wrapPi(assessed.best_yaw_rad - in.odom_yaw_rad)) > 0.25f) {
            turn_ccw = (wrapPi(assessed.best_yaw_rad - in.odom_yaw_rad) >= 0.0f);
          } else {
            turn_ccw = (in.left_clear_mm >= in.right_clear_mm);
          }
        } else {
          turn_ccw = (in.left_clear_mm >= in.right_clear_mm);
        }

        if (in.caster_stuck) {
          if (in.map != nullptr) {
            in.map->markVirtualHazardAhead(in.odom_x_m, in.odom_y_m, in.odom_yaw_rad, 0.16f);
            in.map->markVirtualHazardAhead(in.odom_x_m, in.odom_y_m, in.odom_yaw_rad, 0.24f);
          }
          scan_after_reverse = (repeat_count >= 2u);
          caster_unwedge_rev = true;
          min_pivot_turn_rad = 1.35f;
          reverse_duration_ms = 450u;
          phase = Phase::COAST;
          phase_start_ms = in.now_ms;
          out_left = 0;
          out_right = 0;
          out_brake = false;
          return true;
        } else if (repeat_count >= 2u || (sides_tight && rear_tight)) {
          scan_after_reverse = false;
          caster_unwedge_rev = false;
          min_pivot_turn_rad = 1.00f;
          startScan360(in);
        } else if (!rear_tight) {
          scan_after_reverse = false;
          caster_unwedge_rev = false;
          min_pivot_turn_rad = 1.00f;
          reverse_duration_ms = RoverConfig::SCURVE_REVERSE_ESCAPE_MS;
          phase = Phase::REVERSE;
          phase_start_ms = in.now_ms;
        } else {
          scan_after_reverse = false;
          caster_unwedge_rev = false;
          min_pivot_turn_rad = 1.00f;
          phase = Phase::PIVOT;
          phase_start_ms = in.now_ms;
          pivot_start_yaw = in.odom_yaw_rad;
        }
      } else {
        if (fwd_or_curve_drive && !enc_stalled) {
          if (clean_drive_since_ms == 0) clean_drive_since_ms = in.now_ms;
          if ((in.now_ms - clean_drive_since_ms) >= 2500u) {
            repeat_count = 0;
          }
        } else {
          clean_drive_since_ms = 0;
        }
        return false;
      }
    }

    if (phase == Phase::COAST) {
      if ((in.now_ms - phase_start_ms) < 120u) {
        out_left = 0;
        out_right = 0;
        out_brake = false;
        return true;
      }
      if (!rear_tight) {
        phase = Phase::REVERSE;
        phase_start_ms = in.now_ms;
      } else if (scan_after_reverse) {
        scan_after_reverse = false;
        caster_unwedge_rev = false;
        startScan360(in);
      } else {
        caster_unwedge_rev = false;
        phase = Phase::PIVOT;
        phase_start_ms = in.now_ms;
        pivot_start_yaw = in.odom_yaw_rad;
      }
    }

    if (phase == Phase::REVERSE) {
      const bool rev_driving = (in.applied_left_permille < -180 && in.applied_right_permille < -180);
      const bool rev_stalled = in.enc_alive && rev_driving &&
                               (fabsf(in.linear_vel_mps) < 0.025f) &&
                               (fabsf(in.angular_vel_radps) < 0.12f);
      if (rev_stalled) {
        if (rev_stall_since_ms == 0) rev_stall_since_ms = in.now_ms;
      } else {
        rev_stall_since_ms = 0;
      }
      const bool rev_stall_tripped =
          (rev_stall_since_ms != 0) && ((in.now_ms - rev_stall_since_ms) >= 320u);
      const uint32_t rev_elapsed = in.now_ms - phase_start_ms;
      const bool front_opened = !caster_unwedge_rev && (rev_elapsed >= 180u) &&
                                (in.min_front_mm > static_cast<uint16_t>(in.stop_mm + 220u));
      if (in.rear_blocked || rev_stall_tripped || front_opened ||
          rev_elapsed >= reverse_duration_ms) {
        const bool was_caster_unwedge = caster_unwedge_rev;
        caster_unwedge_rev = false;
        if (scan_after_reverse || (rev_stall_tripped && repeat_count >= 2u)) {
          scan_after_reverse = false;
          startScan360(in);
        } else {
          if (was_caster_unwedge && in.map != nullptr) {
            const CorridorScoreResult reassess =
                in.map->scoreBestCorridor(in.odom_x_m, in.odom_y_m, in.odom_yaw_rad, 0.35f);
            if (reassess.found_clear && fabsf(wrapPi(reassess.best_yaw_rad - in.odom_yaw_rad)) > 0.20f) {
              turn_ccw = (wrapPi(reassess.best_yaw_rad - in.odom_yaw_rad) >= 0.0f);
            }
          }
          phase = Phase::PIVOT;
          phase_start_ms = in.now_ms;
          pivot_start_yaw = in.odom_yaw_rad;
          rot_stall_since_ms = 0;
        }
        out_brake = in.rear_blocked;
      } else {
        const float rev_base = fminf(420.0f, in.max_cap);
        const float osc = caster_unwedge_rev ? ((((rev_elapsed / 140u) & 1u) != 0u) ? 55.0f : -55.0f) : 0.0f;
        out_left = clampPm(-(rev_base + osc));
        out_right = clampPm(-(rev_base - osc));
        return true;
      }
    }

    if (phase == Phase::PIVOT) {
      const uint32_t elapsed = in.now_ms - phase_start_ms;
      const float turned_rad = in.imu_ok
                                   ? fabsf(wrapPi(in.odom_yaw_rad - pivot_start_yaw))
                                   : (2.2f * 0.001f * static_cast<float>(elapsed));
      const bool enough_angle = (turned_rad >= min_pivot_turn_rad) &&
                                (in.min_front_mm > static_cast<uint16_t>(in.stop_mm + 180u));
      const bool min_time = elapsed >= 220u;

      const bool rot_stalled = in.imu_ok && (elapsed >= 200u) &&
                               (abs(in.applied_right_permille - in.applied_left_permille) > 300) &&
                               (fabsf(in.angular_vel_radps) < 0.08f);
      if (rot_stalled) {
        if (rot_stall_since_ms == 0) rot_stall_since_ms = in.now_ms;
      } else {
        rot_stall_since_ms = 0;
      }
      const bool rot_stall_tripped =
          (rot_stall_since_ms != 0) && ((in.now_ms - rot_stall_since_ms) >= 350u);

      if (min_time && enough_angle) {
        phase = Phase::NONE;
        cooldown_until_ms = in.now_ms + 350u;
        return false;
      }
      if (elapsed >= 1050u || rot_stall_tripped) {
        if (rot_stall_tripped) turn_ccw = !turn_ccw;
        startScan360(in);
      } else {
        const int16_t piv = clampPm(fminf(450.0f, in.max_cap));
        out_left = turn_ccw ? static_cast<int16_t>(-piv) : piv;
        out_right = turn_ccw ? piv : static_cast<int16_t>(-piv);
        return true;
      }
    }

    if (phase == Phase::SCAN_360) {
      const uint32_t elapsed = in.now_ms - phase_start_ms;
      const float yaw_step = (in.imu_ok || in.enc_alive)
                                 ? fabsf(wrapPi(in.odom_yaw_rad - scan_last_yaw))
                                 : (1.9f * in.dt_sec);
      scan_last_yaw = in.odom_yaw_rad;
      scan_accum_rad += yaw_step;

      const bool rot_stalled = in.imu_ok && (elapsed >= 250u) &&
                               (abs(in.applied_right_permille - in.applied_left_permille) > 250) &&
                               (fabsf(in.angular_vel_radps) < 0.07f);
      if (rot_stalled) {
        if (rot_stall_since_ms == 0) rot_stall_since_ms = in.now_ms;
        if ((in.now_ms - rot_stall_since_ms) >= 400u) {
          turn_ccw = !turn_ccw;
          rot_stall_since_ms = 0;
        }
      } else {
        rot_stall_since_ms = 0;
      }

      if (scan_accum_rad >= TWO_PI_F || elapsed >= 7500u) {
        if (in.map != nullptr) {
          const CorridorScoreResult best =
              in.map->scoreBestCorridor(in.odom_x_m, in.odom_y_m, in.odom_yaw_rad, 0.30f);
          target_yaw_rad = best.found_clear
                               ? best.best_yaw_rad
                               : wrapPi(in.odom_yaw_rad + (turn_ccw ? 2.1f : -2.1f));
        } else {
          target_yaw_rad = wrapPi(in.odom_yaw_rad + (turn_ccw ? 2.1f : -2.1f));
        }
        phase = Phase::TURN_TO_BEST;
        phase_start_ms = in.now_ms;
      } else {
        const int16_t spin = clampPm(fminf(380.0f, in.max_cap));
        out_left = turn_ccw ? static_cast<int16_t>(-spin) : spin;
        out_right = turn_ccw ? spin : static_cast<int16_t>(-spin);
        return true;
      }
    }

    if (phase == Phase::TURN_TO_BEST) {
      const uint32_t elapsed = in.now_ms - phase_start_ms;
      const float yaw_err = wrapPi(target_yaw_rad - in.odom_yaw_rad);
      const bool aligned = (fabsf(yaw_err) <= 0.14f) &&
                           (in.min_front_mm >= in.stop_mm);
      if (aligned || elapsed >= 2400u) {
        phase = Phase::NONE;
        cooldown_until_ms = in.now_ms + 350u;
        repeat_count = 0;
        return false;
      }
      const float mag = clampF(fabsf(yaw_err) * 450.0f, 260.0f, fminf(460.0f, in.max_cap));
      const int16_t piv = clampPm(mag);
      if (yaw_err >= 0.0f) {
        out_left = static_cast<int16_t>(-piv);
        out_right = piv;
      } else {
        out_left = piv;
        out_right = static_cast<int16_t>(-piv);
      }
      return true;
    }

    return false;
  }
};

}  // namespace AutoEscape
