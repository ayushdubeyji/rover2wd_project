#pragma once

#include <math.h>
#include <stdint.h>

#include "local_map_2d.h"
#include "protocol.h"
#include "rover_pins_config.h"

namespace BioNav {

static constexpr float PI_F = 3.14159265359f;
static constexpr float TWO_PI_F = 6.28318530718f;

enum class Gait : uint8_t {
  FORAGE_CRUISE = 0,
  PROWL_WEAVE = 1,
  CURIOUS_INSPECT = 2
};

inline float clampF(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

inline float wrapPi(float a) {
  while (a > PI_F) a -= TWO_PI_F;
  while (a < -PI_F) a += TWO_PI_F;
  return a;
}

inline int16_t clampPm(float v) {
  if (v < -1000.0f) return -1000;
  if (v > 1000.0f) return 1000;
  return static_cast<int16_t>(lroundf(v));
}

struct Input {
  uint32_t now_ms = 0;
  float dt_sec = 0.01f;
  float base_fwd_pm = 480.0f;
  float user_ccw_bias_pm = 0.0f;
  float max_cap_pm = 580.0f;
  float scurve_kp = 0.85f;
  uint16_t stop_mm = 250u;
  uint16_t col_min_mm[8] = {2000u, 2000u, 2000u, 2000u, 2000u, 2000u, 2000u, 2000u};
  uint16_t min_front_mm = 2000u;
  uint16_t left_clear_mm = 2000u;
  uint16_t right_clear_mm = 2000u;
  bool imu_ok = false;
  float yaw_rad = 0.0f;
  float gz_radps = 0.0f;
  float odom_x_m = 0.0f;
  float odom_y_m = 0.0f;
  bool allow_curiosity = true;
  const LocalMap2D* map = nullptr;
};

struct Output {
  int16_t left_pm = 0;
  int16_t right_pm = 0;
  float target_yaw_rate = 0.0f;
  Gait gait = Gait::FORAGE_CRUISE;
};

struct State {
  float col_ema_mm[8] = {1800.0f, 1800.0f, 1800.0f, 1800.0f, 1800.0f, 1800.0f, 1800.0f, 1800.0f};
  float front_ema_mm = 1800.0f;
  float prev_front_ema_mm = 1800.0f;
  bool ema_init = false;

  float fwd_ema = 0.0f;
  float ccw_ema = 0.0f;

  // Animal turn-commitment hysteresis (prevents left-right dithering around corners)
  float commit_dir = 0.0f;
  uint32_t commit_until_ms = 0;

  // Organic foraging sweep + spatial curiosity
  float forage_phase = 0.0f;
  uint32_t last_map_eval_ms = 0;
  float map_curiosity_yaw = 0.0f;
  bool has_map_curiosity = false;
  uint32_t inspect_until_ms = 0;

  void reset() {
    for (int i = 0; i < 8; ++i) col_ema_mm[i] = 1800.0f;
    front_ema_mm = 1800.0f;
    prev_front_ema_mm = 1800.0f;
    ema_init = false;
    fwd_ema = 0.0f;
    ccw_ema = 0.0f;
    commit_dir = 0.0f;
    commit_until_ms = 0;
    forage_phase = 0.0f;
    last_map_eval_ms = 0;
    map_curiosity_yaw = 0.0f;
    has_map_curiosity = false;
    inspect_until_ms = 0;
  }

  Output step(const Input& in) {
    Output out{};
    const float dt = clampF(in.dt_sec, 0.002f, 0.050f);

    // 1. Whisker EMA smoothing eliminates 15Hz ToF frame jitter (fast attack, smooth release)
    const float raw_front = clampF(static_cast<float>(in.min_front_mm), 60.0f, 2600.0f);
    if (!ema_init) {
      for (int c = 0; c < 8; ++c) {
        col_ema_mm[c] = clampF(static_cast<float>(in.col_min_mm[c]), 60.0f, 2600.0f);
      }
      front_ema_mm = raw_front;
      prev_front_ema_mm = raw_front;
      ema_init = true;
    } else {
      for (int c = 0; c < 8; ++c) {
        const float rc = clampF(static_cast<float>(in.col_min_mm[c]), 60.0f, 2600.0f);
        const float a = (rc < col_ema_mm[c]) ? 0.52f : 0.36f;
        col_ema_mm[c] = (1.0f - a) * col_ema_mm[c] + a * rc;
      }
      const float af = (raw_front < front_ema_mm) ? 0.55f : 0.32f;
      prev_front_ema_mm = front_ema_mm;
      front_ema_mm = (1.0f - af) * front_ema_mm + af * raw_front;
    }

    if (in.allow_curiosity && (front_ema_mm - prev_front_ema_mm) > 260.0f &&
        front_ema_mm > 900.0f && in.now_ms > (inspect_until_ms + 3000u)) {
      inspect_until_ms = in.now_ms + 180u;
    }

    // 2. Follow-The-Gap safety-bubbled polar clearance field across 8 sectors
    const float stop_f = static_cast<float>(in.stop_mm);
    const float bubble_mm = stop_f + 150.0f;
    float eff_col[8];
    for (int c = 0; c < 8; ++c) eff_col[c] = col_ema_mm[c];
    for (int c = 0; c < 8; ++c) {
      if (col_ema_mm[c] < bubble_mm) {
        if (c > 0 && eff_col[c - 1] > col_ema_mm[c] + 80.0f) eff_col[c - 1] = col_ema_mm[c] + 80.0f;
        if (c < 7 && eff_col[c + 1] > col_ema_mm[c] + 80.0f) eff_col[c + 1] = col_ema_mm[c] + 80.0f;
      }
    }

    if (in.allow_curiosity && in.map != nullptr &&
        (last_map_eval_ms == 0u || (in.now_ms - last_map_eval_ms) >= 320u)) {
      last_map_eval_ms = in.now_ms;
      const CorridorScoreResult nov = in.map->scoreBestCorridor(in.odom_x_m, in.odom_y_m, in.yaw_rad, 0.45f);
      if (nov.found_clear) {
        map_curiosity_yaw = nov.best_yaw_rad;
        has_map_curiosity = true;
      } else {
        has_map_curiosity = false;
      }
    }

    const float caution_f = static_cast<float>(RoverConfig::SCURVE_CAUTION_SLOW_MM);
    const float cruise_f = static_cast<float>(RoverConfig::SCURVE_CLEAR_CRUISE_MM);
    const float obs_prox = clampF((cruise_f - front_ema_mm) / fmaxf(120.0f, cruise_f - stop_f), 0.0f, 1.0f);

    float best_score = -1e9f;
    float best_sector_norm = 0.0f;
    const bool commit_active = (commit_dir != 0.0f) && (in.now_ms < commit_until_ms);

    for (int w = 0; w <= 5; ++w) {
      const float d0 = eff_col[w];
      const float d1 = eff_col[w + 1];
      const float d2 = eff_col[w + 2];
      const float d_min = fminf(d0, fminf(d1, d2));
      const float d_mean = (d0 + d1 + d2) * (1.0f / 3.0f);
      const float center_c = static_cast<float>(w) + 1.0f;
      const float sector_dir = (3.5f - center_c) / 2.5f;  // +1 left (CCW), -1 right (CW)
      const float center_pen = fabsf(sector_dir) * 45.0f;
      const float commit_bonus = (commit_active && (sector_dir * commit_dir > 0.0f)) ? 140.0f : 0.0f;
      const float score = 0.62f * d_min + 0.38f * d_mean + commit_bonus - center_pen;
      if (score > best_score) {
        best_score = score;
        best_sector_norm = sector_dir;
      }
    }

    if (front_ema_mm < 720.0f) {
      if (!commit_active) {
        const float left_sum = eff_col[0] + eff_col[1] + eff_col[2];
        const float right_sum = eff_col[5] + eff_col[6] + eff_col[7];
        commit_dir = (left_sum >= right_sum) ? 1.0f : -1.0f;
        commit_until_ms = in.now_ms + 900u;
      }
    } else if (front_ema_mm > 1050.0f) {
      commit_dir = 0.0f;
      commit_until_ms = 0u;
    }

    // 3. Continuous steering synthesis: FTG + flanks + spatial curiosity + user bias
    const float left_flank = fminf(static_cast<float>(in.left_clear_mm), 1800.0f);
    const float right_flank = fminf(static_cast<float>(in.right_clear_mm), 1800.0f);
    const float w_flank = clampF(in.scurve_kp * (left_flank - right_flank) * 0.0018f, -2.0f, 2.0f);
    const float w_gap = best_sector_norm * (1.25f + 1.35f * obs_prox);

    float w_curiosity = 0.0f;
    if (in.allow_curiosity) {
      forage_phase += dt * 0.85f;
      if (forage_phase > TWO_PI_F) forage_phase -= TWO_PI_F;
      const float open_weight = 1.0f - obs_prox;
      if (has_map_curiosity) {
        const float yaw_err = wrapPi(map_curiosity_yaw - in.yaw_rad);
        w_curiosity = clampF(yaw_err * 0.75f, -0.85f, 0.85f) * (0.35f + 0.65f * open_weight);
      }
      w_curiosity += sinf(forage_phase) * 0.14f * open_weight * open_weight;
    }

    const float w_user = (in.user_ccw_bias_pm / fmaxf(200.0f, in.max_cap_pm)) * 2.0f;
    float w_ref = (0.55f * w_gap + 0.45f * w_flank) * (0.30f + 0.70f * obs_prox) +
                  w_curiosity * (1.0f - 0.65f * obs_prox) +
                  w_user * (1.0f - 0.45f * obs_prox);
    if (commit_active && front_ema_mm < caution_f && fabsf(w_ref) < 0.55f) {
      w_ref = commit_dir * 0.85f;
    }
    w_ref = clampF(w_ref, -2.6f, 2.6f);
    out.target_yaw_rate = w_ref;

    // 4. Animal Gait & Continuous Cubic Speed-Curvature Modulation
    const float t_speed = clampF((front_ema_mm - stop_f) / fmaxf(120.0f, cruise_f - stop_f), 0.0f, 1.0f);
    const float smooth_t = t_speed * t_speed * (3.0f - 2.0f * t_speed);
    float speed_scale = 0.56f + 0.44f * smooth_t;
    const float curve_slow = 1.0f - 0.22f * clampF(fabsf(w_ref) / 2.6f, 0.0f, 1.0f);

    if (in.now_ms < inspect_until_ms) {
      out.gait = Gait::CURIOUS_INSPECT;
      speed_scale *= 0.84f;
    } else if (obs_prox > 0.35f) {
      out.gait = Gait::PROWL_WEAVE;
    } else {
      out.gait = Gait::FORAGE_CRUISE;
    }

    const float raw_fwd = clampF(in.base_fwd_pm * speed_scale * curve_slow, 0.0f, in.max_cap_pm);
    float raw_ccw = 0.0f;
    if (in.imu_ok) {
      const float g_scale = clampF(in.max_cap_pm / 600.0f, 0.60f, 1.15f);
      raw_ccw = clampF((w_ref * 135.0f + (w_ref - in.gz_radps) * 62.0f) * g_scale,
                       -0.72f * in.max_cap_pm, 0.72f * in.max_cap_pm);
    } else {
      raw_ccw = clampF(w_ref * 180.0f, -0.68f * in.max_cap_pm, 0.68f * in.max_cap_pm);
    }

    // 5. Critically damped output smoothing
    const float alpha_fwd = clampF(dt * 12.0f, 0.08f, 0.40f);
    const float alpha_ccw = clampF(dt * 15.0f, 0.10f, 0.48f);
    fwd_ema += (raw_fwd - fwd_ema) * alpha_fwd;
    ccw_ema += (raw_ccw - ccw_ema) * alpha_ccw;

    float left_cmd = fwd_ema - ccw_ema;
    float right_cmd = fwd_ema + ccw_ema;

    // 6. Anti-hiccup non-zero-crossing forward arc guarantee
    const bool allow_in_place_reverse_wheel = (front_ema_mm < (stop_f + 70.0f));
    if (!allow_in_place_reverse_wheel && fwd_ema >= 150.0f) {
      const float min_inner = 110.0f;
      if (left_cmd < min_inner) {
        const float shift = min_inner - left_cmd;
        left_cmd = min_inner;
        right_cmd = fminf(in.max_cap_pm, right_cmd + shift * 0.55f);
      }
      if (right_cmd < min_inner) {
        const float shift = min_inner - right_cmd;
        right_cmd = min_inner;
        left_cmd = fminf(in.max_cap_pm, left_cmd + shift * 0.55f);
      }
    }

    out.left_pm = clampPm(clampF(left_cmd, -in.max_cap_pm, in.max_cap_pm));
    out.right_pm = clampPm(clampF(right_cmd, -in.max_cap_pm, in.max_cap_pm));
    return out;
  }
};

}  // namespace BioNav
