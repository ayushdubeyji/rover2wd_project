#pragma once

#include <math.h>
#include <stdint.h>

#include "bio_nav.h"
#include "local_map_2d.h"

namespace AnimalBehavior {

enum class Mood : uint8_t {
  FORAGE_ROAM = 0,
  SNIFF_SCAN = 1,
  CURIOUS_APPROACH = 2,
  HAPPY_WIGGLE = 3,
  STARTLE_HOP = 4,
  REAR_FLINCH = 5,
  PICKED_UP_FREEZE = 6,
  REST_NAP = 7
};

inline const char* moodName(Mood m) {
  switch (m) {
    case Mood::FORAGE_ROAM: return "FORAGE";
    case Mood::SNIFF_SCAN: return "SNIFF";
    case Mood::CURIOUS_APPROACH: return "CURIOUS";
    case Mood::HAPPY_WIGGLE: return "WIGGLE";
    case Mood::STARTLE_HOP: return "STARTLE";
    case Mood::REAR_FLINCH: return "REAR_FLINCH";
    case Mood::PICKED_UP_FREEZE: return "PICKED_UP";
    case Mood::REST_NAP: return "NAP";
    default: return "FORAGE";
  }
}

struct Input {
  uint32_t now_ms = 0;
  float dt_sec = 0.01f;
  bool tof_ok = false;
  uint16_t col_min_mm[8] = {4000u, 4000u, 4000u, 4000u, 4000u, 4000u, 4000u, 4000u};
  uint16_t min_front_mm = 4000u;
  uint16_t left_clear_mm = 4000u;
  uint16_t right_clear_mm = 4000u;
  bool front_us_blocked = false;
  bool rear_ok = false;
  uint16_t rear_mm = 4000u;
  bool rear_blocked = false;
  bool imu_ok = false;
  float ax = 0.0f;
  float ay = 0.0f;
  float az = 9.80665f;
  float roll_deg = 0.0f;
  float pitch_deg = 0.0f;
  float yaw_rad = 0.0f;
  float gz_radps = 0.0f;
  float odom_x_m = 0.0f;
  float odom_y_m = 0.0f;
  uint16_t stop_mm = 250u;
  float max_cap_pm = 480.0f;
  float scurve_kp = 0.85f;
  const LocalMap2D* map = nullptr;
};

struct Output {
  int16_t left_pm = 0;
  int16_t right_pm = 0;
  bool active_brake = false;
  Mood mood = Mood::FORAGE_ROAM;
  float curiosity = 0.55f;
  float caution = 0.15f;
  float energy = 0.85f;
};

struct State {
  Mood mood = Mood::FORAGE_ROAM;
  uint32_t mood_start_ms = 0;
  uint32_t last_sniff_ms = 0;
  uint32_t next_sniff_interval_ms = 6000u;
  uint32_t rear_cooldown_until_ms = 0;
  uint32_t tilt_over_since_ms = 0;
  uint32_t tilt_level_since_ms = 0;
  uint32_t rng = 0x5A17C3E1u;

  float curiosity = 0.55f;
  float caution = 0.15f;
  float energy = 0.85f;
  float boredom = 0.0f;
  float target_col = 3.5f;
  bool has_motion_target = false;
  float startle_dir = 1.0f;
  float sniff_dir = 1.0f;
  float rear_turn_accum = 0.0f;
  float prev_yaw = 0.0f;
  bool has_prev_yaw = false;
  float phase = 0.0f;

  uint16_t prev_col_mm[8] = {4000u, 4000u, 4000u, 4000u, 4000u, 4000u, 4000u, 4000u};
  uint16_t prev_front_mm = 4000u;
  bool has_prev_tof = false;
  float front_closing_mmps = 0.0f;

  void reset(uint32_t now_ms = 0u) {
    mood = Mood::FORAGE_ROAM;
    mood_start_ms = now_ms;
    last_sniff_ms = now_ms;
    next_sniff_interval_ms = 6000u;
    rear_cooldown_until_ms = 0u;
    tilt_over_since_ms = 0u;
    tilt_level_since_ms = 0u;
    curiosity = 0.55f;
    caution = 0.15f;
    energy = 0.85f;
    boredom = 0.0f;
    target_col = 3.5f;
    has_motion_target = false;
    startle_dir = 1.0f;
    sniff_dir = 1.0f;
    rear_turn_accum = 0.0f;
    prev_yaw = 0.0f;
    has_prev_yaw = false;
    phase = 0.0f;
    for (int i = 0; i < 8; ++i) prev_col_mm[i] = 4000u;
    prev_front_mm = 4000u;
    has_prev_tof = false;
    front_closing_mmps = 0.0f;
  }

  uint32_t nextRand() {
    uint32_t x = rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng = (x == 0u) ? 0x13579BDFu : x;
    return rng;
  }

  void enterMood(Mood next, uint32_t now_ms) {
    mood = next;
    mood_start_ms = now_ms;
  }

  static void clampDifferential(float left_req, float right_req, float cap, int16_t& out_l, int16_t& out_r) {
    out_l = BioNav::clampPm(BioNav::clampF(left_req, -cap, cap));
    out_r = BioNav::clampPm(BioNav::clampF(right_req, -cap, cap));
  }

  Output step(const Input& in, BioNav::State& bio_nav) {
    const float dt = BioNav::clampF(in.dt_sec, 0.002f, 0.050f);
    const float cap = BioNav::clampF(in.max_cap_pm, 120.0f, 480.0f);
    if (mood_start_ms == 0u && in.now_ms != 0u) {
      mood_start_ms = in.now_ms;
      last_sniff_ms = in.now_ms;
    }

    // Detect moving targets and looming front approach across 8 ToF columns
    bool motion_now = false;
    if (in.tof_ok) {
      if (has_prev_tof) {
        const float raw_close = (static_cast<float>(prev_front_mm) - static_cast<float>(in.min_front_mm)) / dt;
        front_closing_mmps = 0.65f * front_closing_mmps + 0.35f * BioNav::clampF(raw_close, -1500.0f, 3000.0f);
        float w_sum = 0.0f;
        float c_sum = 0.0f;
        for (int c = 0; c < 8; ++c) {
          const uint16_t cur = in.col_min_mm[c];
          const uint16_t prv = prev_col_mm[c];
          if (cur < 1300u && prv < 1800u) {
            const int diff = static_cast<int>(prv) - static_cast<int>(cur);
            if (diff >= 110 || diff <= -110) {
              const float w = 1.0f / fmaxf(0.25f, cur * 0.001f);
              w_sum += w;
              c_sum += w * static_cast<float>(c);
            }
          }
          prev_col_mm[c] = cur;
        }
        if (w_sum > 0.0f) {
          target_col = BioNav::clampF(c_sum / w_sum, 0.0f, 7.0f);
          has_motion_target = true;
          motion_now = true;
          curiosity = BioNav::clampF(curiosity + 0.16f, 0.0f, 1.0f);
        }
      } else {
        for (int c = 0; c < 8; ++c) prev_col_mm[c] = in.col_min_mm[c];
        has_prev_tof = true;
      }
      prev_front_mm = in.min_front_mm;
    } else {
      front_closing_mmps *= 0.85f;
    }

    // 1. Picked-up / steep tilt freeze reflex (highest safety priority)
    const bool steep_tilt = in.imu_ok && (fabsf(in.roll_deg) > 26.0f || fabsf(in.pitch_deg) > 26.0f);
    if (steep_tilt) {
      if (tilt_over_since_ms == 0u) tilt_over_since_ms = in.now_ms;
      tilt_level_since_ms = 0u;
      if ((in.now_ms - tilt_over_since_ms) >= 180u && mood != Mood::PICKED_UP_FREEZE) {
        enterMood(Mood::PICKED_UP_FREEZE, in.now_ms);
      }
    } else {
      tilt_over_since_ms = 0u;
      if (mood == Mood::PICKED_UP_FREEZE) {
        const bool level_now = !in.imu_ok || (fabsf(in.roll_deg) < 16.0f && fabsf(in.pitch_deg) < 16.0f);
        if (level_now) {
          if (tilt_level_since_ms == 0u) tilt_level_since_ms = in.now_ms;
          if ((in.now_ms - tilt_level_since_ms) >= 450u) {
            tilt_level_since_ms = 0u;
            enterMood(Mood::SNIFF_SCAN, in.now_ms);
            last_sniff_ms = in.now_ms;
          }
        } else {
          tilt_level_since_ms = 0u;
        }
      }
    }

    // 2. Drive decay & energy modulation
    caution = BioNav::clampF(caution - dt * 0.08f, 0.05f, 1.0f);
    curiosity = BioNav::clampF(curiosity + (0.55f - curiosity) * dt * 0.10f, 0.10f, 1.0f);
    if (mood == Mood::REST_NAP) {
      energy = BioNav::clampF(energy + dt * 0.20f, 0.0f, 1.0f);
    } else {
      energy = BioNav::clampF(energy - dt * 0.015f, 0.0f, 1.0f);
    }

    const float accel_mag = in.imu_ok ? sqrtf(in.ax * in.ax + in.ay * in.ay + in.az * in.az) : 9.80665f;
    const bool imu_bump = in.imu_ok && fabsf(accel_mag - 9.80665f) > 4.2f;
    const bool loom_alert = in.tof_ok && (front_closing_mmps > 450.0f) && (in.min_front_mm < 520u);
    const bool front_close = (in.tof_ok && in.min_front_mm < 200u) || in.front_us_blocked;
    const bool rear_approach = in.rear_ok && (in.rear_mm < 280u) && (in.now_ms >= rear_cooldown_until_ms);

    // Track yaw for REAR_FLINCH turn progress
    float d_yaw_abs = 0.0f;
    if (in.imu_ok) {
      if (has_prev_yaw) d_yaw_abs = fabsf(BioNav::wrapPi(in.yaw_rad - prev_yaw));
      prev_yaw = in.yaw_rad;
      has_prev_yaw = true;
    } else {
      has_prev_yaw = false;
    }

    // 3. Sensory reflex interrupts (when not frozen)
    if (mood != Mood::PICKED_UP_FREEZE) {
      if ((loom_alert || front_close || imu_bump) && mood != Mood::STARTLE_HOP) {
        enterMood(Mood::STARTLE_HOP, in.now_ms);
        caution = BioNav::clampF(caution + 0.45f, 0.0f, 1.0f);
        startle_dir = (in.left_clear_mm >= in.right_clear_mm) ? 1.0f : -1.0f;
        has_motion_target = false;
      } else if (rear_approach && mood != Mood::STARTLE_HOP && mood != Mood::REAR_FLINCH) {
        enterMood(Mood::REAR_FLINCH, in.now_ms);
        rear_cooldown_until_ms = in.now_ms + 3500u;
        rear_turn_accum = 0.0f;
        startle_dir = ((nextRand() & 1u) != 0u) ? 1.0f : -1.0f;
        caution = BioNav::clampF(caution + 0.25f, 0.0f, 1.0f);
      }
    }

    // 4. Execute state behavior
    Output out{};
    const uint32_t elapsed = in.now_ms - mood_start_ms;

    switch (mood) {
      case Mood::PICKED_UP_FREEZE: {
        out.left_pm = 0;
        out.right_pm = 0;
        out.active_brake = false;
        break;
      }

      case Mood::STARTLE_HOP: {
        if (elapsed < 360u) {
          if (in.rear_blocked) {
            out.left_pm = 0;
            out.right_pm = 0;
            out.active_brake = true;
          } else {
            const float hop = -fminf(360.0f, cap);
            clampDifferential(hop, hop, cap, out.left_pm, out.right_pm);
          }
        } else if (elapsed < 820u) {
          const float piv = fminf(360.0f, cap) * startle_dir;
          clampDifferential(-piv, piv, cap, out.left_pm, out.right_pm);
        } else if (elapsed < 1080u) {
          out.left_pm = 0;
          out.right_pm = 0;
        } else {
          enterMood(Mood::FORAGE_ROAM, in.now_ms);
          bio_nav.reset();
        }
        break;
      }

      case Mood::REAR_FLINCH: {
        rear_turn_accum += in.imu_ok ? d_yaw_abs : (1.9f * dt);
        if (rear_turn_accum < 2.4f && elapsed < 1350u) {
          const float sp = fminf(360.0f, cap) * startle_dir;
          clampDifferential(-sp, sp, cap, out.left_pm, out.right_pm);
        } else {
          enterMood(Mood::SNIFF_SCAN, in.now_ms);
          last_sniff_ms = in.now_ms;
          sniff_dir = -startle_dir;
        }
        break;
      }

      case Mood::HAPPY_WIGGLE: {
        if (elapsed < 1200u) {
          // 3 x 400ms half-periods cleanly clear 160ms DRV8833 reversal deadtime
          const float dir = ((elapsed / 400u) % 2u == 0u) ? 1.0f : -1.0f;
          const float wag = fminf(340.0f, cap) * dir;
          clampDifferential(wag, -wag, cap, out.left_pm, out.right_pm);
        } else {
          energy = BioNav::clampF(energy - 0.10f, 0.0f, 1.0f);
          boredom = 0.0f;
          has_motion_target = false;
          enterMood(Mood::FORAGE_ROAM, in.now_ms);
          bio_nav.reset();
        }
        break;
      }

      case Mood::CURIOUS_APPROACH: {
        if (!in.tof_ok || in.min_front_mm >= 1450u || elapsed > 3600u) {
          has_motion_target = false;
          enterMood(Mood::FORAGE_ROAM, in.now_ms);
          break;
        }
        if (in.front_us_blocked || in.min_front_mm <= 380u) {
          if (in.min_front_mm <= 280u || in.front_us_blocked) {
            out.left_pm = 0;
            out.right_pm = 0;
            out.active_brake = true;
          }
          enterMood(Mood::HAPPY_WIGGLE, in.now_ms);
          break;
        }
        const float fwd = fminf(270.0f + 70.0f * energy, cap);
        const float bias = (3.5f - target_col) * 75.0f;
        clampDifferential(fwd - bias, fwd + bias, cap, out.left_pm, out.right_pm);
        break;
      }

      case Mood::SNIFF_SCAN: {
        if (elapsed < 400u) {
          const float p = fminf(300.0f, cap) * sniff_dir;
          clampDifferential(-p, p, cap, out.left_pm, out.right_pm);
        } else if (elapsed < 800u) {
          const float p = fminf(300.0f, cap) * sniff_dir;
          clampDifferential(p, -p, cap, out.left_pm, out.right_pm);
        } else if (elapsed < 1200u) {
          const float pick = (in.left_clear_mm >= in.right_clear_mm) ? 1.0f : -1.0f;
          const float p = fminf(310.0f, cap) * pick;
          clampDifferential(-p, p, cap, out.left_pm, out.right_pm);
        } else {
          last_sniff_ms = in.now_ms;
          next_sniff_interval_ms = 5500u + (nextRand() % 3001u);
          enterMood(Mood::FORAGE_ROAM, in.now_ms);
        }
        break;
      }

      case Mood::REST_NAP: {
        if (motion_now) {
          enterMood(Mood::CURIOUS_APPROACH, in.now_ms);
          break;
        }
        if (elapsed >= 4500u || energy >= 0.85f) {
          energy = fmaxf(energy, 0.72f);
          last_sniff_ms = in.now_ms;
          enterMood(Mood::SNIFF_SCAN, in.now_ms);
          break;
        }
        out.left_pm = 0;
        out.right_pm = 0;
        out.active_brake = false;
        break;
      }

      case Mood::FORAGE_ROAM:
      default: {
        if (energy < 0.20f) {
          enterMood(Mood::REST_NAP, in.now_ms);
          out.left_pm = 0;
          out.right_pm = 0;
          break;
        }
        if (has_motion_target && caution < 0.55f && in.tof_ok &&
            in.min_front_mm > 360u && in.min_front_mm < 1150u) {
          enterMood(Mood::CURIOUS_APPROACH, in.now_ms);
          break;
        }
        if ((in.now_ms - last_sniff_ms) >= next_sniff_interval_ms) {
          sniff_dir = ((nextRand() & 1u) != 0u) ? 1.0f : -1.0f;
          enterMood(Mood::SNIFF_SCAN, in.now_ms);
          break;
        }

        phase += dt * (BioNav::TWO_PI_F * 0.45f);
        if (phase > BioNav::TWO_PI_F) phase -= BioNav::TWO_PI_F;

        BioNav::Input bi{};
        bi.now_ms = in.now_ms;
        bi.dt_sec = dt;
        bi.base_fwd_pm = fminf(350.0f + 90.0f * energy, cap);
        bi.user_ccw_bias_pm = sinf(phase) * 65.0f;
        bi.max_cap_pm = cap;
        bi.scurve_kp = in.scurve_kp;
        bi.stop_mm = in.stop_mm;
        for (int c = 0; c < 8; ++c) bi.col_min_mm[c] = in.col_min_mm[c];
        bi.min_front_mm = in.min_front_mm;
        bi.left_clear_mm = in.left_clear_mm;
        bi.right_clear_mm = in.right_clear_mm;
        bi.imu_ok = in.imu_ok;
        bi.yaw_rad = in.yaw_rad;
        bi.gz_radps = in.gz_radps;
        bi.odom_x_m = in.odom_x_m;
        bi.odom_y_m = in.odom_y_m;
        bi.allow_curiosity = true;
        bi.map = in.map;
        const BioNav::Output bo = bio_nav.step(bi);
        clampDifferential(static_cast<float>(bo.left_pm), static_cast<float>(bo.right_pm),
                          cap, out.left_pm, out.right_pm);
        break;
      }
    }

    out.mood = mood;
    out.curiosity = curiosity;
    out.caution = caution;
    out.energy = energy;
    return out;
  }
};

}  // namespace AnimalBehavior
