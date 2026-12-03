#pragma once

#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#include "protocol.h"
#include "rover_pins_config.h"

namespace UltrasonicFilter {

inline float clampFloat(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

struct ChannelFilter {
  uint16_t dist_mm = ROVER2WD_TOF_INVALID_MM;
  uint8_t valid_streak = 0;
  uint8_t miss_streak = 0;
  bool detected = false;
  uint32_t last_echo_ms = 0;

  uint16_t raw_ring[3] = {ROVER2WD_TOF_INVALID_MM, ROVER2WD_TOF_INVALID_MM, ROVER2WD_TOF_INVALID_MM};
  uint8_t ring_count = 0;
  uint8_t ring_idx = 0;
  uint16_t prev_raw_mm = ROVER2WD_TOF_INVALID_MM;
  uint16_t prev_med_mm = ROVER2WD_TOF_INVALID_MM;
  uint32_t prev_med_ms = 0;
  uint16_t outlier_pending_mm = 0;
  uint8_t outlier_streak = 0;
  float range_rate_mmps = 0.0f;
  float floor_baseline_mm = 0.0f;
  uint16_t floor_samples = 0;
  bool floor_locked = false;

  void reset() {
    dist_mm = ROVER2WD_TOF_INVALID_MM;
    valid_streak = 0;
    miss_streak = 0;
    detected = false;
    last_echo_ms = 0;
    for (int i = 0; i < 3; ++i) {
      raw_ring[i] = ROVER2WD_TOF_INVALID_MM;
    }
    ring_count = 0;
    ring_idx = 0;
    prev_raw_mm = ROVER2WD_TOF_INVALID_MM;
    prev_med_mm = ROVER2WD_TOF_INVALID_MM;
    prev_med_ms = 0;
    outlier_pending_mm = 0;
    outlier_streak = 0;
    range_rate_mmps = 0.0f;
    floor_baseline_mm = 0.0f;
    floor_samples = 0;
    floor_locked = false;
  }

  static bool isValidPulse(uint32_t since_trig_us, uint32_t width_us) {
    return (since_trig_us <= 35000u) && (width_us >= 120u) && (width_us <= 23500u);
  }

  static float expectedFloorEchoMm(float pitch_deg,
                                   float mount_h_mm = RoverConfig::US_MOUNT_HEIGHT_MM,
                                   float half_cone_deg = RoverConfig::US_HALF_CONE_DEG) {
    const float angle_deg = clampFloat(half_cone_deg + pitch_deg, 8.0f, 38.0f);
    return mount_h_mm / tanf(angle_deg * 0.0174532925f);
  }

  static void sortSmall(uint16_t* arr, int n) {
    for (int i = 1; i < n; ++i) {
      const uint16_t key = arr[i];
      int j = i - 1;
      while (j >= 0 && arr[j] > key) {
        arr[j + 1] = arr[j];
        --j;
      }
      arr[j + 1] = key;
    }
  }

  uint16_t medianMm() const {
    if (ring_count == 0u) {
      return dist_mm;
    }
    uint16_t tmp[3];
    const int n = static_cast<int>(ring_count);
    for (int i = 0; i < n; ++i) {
      tmp[i] = raw_ring[i];
    }
    sortSmall(tmp, n);
    return tmp[n / 2];
  }

  uint16_t madMm() const {
    if (ring_count < 3u) {
      return 0u;
    }
    const uint16_t med = medianMm();
    uint16_t dev[3];
    const int n = static_cast<int>(ring_count);
    for (int i = 0; i < n; ++i) {
      const int d = abs(static_cast<int>(raw_ring[i]) - static_cast<int>(med));
      dev[i] = static_cast<uint16_t>(d);
    }
    sortSmall(dev, n);
    return dev[n / 2];
  }

  void pushRing(uint16_t sample_mm) {
    raw_ring[ring_idx] = sample_mm;
    ring_idx = static_cast<uint8_t>((ring_idx + 1u) % 3u);
    if (ring_count < 3u) {
      ++ring_count;
    }
    prev_raw_mm = sample_mm;
  }

  void onEcho(uint32_t width_us, uint32_t now_ms) {
    if (width_us < 120u || width_us > 23500u) {
      return;
    }
    const uint32_t mm_raw = (width_us * 343u) / 2000u;
    const uint16_t sample_mm = (mm_raw >= ROVER2WD_TOF_INVALID_MM)
                                   ? ROVER2WD_TOF_INVALID_MM
                                   : static_cast<uint16_t>(mm_raw);

    last_echo_ms = now_ms;
    miss_streak = 0u;
    if (valid_streak < 10u) {
      ++valid_streak;
    }

    if (ring_count >= 3u) {
      const uint16_t med = medianMm();
      const uint16_t mad = madMm();
      const int gate = (mad * 3u > 65u) ? static_cast<int>(mad * 3u) : 65;
      const int diff_med = abs(static_cast<int>(sample_mm) - static_cast<int>(med));
      const int diff_prev = (prev_raw_mm < ROVER2WD_TOF_INVALID_MM)
                                ? abs(static_cast<int>(sample_mm) - static_cast<int>(prev_raw_mm))
                                : diff_med;
      if (diff_med > gate && diff_prev > 75) {
        if (outlier_streak > 0u && abs(static_cast<int>(sample_mm) - static_cast<int>(outlier_pending_mm)) <= 50) {
          outlier_streak = 0u;
          pushRing(outlier_pending_mm);
          pushRing(sample_mm);
        } else {
          outlier_pending_mm = sample_mm;
          outlier_streak = 1u;
          return;
        }
      } else {
        outlier_streak = 0u;
        pushRing(sample_mm);
      }
    } else {
      outlier_streak = 0u;
      pushRing(sample_mm);
    }

    if (valid_streak >= 3u) {
      if (ring_count >= 3u && madMm() > 35u) {
        return;
      }
      detected = true;
      const uint16_t med_now = medianMm();
      dist_mm = med_now;
      if (prev_med_ms != 0u && now_ms > prev_med_ms && prev_med_mm < ROVER2WD_TOF_INVALID_MM) {
        const float dt_s = clampFloat(static_cast<float>(now_ms - prev_med_ms) * 0.001f, 0.04f, 0.60f);
        const float inst_rate = clampFloat(
            (static_cast<float>(med_now) - static_cast<float>(prev_med_mm)) / dt_s, -2500.0f, 2500.0f);
        range_rate_mmps = 0.55f * range_rate_mmps + 0.45f * inst_rate;
      }
      prev_med_mm = med_now;
      prev_med_ms = now_ms;
    }
  }

  void checkTimeout(uint32_t now_ms) {
    if (last_echo_ms == 0u) {
      return;
    }
    if ((now_ms - last_echo_ms) >= 450u) {
      dist_mm = ROVER2WD_TOF_INVALID_MM;
      outlier_streak = 0u;
      range_rate_mmps *= 0.5f;
      if (miss_streak < 20u) {
        ++miss_streak;
      }
      if (miss_streak >= 6u) {
        detected = false;
        valid_streak = 0u;
        ring_count = 0u;
        ring_idx = 0u;
        prev_med_ms = 0u;
      }
    }
  }

  void updateFloorBaseline(bool is_stationary, float pitch_deg, bool tof_clear_ahead) {
    if (!is_stationary || !detected || !tof_clear_ahead || dist_mm < 115u || dist_mm > 340u) {
      return;
    }
    const float geom_mm = expectedFloorEchoMm(pitch_deg);
    const float val = static_cast<float>(dist_mm);
    if (val < (geom_mm - 55.0f) || val > (geom_mm + 95.0f)) {
      return;
    }
    if (!floor_locked && floor_samples == 0u) {
      floor_baseline_mm = val;
      floor_samples = 1u;
    } else {
      floor_baseline_mm = 0.85f * floor_baseline_mm + 0.15f * val;
      if (floor_samples < 50u) {
        ++floor_samples;
      }
    }
    if (floor_samples >= 4u) {
      floor_locked = true;
    }
  }

  bool isFloorClutter(float pitch_deg) const {
    if (!detected || dist_mm < RoverConfig::FRONT_US_HARD_STOP_MM || dist_mm > 420u) {
      return false;
    }
    const float ref_floor = floor_locked ? floor_baseline_mm : expectedFloorEchoMm(pitch_deg);
    const float d = static_cast<float>(dist_mm);
    return (d >= (ref_floor - 45.0f)) && (d <= (ref_floor + 80.0f)) && (range_rate_mmps > -45.0f);
  }
};

inline bool evaluateFrontBlock(const ChannelFilter& f,
                               bool tof_ok,
                               uint16_t tof_min_front_mm,
                               uint16_t stop_mm,
                               float pitch_deg,
                               int16_t cmd_fwd_pm) {
  if (!f.detected || f.dist_mm >= stop_mm) {
    return false;
  }
  if (f.dist_mm < RoverConfig::FRONT_US_HARD_STOP_MM) {
    if (tof_ok && tof_min_front_mm >= 450u && f.dist_mm >= 65u) {
      return (f.valid_streak >= 4u) && (f.range_rate_mmps < -55.0f);
    }
    return true;
  }
  if (tof_ok && tof_min_front_mm < static_cast<uint16_t>(stop_mm + 180u)) {
    return true;
  }
  const float ref_floor = f.floor_locked ? f.floor_baseline_mm : ChannelFilter::expectedFloorEchoMm(pitch_deg);
  const float d = static_cast<float>(f.dist_mm);
  if (d >= (ref_floor - 45.0f) && d <= (ref_floor + 80.0f)) {
    return (cmd_fwd_pm > 80) && (f.range_rate_mmps < -65.0f);
  }
  if (d < (ref_floor - 45.0f)) {
    return (d < (ref_floor - 65.0f)) || ((cmd_fwd_pm > 80) && (f.range_rate_mmps < -35.0f));
  }
  return false;
}

inline bool evaluateRearBlock(const ChannelFilter& r,
                              bool rear_guard_enabled,
                              uint16_t stop_mm,
                              float pitch_deg,
                              int16_t cmd_fwd_pm) {
  if (!rear_guard_enabled || !r.detected || r.dist_mm >= stop_mm) {
    return false;
  }
  if (r.dist_mm < RoverConfig::REAR_US_HARD_STOP_MM) {
    return true;
  }
  const float ref_floor = r.floor_locked ? r.floor_baseline_mm : ChannelFilter::expectedFloorEchoMm(-pitch_deg);
  const float d = static_cast<float>(r.dist_mm);
  if (d >= (ref_floor - 45.0f) && d <= (ref_floor + 80.0f)) {
    return (cmd_fwd_pm < -80) && (r.range_rate_mmps < -65.0f);
  }
  if (d < (ref_floor - 45.0f)) {
    return (d < (ref_floor - 65.0f)) || ((cmd_fwd_pm < -80) && (r.range_rate_mmps < -35.0f));
  }
  return false;
}

struct PingScheduler {
  uint32_t last_ping_ms = 0;
  uint8_t next_channel = 0;  // 0 = Front (0 deg), 1 = Rear (180 deg)

  void reset() {
    last_ping_ms = 0;
    next_channel = 0;
  }

  // Alternates Front and Rear every 50 ms -> 10 Hz per sensor with zero acoustic crosstalk.
  bool pollNextChannel(uint32_t now_ms, uint8_t& out_channel) {
    if (last_ping_ms != 0u && (now_ms - last_ping_ms) < 50u) {
      return false;
    }
    last_ping_ms = now_ms;
    out_channel = next_channel;
    next_channel = (next_channel == 0u) ? 1u : 0u;
    return true;
  }
};

}  // namespace UltrasonicFilter
