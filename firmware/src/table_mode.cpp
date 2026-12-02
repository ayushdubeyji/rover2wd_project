#include "table_mode.h"

#include <Arduino.h>
#include <esp_random.h>
#include <math.h>
#include <string.h>

#include "protocol.h"

namespace {

constexpr uint32_t CAL_MS = 1400;
constexpr uint32_t CAL_MIN_FRAMES = 10;
constexpr uint32_t CAL_TIMEOUT_MS = 6000;
constexpr uint16_t SURFACE_MIN_MM = 25;
constexpr uint16_t SURFACE_MAX_MM = 900;
constexpr uint16_t BASE_SPREAD_MM = 30;
constexpr int MIN_BASE_ZONES = 6;
constexpr int TRIGGER_ZONES = 3;
constexpr int INSTANT_ZONES = 8;
constexpr int TRIGGER_FRAMES = 2;
constexpr uint32_t STOP_HOLD_MS = 180;
constexpr float BACKUP_M = 0.075f;
constexpr uint32_t BACKUP_MAX_MS = 900;
constexpr uint32_t TURN_MAX_MS = 6000;
constexpr float TURN_MAX_RAD = 7.0f;
constexpr int CLEAR_FRAMES = 3;
constexpr uint32_t EXTRA_TIME_CAP_MS = 1200;
constexpr float TILT_TRIP_DEG = 8.0f;
constexpr uint32_t TILT_HOLD_MS = 80;
constexpr int32_t FRAME_STALE_MS = 450;
constexpr uint32_t FAULT_RETRY_MS = 2500;
constexpr float PI_F = 3.14159265359f;

struct ZoneStat {
  uint32_t sum;
  uint16_t n;
  uint16_t mn;
  uint16_t mx;
};

ZoneStat g_zone[64];
uint16_t g_base[64];
bool g_base_ok[64];
int g_base_count = 0;

uint8_t g_phase = TableMode::PH_CAL;
uint32_t g_phase_ms = 0;
uint32_t g_cal_frames = 0;
uint32_t g_last_frame = 0;

float g_gx = 0, g_gy = 0, g_gz = 0;
bool g_g_valid = false;
float g_bx = 0, g_by = 0, g_bz = 0;
bool g_b_valid = false;
uint32_t g_tilt_since = 0;

int g_bad_frames = 0;
int g_left_bad = 0;
int g_right_bad = 0;
uint8_t g_last_bad = 0;
uint16_t g_edge_count = 0;
float g_cruise_yaw = 0.0f;
float g_cruise_yaw_i = 0.0f;
bool g_cruise_yaw_armed = false;

bool g_turn_cw = true;
bool g_seen_clear = false;
int g_clear_frames = 0;
float g_turn_accum = 0.0f;
float g_extra_start = 0.0f;
float g_extra_target = 0.0f;
uint32_t g_clear_ms = 0;
float g_last_yaw = 0.0f;
float g_rev_dist = 0.0f;

const char* kNames[] = {"CAL", "CRUISE", "EDGE_STOP", "REVERSE", "TURN", "FAULT"};

float wrapPiLocal(float a) {
  while (a > PI_F) a -= 2.0f * PI_F;
  while (a < -PI_F) a += 2.0f * PI_F;
  return a;
}

void clearCal() {
  memset(g_zone, 0, sizeof(g_zone));
  for (int i = 0; i < 64; ++i) {
    g_zone[i].mn = 0xFFFF;
    g_base_ok[i] = false;
  }
  g_base_count = 0;
  g_cal_frames = 0;
  g_b_valid = false;
}

void enterPhase(uint8_t p, uint32_t now_ms) {
  g_phase = p;
  g_phase_ms = now_ms;
  if (p != TableMode::PH_CRUISE && p != TableMode::PH_REVERSE) {
    g_cruise_yaw_armed = false;
    g_cruise_yaw_i = 0.0f;
  }
  Serial.printf("[TABLE] -> %s (bad=%u base=%d)\n", kNames[p], g_last_bad, g_base_count);
}

int16_t computeTableHeadingCorrection(const TableInput& in) {
  if (!in.imu_ok) return 0;
  if (!g_cruise_yaw_armed) {
    g_cruise_yaw = in.yaw_rad;
    g_cruise_yaw_i = 0.0f;
    g_cruise_yaw_armed = true;
    return 0;
  }
  const float err = wrapPiLocal(g_cruise_yaw - in.yaw_rad);
  g_cruise_yaw_i = fmaxf(-0.25f, fminf(0.25f, g_cruise_yaw_i + err * 0.01f));
  float corr = err * 360.0f + g_cruise_yaw_i * 80.0f - in.gyro_z_radps * 55.0f;
  if (corr > 160.0f) corr = 160.0f;
  if (corr < -160.0f) corr = -160.0f;
  return static_cast<int16_t>(lroundf(corr));
}

void updateTilt(const TableInput& in) {
  if (!in.imu_ok) {
    g_g_valid = false;
    return;
  }
  const float n = sqrtf(in.ax * in.ax + in.ay * in.ay + in.az * in.az);
  if (n < 1.0f) return;
  const float ux = in.ax / n, uy = in.ay / n, uz = in.az / n;
  if (!g_g_valid) {
    g_gx = ux; g_gy = uy; g_gz = uz;
    g_g_valid = true;
  } else {
    g_gx += 0.2f * (ux - g_gx);
    g_gy += 0.2f * (uy - g_gy);
    g_gz += 0.2f * (uz - g_gz);
  }
}

float tiltDeviationDeg() {
  if (!g_g_valid || !g_b_valid) return 0.0f;
  const float n = sqrtf(g_gx * g_gx + g_gy * g_gy + g_gz * g_gz);
  if (n < 0.5f) return 0.0f;
  float d = (g_gx * g_bx + g_gy * g_by + g_gz * g_bz) / n;
  if (d > 1.0f) d = 1.0f;
  if (d < -1.0f) d = -1.0f;
  return acosf(d) * 57.2957795f;
}

void analyzeFrame(const TofSnapshot& t) {
  int bad = 0, left = 0, right = 0;
  for (int i = 0; i < 64; ++i) {
    if (!g_base_ok[i]) continue;
    const int base = g_base[i];
    const int d = t.tof_mm[i];
    const int edge_margin = (base * 25 / 100 > 40) ? (base * 25 / 100) : 40;
    const int obst_margin = (base * 30 / 100 > 30) ? (base * 30 / 100) : 30;
    const bool is_edge = (d >= static_cast<int>(ROVER2WD_TOF_INVALID_MM)) || (d > base + edge_margin);
    const bool is_obst = (d < base - obst_margin);
    if (is_edge || is_obst) {
      ++bad;
      if ((i & 7) < 4) ++left; else ++right;
    }
  }
  g_left_bad = left;
  g_right_bad = right;
  g_last_bad = static_cast<uint8_t>(bad);
}

bool badFrame() {
  const int need = (g_base_count < 10) ? 2 : TRIGGER_ZONES;
  return g_last_bad >= need;
}

void finalizeCal(uint32_t now_ms) {
  const uint32_t min_n = (g_cal_frames * 6) / 10;
  g_base_count = 0;
  for (int i = 0; i < 64; ++i) {
    const ZoneStat& z = g_zone[i];
    if (z.n >= min_n && z.n > 0) {
      const uint16_t mean = static_cast<uint16_t>(z.sum / z.n);
      if (mean >= SURFACE_MIN_MM && mean <= SURFACE_MAX_MM && (z.mx - z.mn) <= BASE_SPREAD_MM) {
        g_base[i] = mean;
        g_base_ok[i] = true;
        ++g_base_count;
        continue;
      }
    }
    g_base_ok[i] = false;
  }
  if (g_base_count < MIN_BASE_ZONES) {
    Serial.printf("[TABLE] CAL FAIL: only %d stable table zones (need %d) - tilt ToF down / check surface\n",
                  g_base_count, MIN_BASE_ZONES);
    enterPhase(TableMode::PH_FAULT, now_ms);
    return;
  }
  if (g_g_valid) {
    g_bx = g_gx; g_by = g_gy; g_bz = g_gz;
    g_b_valid = true;
  }
  g_bad_frames = 0;
  g_tilt_since = 0;
  Serial.printf("[TABLE] CAL OK: %d table zones learned\n", g_base_count);
  enterPhase(TableMode::PH_CRUISE, now_ms);
}

}  // namespace

namespace TableMode {

void reset(uint32_t now_ms) {
  const bool quiet = (g_phase == PH_CAL) && (g_cal_frames == 0);
  clearCal();
  g_bad_frames = 0;
  g_last_bad = 0;
  g_edge_count = 0;
  g_tilt_since = 0;
  g_g_valid = false;
  g_last_frame = 0;
  g_phase = PH_CAL;
  g_phase_ms = now_ms;
  if (!quiet) Serial.println("[TABLE] reset -> CAL (keep rover level on table, ToF tilted down)");
}

TableOutput update(const TableInput& in) {
  TableOutput out = {0, 0, false};
  const TofSnapshot& t = *in.tof;
  const uint32_t now = in.now_ms;
  const bool frame_new = t.tof_ok && (t.last_frame_ms != g_last_frame);
  if (frame_new) g_last_frame = t.last_frame_ms;
  const bool stale = !t.tof_ok || (static_cast<int32_t>(now - t.last_frame_ms) > FRAME_STALE_MS);
  updateTilt(in);

  switch (g_phase) {
    case PH_CAL: {
      if (frame_new && t.resolution == ROVER2WD_TOF_CELLS_8X8) {
        ++g_cal_frames;
        for (int i = 0; i < 64; ++i) {
          const uint16_t d = t.tof_mm[i];
          if (d >= ROVER2WD_TOF_INVALID_MM) continue;
          ZoneStat& z = g_zone[i];
          z.sum += d;
          ++z.n;
          if (d < z.mn) z.mn = d;
          if (d > z.mx) z.mx = d;
        }
      }
      const uint32_t el = now - g_phase_ms;
      if (el >= CAL_MS && g_cal_frames >= CAL_MIN_FRAMES) {
        finalizeCal(now);
      } else if (el >= CAL_TIMEOUT_MS) {
        Serial.println("[TABLE] CAL FAIL: no 8x8 ToF frames");
        enterPhase(PH_FAULT, now);
      }
      break;
    }

    case PH_CRUISE: {
      if (stale) {
        enterPhase(PH_FAULT, now);
        break;
      }
      bool trigger = false;
      if (frame_new && t.resolution == ROVER2WD_TOF_CELLS_8X8) {
        analyzeFrame(t);
        if (badFrame()) ++g_bad_frames; else g_bad_frames = 0;
        if (g_bad_frames >= TRIGGER_FRAMES || g_last_bad >= INSTANT_ZONES) trigger = true;
      }
      if (g_b_valid && tiltDeviationDeg() > TILT_TRIP_DEG) {
        if (g_tilt_since == 0) g_tilt_since = now;
        if (now - g_tilt_since >= TILT_HOLD_MS) {
          Serial.printf("[TABLE] tilt trip %.1f deg (wheel dropping?)\n", tiltDeviationDeg());
          trigger = true;
        }
      } else {
        g_tilt_since = 0;
      }
      if (in.front_us_blocked) {
        trigger = true;
      }
      if (trigger) {
        ++g_edge_count;
        if (g_left_bad > g_right_bad) g_turn_cw = true;
        else if (g_right_bad > g_left_bad) g_turn_cw = false;
        else g_turn_cw = (esp_random() & 1u) != 0;
        out.brake = true;
        enterPhase(PH_EDGE_STOP, now);
        break;
      }
      const int16_t ccw_pid = computeTableHeadingCorrection(in);
      out.left = static_cast<int16_t>(in.cruise_permille - ccw_pid);
      out.right = static_cast<int16_t>(in.cruise_permille + ccw_pid);
      break;
    }

    case PH_EDGE_STOP: {
      out.brake = true;
      if (now - g_phase_ms >= STOP_HOLD_MS) {
        g_rev_dist = 0.0f;
        if (in.imu_ok) {
          g_cruise_yaw = in.yaw_rad;
          g_cruise_yaw_i = 0.0f;
          g_cruise_yaw_armed = true;
        }
        enterPhase(PH_REVERSE, now);
      }
      break;
    }

    case PH_REVERSE: {
      if (in.rear_blocked) {
        g_seen_clear = false;
        g_clear_frames = 0;
        g_turn_accum = 0.0f;
        g_last_yaw = in.yaw_rad;
        out.brake = true;
        enterPhase(PH_TURN, now);
        break;
      }
      const int16_t rev_pid = computeTableHeadingCorrection(in);
      out.left = static_cast<int16_t>(-in.cruise_permille - rev_pid);
      out.right = static_cast<int16_t>(-in.cruise_permille + rev_pid);
      g_rev_dist += fabsf(in.ds_center_m);
      if (g_rev_dist >= BACKUP_M || (now - g_phase_ms) >= BACKUP_MAX_MS) {
        g_seen_clear = false;
        g_clear_frames = 0;
        g_turn_accum = 0.0f;
        g_last_yaw = in.yaw_rad;
        out.brake = true;
        enterPhase(PH_TURN, now);
      }
      break;
    }

    case PH_TURN: {
      if (stale) {
        enterPhase(PH_FAULT, now);
        break;
      }
      g_turn_accum += fabsf(wrapPiLocal(in.yaw_rad - g_last_yaw));
      g_last_yaw = in.yaw_rad;

      if (frame_new && t.resolution == ROVER2WD_TOF_CELLS_8X8) {
        analyzeFrame(t);
        if (badFrame()) g_clear_frames = 0; else ++g_clear_frames;
        if (!g_seen_clear && g_clear_frames >= CLEAR_FRAMES) {
          g_seen_clear = true;
          g_clear_ms = now;
          g_extra_start = g_turn_accum;
          g_extra_target = 0.26f + 0.60f * static_cast<float>(esp_random() % 1000u) / 1000.0f;
        }
      }
      if (g_seen_clear) {
        const bool angle_done = (g_turn_accum - g_extra_start) >= g_extra_target;
        const bool time_done = (now - g_clear_ms) >= EXTRA_TIME_CAP_MS;
        if (angle_done || time_done) {
          g_bad_frames = 0;
          g_tilt_since = 0;
          enterPhase(PH_CRUISE, now);
          break;
        }
      }
      if (g_turn_accum > TURN_MAX_RAD || (now - g_phase_ms) > TURN_MAX_MS) {
        Serial.println("[TABLE] no safe heading found - table too small?");
        enterPhase(PH_FAULT, now);
        break;
      }
      const int16_t p = in.turn_permille;
      out.left = g_turn_cw ? p : static_cast<int16_t>(-p);
      out.right = g_turn_cw ? static_cast<int16_t>(-p) : p;
      break;
    }

    default: {
      if (now - g_phase_ms >= FAULT_RETRY_MS) {
        clearCal();
        g_g_valid = false;
        g_last_frame = 0;
        enterPhase(PH_CAL, now);
      }
      break;
    }
  }
  return out;
}

uint8_t phase() { return g_phase; }
const char* phaseName() { return kNames[g_phase]; }
uint8_t lastBadZones() { return g_last_bad; }
uint8_t baselineZones() { return static_cast<uint8_t>(g_base_count); }
uint16_t edgeCount() { return g_edge_count; }

}  // namespace TableMode
