#pragma once

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "protocol.h"
#include "rover_pins_config.h"

struct SharedCommandState {
  uint8_t requested_mode;
  float linear_vel_mps;
  float angular_vel_radps;
  int16_t throttle_permille;
  int16_t steer_permille;
  int16_t air_pitch_cdeg;
  int16_t air_roll_cdeg;
  uint8_t s3_flags;
  uint32_t last_cmd_ms;
  uint32_t last_pc_cmd_ms;
  uint32_t last_pc_drive_ms;
  uint32_t last_s3_cmd_ms;
  uint32_t zero_odom_req_id;
  uint32_t recalib_imu_req_id;
  uint32_t scan_360_req_id;
  bool scan_360_held;
  bool estop_latched;
  bool return_home_active;
  bool rear_guard_enabled;
};

struct SharedTuningState {
  uint8_t max_pwm_pct;
  int8_t left_trim_pct;
  int8_t right_trim_pct;
  uint8_t flags;
  float scurve_kp;
  float tof_pitch_deg;
  float wheel_separation_m;
  uint16_t encoder_slots;
  uint16_t emergency_stop_mm;
  uint8_t s3_peer_mac[6];
  bool use_magnetometer;
  bool i2c_1mhz;
};

namespace RoverArbitration {

enum SourceOwner : uint8_t {
  OWNER_NONE = 0,
  OWNER_PC = 1,
  OWNER_S3 = 2,
  OWNER_SYSTEM = 3
};

inline uint8_t clampU8(int val, uint8_t lo, uint8_t hi) {
  if (val < static_cast<int>(lo)) return lo;
  if (val > static_cast<int>(hi)) return hi;
  return static_cast<uint8_t>(val);
}

inline int8_t clampI8(int val, int8_t lo, int8_t hi) {
  if (val < static_cast<int>(lo)) return lo;
  if (val > static_cast<int>(hi)) return hi;
  return static_cast<int8_t>(val);
}

inline int16_t clampI16(int val, int16_t lo, int16_t hi) {
  if (val < static_cast<int>(lo)) return lo;
  if (val > static_cast<int>(hi)) return hi;
  return static_cast<int16_t>(val);
}

inline float clampF(float val, float lo, float hi) {
  if (val < lo) return lo;
  if (val > hi) return hi;
  return val;
}

inline bool isMacNonZero(const uint8_t mac[6]) {
  for (int i = 0; i < 6; ++i) {
    if (mac[i] != 0) return true;
  }
  return false;
}

inline void setTuningBit(uint8_t& flags, uint8_t mask, bool on) {
  if (on) flags |= mask;
  else flags &= static_cast<uint8_t>(~mask);
}

struct ArbiterState {
  SharedCommandState cmd;
  SharedTuningState tuning;

  uint8_t mode_owner;
  uint8_t drive_owner;
  uint8_t pwm_owner;
  uint8_t mag_owner;
  uint8_t inv_owner;

  uint32_t s3_drive_lease_until_ms;
  uint32_t pc_drive_lease_until_ms;

  bool pc_estop_active;
  bool s3_estop_active;
  bool prev_pc_estop_flag;
  bool prev_s3_estop_flag;

  bool seen_pc_cmd;
  uint8_t prev_pc_mode;
  bool prev_pc_cmd_mag;
  bool prev_pc_cmd_i2c_1mhz;
  bool prev_pc_zero_flag;
  bool prev_pc_recalib_flag;
  bool prev_pc_scan_flag;
  bool pc_was_driving;

  bool seen_pc_tune;
  uint8_t prev_pc_tune_max_pwm;
  bool prev_pc_tune_mag;
  bool prev_pc_tune_inv_l;
  bool prev_pc_tune_inv_r;

  bool seen_s3_cmd;
  uint8_t prev_s3_mode;
  uint8_t prev_s3_max_pwm;
  bool prev_s3_mag;
  bool prev_s3_inv_l;
  bool prev_s3_inv_r;
  bool prev_s3_rear_guard;
  bool prev_s3_scan_flag;
  bool s3_was_driving;

  bool tune_i2c_1mhz;
  bool cmd_i2c_1mhz;

  void init(bool bench_boot, const uint8_t default_s3_mac[6]) {
    memset(this, 0, sizeof(*this));
    cmd.rear_guard_enabled = true;
    cmd.requested_mode = bench_boot ? MODE_BENCH_TEST : MODE_MANUAL;
    mode_owner = bench_boot ? OWNER_SYSTEM : OWNER_NONE;

    tuning.max_pwm_pct = RoverConfig::DRV_DEFAULT_MAX_PWM_PCT;
    tuning.flags = TUNE_FLAG_INVERT_LEFT;
    tuning.scurve_kp = RoverConfig::SCURVE_DEFAULT_KP;
    tuning.tof_pitch_deg = RoverConfig::TOF_DEFAULT_PITCH_DEG;
    tuning.wheel_separation_m = RoverConfig::DEFAULT_WHEEL_SEPARATION_M;
    tuning.encoder_slots = RoverConfig::ENC_DEFAULT_SLOTS;
    tuning.emergency_stop_mm = RoverConfig::SCURVE_DEFAULT_STOP_MM;
    if (default_s3_mac != nullptr) {
      memcpy(tuning.s3_peer_mac, default_s3_mac, 6);
    }
    tuning.use_magnetometer = false;
    tuning.i2c_1mhz = false;

    prev_pc_mode = 0xFFu;
    prev_s3_mode = 0xFFu;
    prev_pc_tune_max_pwm = RoverConfig::DRV_DEFAULT_MAX_PWM_PCT;
    prev_pc_tune_mag = false;
    prev_pc_tune_inv_l = true;
    prev_pc_tune_inv_r = false;
    prev_s3_rear_guard = true;
  }

  void syncDerivedFlags() {
    setTuningBit(tuning.flags, TUNE_FLAG_USE_MAG, tuning.use_magnetometer);
    tuning.i2c_1mhz = tune_i2c_1mhz || cmd_i2c_1mhz;
    setTuningBit(tuning.flags, TUNE_FLAG_I2C_1MHZ, tuning.i2c_1mhz);
  }

  void forceEstop() {
    cmd.estop_latched = true;
    cmd.requested_mode = MODE_ESTOP;
    cmd.linear_vel_mps = 0.0f;
    cmd.angular_vel_radps = 0.0f;
    cmd.throttle_permille = 0;
    cmd.steer_permille = 0;
    cmd.return_home_active = false;
    drive_owner = OWNER_NONE;
    pc_was_driving = false;
    s3_was_driving = false;
  }

  void applyPcCmd(const PcToRoverCmd& in, uint32_t now_ms) {
    const bool is_estop = (in.mode == MODE_ESTOP) || ((in.cmd_flags & CMD_FLAG_ESTOP) != 0);
    const bool pc_estop_edge = (!seen_pc_cmd || !prev_pc_estop_flag) && is_estop;
    const bool pc_clear_edge = seen_pc_cmd && prev_pc_estop_flag && !is_estop;
    const bool pc_has_drive = (fabsf(in.linear_vel_mps) > 0.005f) ||
                              (fabsf(in.angular_vel_radps) > 0.01f) ||
                              (abs(static_cast<int>(in.throttle_permille)) > 25) ||
                              (abs(static_cast<int>(in.steer_permille)) > 25);
    const bool mode_edge = seen_pc_cmd && (in.mode != prev_pc_mode);
    const bool pc_explicit_mode = (in.cmd_flags & CMD_FLAG_EXPLICIT_MODE) != 0;

    if (is_estop) {
      if (pc_estop_edge) {
        pc_estop_active = true;
        forceEstop();
      }
    } else {
      pc_estop_active = false;
      if (cmd.estop_latched) {
        if (pc_clear_edge || mode_edge || pc_has_drive || !s3_estop_active) {
          s3_estop_active = false;
          cmd.estop_latched = false;
        }
      }
      if (!cmd.estop_latched) {
        if (mode_edge || pc_explicit_mode || (!seen_pc_cmd && (mode_owner == OWNER_NONE || pc_has_drive))) {
          cmd.requested_mode = in.mode;
          mode_owner = OWNER_PC;
        }
      }
    }
    prev_pc_estop_flag = is_estop;
    seen_pc_cmd = true;
    prev_pc_mode = in.mode;

    const bool s3_holding = (drive_owner == OWNER_S3) && (static_cast<int32_t>(s3_drive_lease_until_ms - now_ms) > 0);
    if (!cmd.estop_latched && !s3_holding) {
      if (pc_has_drive) {
        drive_owner = OWNER_PC;
        pc_drive_lease_until_ms = now_ms + 700u;
        cmd.linear_vel_mps = clampF(in.linear_vel_mps, -RoverConfig::MAX_LINEAR_VEL_MPS, RoverConfig::MAX_LINEAR_VEL_MPS);
        cmd.angular_vel_radps = clampF(in.angular_vel_radps, -RoverConfig::MAX_ANGULAR_VEL_RADPS, RoverConfig::MAX_ANGULAR_VEL_RADPS);
        cmd.throttle_permille = clampI16(in.throttle_permille, -1000, 1000);
        cmd.steer_permille = clampI16(in.steer_permille, -1000, 1000);
        cmd.return_home_active = false;
        cmd.last_pc_drive_ms = now_ms;
        pc_was_driving = true;
      } else if (pc_was_driving) {
        pc_was_driving = false;
        cmd.linear_vel_mps = 0.0f;
        cmd.angular_vel_radps = 0.0f;
        cmd.throttle_permille = 0;
        cmd.steer_permille = 0;
        if (drive_owner == OWNER_PC) drive_owner = OWNER_NONE;
      }
    }

    cmd.last_cmd_ms = now_ms;
    cmd.last_pc_cmd_ms = now_ms;

    const bool zero_flag = (in.cmd_flags & CMD_FLAG_ZERO_ODOM) != 0;
    if (zero_flag && !prev_pc_zero_flag) cmd.zero_odom_req_id++;
    prev_pc_zero_flag = zero_flag;

    const bool recalib_flag = (in.cmd_flags & CMD_FLAG_RECALIB_IMU) != 0;
    if (recalib_flag && !prev_pc_recalib_flag) cmd.recalib_imu_req_id++;
    prev_pc_recalib_flag = recalib_flag;

    const bool scan_flag = (in.cmd_flags & CMD_FLAG_360_SCAN_SPIN) != 0;
    if (scan_flag && !prev_pc_scan_flag) cmd.scan_360_req_id++;
    prev_pc_scan_flag = scan_flag;
    cmd.scan_360_held = scan_flag || prev_s3_scan_flag;

    const bool new_cmd_mag = (in.cmd_flags & CMD_FLAG_USE_MAG) != 0;
    if (new_cmd_mag != prev_pc_cmd_mag) {
      prev_pc_cmd_mag = new_cmd_mag;
      tuning.use_magnetometer = new_cmd_mag;
      mag_owner = OWNER_PC;
    }

    const bool new_cmd_1mhz = (in.cmd_flags & CMD_FLAG_I2C_1MHZ) != 0;
    if (new_cmd_1mhz != prev_pc_cmd_i2c_1mhz) {
      prev_pc_cmd_i2c_1mhz = new_cmd_1mhz;
      cmd_i2c_1mhz = new_cmd_1mhz;
    }
    syncDerivedFlags();
  }

  void applyPcTuning(const PcToRoverTuning& in) {
    tuning.left_trim_pct = clampI8(in.left_trim_pct, -30, 30);
    tuning.right_trim_pct = clampI8(in.right_trim_pct, -30, 30);
    setTuningBit(tuning.flags, TUNE_FLAG_SINGLE_ENC, (in.flags & TUNE_FLAG_SINGLE_ENC) != 0);
    tune_i2c_1mhz = (in.flags & TUNE_FLAG_I2C_1MHZ) != 0;

    tuning.scurve_kp = clampF(in.scurve_kp, 0.0f, 5.0f);
    tuning.tof_pitch_deg = clampF(in.tof_pitch_deg, -45.0f, 45.0f);
    if (in.wheel_separation_m >= 0.05f && in.wheel_separation_m <= 0.50f) {
      tuning.wheel_separation_m = in.wheel_separation_m;
    }
    if (in.encoder_slots >= 1 && in.encoder_slots <= 400) {
      tuning.encoder_slots = in.encoder_slots;
    }
    if (in.emergency_stop_mm >= 80 && in.emergency_stop_mm <= 1500) {
      tuning.emergency_stop_mm = in.emergency_stop_mm;
    }
    if (isMacNonZero(in.s3_peer_mac)) {
      memcpy(tuning.s3_peer_mac, in.s3_peer_mac, 6);
    }

    const uint8_t clamped_pwm = clampU8(in.max_pwm_pct, 10, RoverConfig::DRV_HARD_MAX_PWM_PCT);
    if (pwm_owner == OWNER_NONE || pwm_owner == OWNER_PC || clamped_pwm != prev_pc_tune_max_pwm) {
      tuning.max_pwm_pct = clamped_pwm;
      pwm_owner = OWNER_PC;
    }
    prev_pc_tune_max_pwm = clamped_pwm;

    const bool new_mag = (in.flags & TUNE_FLAG_USE_MAG) != 0;
    if (mag_owner == OWNER_NONE || mag_owner == OWNER_PC || new_mag != prev_pc_tune_mag) {
      tuning.use_magnetometer = new_mag;
      mag_owner = OWNER_PC;
    }
    prev_pc_tune_mag = new_mag;

    const bool new_inv_l = (in.flags & TUNE_FLAG_INVERT_LEFT) != 0;
    const bool new_inv_r = (in.flags & TUNE_FLAG_INVERT_RIGHT) != 0;
    if (inv_owner == OWNER_NONE || inv_owner == OWNER_PC ||
        new_inv_l != prev_pc_tune_inv_l || new_inv_r != prev_pc_tune_inv_r) {
      setTuningBit(tuning.flags, TUNE_FLAG_INVERT_LEFT, new_inv_l);
      setTuningBit(tuning.flags, TUNE_FLAG_INVERT_RIGHT, new_inv_r);
      inv_owner = OWNER_PC;
    }
    prev_pc_tune_inv_l = new_inv_l;
    prev_pc_tune_inv_r = new_inv_r;

    seen_pc_tune = true;
    syncDerivedFlags();
  }

  void applyS3Cmd(const S3ToRoverCmd& in, const uint8_t src_mac[6], uint32_t now_ms) {
    if (src_mac != nullptr && isMacNonZero(src_mac)) {
      memcpy(tuning.s3_peer_mac, src_mac, 6);
    }

    const bool is_estop = (in.mode == MODE_ESTOP) || ((in.flags & S3_FLAG_ESTOP) != 0);
    const bool s3_estop_edge = (!seen_s3_cmd || !prev_s3_estop_flag) && is_estop;
    const bool s3_clear_edge = seen_s3_cmd && prev_s3_estop_flag && !is_estop;
    const bool s3_has_stick = (abs(static_cast<int>(in.throttle_permille)) > 25) ||
                              (abs(static_cast<int>(in.steer_permille)) > 25) ||
                              ((in.flags & S3_FLAG_AIR_GESTURE) != 0) ||
                              ((in.flags & S3_FLAG_RETURN_HOME) != 0);
    const bool mode_edge = seen_s3_cmd && (in.mode != prev_s3_mode);
    const bool s3_explicit_mode = (in.reserved & S3_RESV_MODE_EXPLICIT) != 0;

    if (is_estop) {
      if (s3_estop_edge) {
        s3_estop_active = true;
        forceEstop();
      }
    } else {
      s3_estop_active = false;
      if (cmd.estop_latched) {
        if (s3_clear_edge || mode_edge || s3_has_stick || !pc_estop_active) {
          pc_estop_active = false;
          cmd.estop_latched = false;
        }
      }
      if (!cmd.estop_latched) {
        if (mode_edge || s3_explicit_mode || s3_clear_edge || (s3_has_stick && mode_owner == OWNER_PC) ||
            (!seen_s3_cmd && (mode_owner == OWNER_NONE || s3_has_stick))) {
          cmd.requested_mode = in.mode;
          mode_owner = OWNER_S3;
        }
      }
    }
    prev_s3_estop_flag = is_estop;

    if (!cmd.estop_latched) {
      if (s3_has_stick) {
        drive_owner = OWNER_S3;
        s3_drive_lease_until_ms = now_ms + 700u;
        pc_was_driving = false;
        cmd.linear_vel_mps = 0.0f;
        cmd.angular_vel_radps = 0.0f;
        cmd.throttle_permille = clampI16(in.throttle_permille, -1000, 1000);
        cmd.steer_permille = clampI16(in.steer_permille, -1000, 1000);
        cmd.air_pitch_cdeg = in.air_pitch_cdeg;
        cmd.air_roll_cdeg = in.air_roll_cdeg;
        cmd.s3_flags = in.flags;
        cmd.return_home_active = (in.flags & S3_FLAG_RETURN_HOME) != 0;
        s3_was_driving = true;
      } else if (s3_was_driving) {
        s3_was_driving = false;
        cmd.throttle_permille = 0;
        cmd.steer_permille = 0;
        cmd.air_pitch_cdeg = 0;
        cmd.air_roll_cdeg = 0;
        cmd.s3_flags = in.flags;
        cmd.return_home_active = false;
        s3_drive_lease_until_ms = now_ms + 150u;
        if (drive_owner == OWNER_S3) drive_owner = OWNER_NONE;
      } else {
        cmd.s3_flags = in.flags;
      }
    }

    if (in.max_pwm_pct >= 10 && in.max_pwm_pct <= 100) {
      const uint8_t clamped = clampU8(in.max_pwm_pct, 10, RoverConfig::DRV_HARD_MAX_PWM_PCT);
      if ((!seen_s3_cmd && pwm_owner == OWNER_NONE) || (seen_s3_cmd && in.max_pwm_pct != prev_s3_max_pwm)) {
        tuning.max_pwm_pct = clamped;
        pwm_owner = OWNER_S3;
      }
      prev_s3_max_pwm = in.max_pwm_pct;
    }

    const bool s3_mag = (in.flags & S3_FLAG_USE_MAG) != 0;
    if ((!seen_s3_cmd && mag_owner == OWNER_NONE) || (seen_s3_cmd && s3_mag != prev_s3_mag)) {
      tuning.use_magnetometer = s3_mag;
      mag_owner = OWNER_S3;
    }
    prev_s3_mag = s3_mag;

    const bool s3_inv_l = (in.flags & S3_FLAG_INVERT_LEFT) != 0;
    const bool s3_inv_r = (in.flags & S3_FLAG_INVERT_RIGHT) != 0;
    if ((!seen_s3_cmd && inv_owner == OWNER_NONE) ||
        (seen_s3_cmd && (s3_inv_l != prev_s3_inv_l || s3_inv_r != prev_s3_inv_r))) {
      setTuningBit(tuning.flags, TUNE_FLAG_INVERT_LEFT, s3_inv_l);
      setTuningBit(tuning.flags, TUNE_FLAG_INVERT_RIGHT, s3_inv_r);
      inv_owner = OWNER_S3;
    }
    prev_s3_inv_l = s3_inv_l;
    prev_s3_inv_r = s3_inv_r;

    const bool s3_rg = ((in.reserved & S3_RESV_REAR_GUARD_OFF) == 0);
    if (!seen_s3_cmd || s3_rg != prev_s3_rear_guard) {
      cmd.rear_guard_enabled = s3_rg;
    }
    prev_s3_rear_guard = s3_rg;

    const bool scan_flag = (in.flags & S3_FLAG_360_SCAN) != 0;
    if (scan_flag && !prev_s3_scan_flag) cmd.scan_360_req_id++;
    prev_s3_scan_flag = scan_flag;
    cmd.scan_360_held = scan_flag || prev_pc_scan_flag;

    seen_s3_cmd = true;
    prev_s3_mode = in.mode;
    cmd.last_cmd_ms = now_ms;
    cmd.last_s3_cmd_ms = now_ms;
    syncDerivedFlags();
  }
};

}  // namespace RoverArbitration
