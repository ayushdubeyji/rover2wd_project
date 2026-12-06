#include "control_task.h"

#include <Arduino.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>
#include <string.h>

#include "animal_behavior.h"
#include "auto_escape.h"
#include "bio_nav.h"
#include "imu_ahrs.h"
#include "local_map_2d.h"
#include "motor_driver.h"
#include "odometry_fusion.h"
#include "protocol.h"
#include "rear_sensors.h"
#include "rover_pins_config.h"
#include "rover_state.h"
#include "table_mode.h"
#include "tof_manager.h"
#include "wheel_encoders.h"

namespace {

LocalMap2D g_local_map;

static constexpr float PI_F = 3.14159265359f;
static constexpr float TWO_PI_F = 6.28318530718f;

float wrapPi(float angle) {
  while (angle > PI_F) angle -= TWO_PI_F;
  while (angle < -PI_F) angle += TWO_PI_F;
  return angle;
}

float clampF(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

int16_t clampPermille(float v) {
  if (v < -1000.0f) return -1000;
  if (v > 1000.0f) return 1000;
  return static_cast<int16_t>(lroundf(v));
}

uint8_t batteryMvToPct(uint16_t mv) {
  if (mv <= 6400u) return 0;
  if (mv >= 8400u) return 100;
  return static_cast<uint8_t>((static_cast<uint32_t>(mv - 6400u) * 100u) / 2000u);
}

struct HeadingHoldPid {
  float target_yaw = 0.0f;
  float err_i = 0.0f;
  bool armed = false;
  uint32_t steer_released_ms = 0;

  void disarm(uint32_t now_ms) {
    armed = false;
    err_i = 0.0f;
    steer_released_ms = now_ms;
  }

  float step(bool imu_ok, float yaw_rad, float gz_radps, float dt_sec, float max_lim, uint32_t now_ms) {
    if (!imu_ok) {
      armed = false;
      err_i = 0.0f;
      return 0.0f;
    }
    if (!armed) {
      if ((now_ms - steer_released_ms) < 180u || fabsf(gz_radps) > 0.35f) {
        return 0.0f;
      }
      target_yaw = yaw_rad;
      err_i = 0.0f;
      armed = true;
      return 0.0f;
    }
    const float raw_err = wrapPi(target_yaw - yaw_rad);
    const float err = (fabsf(raw_err) < 0.015f) ? 0.0f : raw_err;
    err_i = clampF(err_i + err * dt_sec, -0.25f, 0.25f);
    const float lim = fmaxf(0.0f, max_lim);
    return clampF(err * 260.0f + err_i * 55.0f - gz_radps * 35.0f, -lim, lim);
  }
};

void computeBioDrive(BioNav::State& nav,
                     float base_fwd_permille,
                     float user_ccw_bias_permille,
                     const TofSnapshot& tof,
                     bool imu_ok,
                     float odom_x_m,
                     float odom_y_m,
                     float yaw_rad,
                     float gz_radps,
                     float dt_sec,
                     const SharedTuningState& tuning,
                     float max_cap,
                     bool allow_curiosity,
                     const LocalMap2D* map_ptr,
                     uint32_t now_ms,
                     int16_t& out_left,
                     int16_t& out_right) {
  BioNav::Input bin{};
  bin.now_ms = now_ms;
  bin.dt_sec = dt_sec;
  bin.base_fwd_pm = base_fwd_permille;
  bin.user_ccw_bias_pm = user_ccw_bias_permille;
  bin.max_cap_pm = max_cap;
  bin.scurve_kp = tuning.scurve_kp;
  bin.stop_mm = tuning.emergency_stop_mm;
  for (int c = 0; c < 8; ++c) {
    bin.col_min_mm[c] = tof.col_min_mm[c];
  }
  bin.min_front_mm = tof.min_front_mm;
  bin.left_clear_mm = tof.left_clear_mm;
  bin.right_clear_mm = tof.right_clear_mm;
  bin.imu_ok = imu_ok;
  bin.yaw_rad = yaw_rad;
  bin.gz_radps = gz_radps;
  bin.odom_x_m = odom_x_m;
  bin.odom_y_m = odom_y_m;
  bin.allow_curiosity = allow_curiosity;
  bin.map = map_ptr;
  const BioNav::Output bout = nav.step(bin);
  out_left = bout.left_pm;
  out_right = bout.right_pm;
}

void updateStatusLed(uint8_t mode, bool imu_calibrating, uint32_t now_ms) {
  bool led_on = false;
  if (imu_calibrating) {
    led_on = ((now_ms / 80u) % 2u) == 0u;
  } else if (mode == MODE_ESTOP) {
    led_on = ((now_ms / 50u) % 2u) == 0u;
  } else if (mode == MODE_BENCH_TEST) {
    const uint32_t phase = now_ms % 1000u;
    led_on = (phase < 90u) || (phase >= 180u && phase < 270u);
  } else if (mode == MODE_ANIMAL) {
    const uint32_t phase = now_ms % 1200u;
    led_on = (phase < 110u) || (phase >= 210u && phase < 320u);
  } else if (mode == MODE_HIGH_SPEED_SCURVE || mode == MODE_SEMI_AUTO_ASSIST ||
             mode == MODE_ROS2_NAV || mode == MODE_AUTO_MAP) {
    led_on = true;
  } else {
    led_on = ((now_ms / 500u) % 2u) == 0u;
  }
  digitalWrite(RoverConfig::PIN_ONBOARD_LED, led_on ? LOW : HIGH);
}

void printBenchDiagnostics(const SharedCore1Metrics& m, const SharedNetworkStatus& net) {
  Serial.print("[BENCH] I2C(19,23):");
  bool any_i2c = false;
  for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
    if ((m.i2c_found_bitmap[addr >> 3] & (1u << (addr & 0x07u))) != 0) {
      Serial.printf(" 0x%02X", addr);
      any_i2c = true;
    }
  }
  if (!any_i2c) {
    Serial.print(" none");
  }
  Serial.println();

  Serial.printf("[BENCH] ToF(ok=%u,res=%u): front=%umm left=%umm right=%umm | AUX(mask=0x%02X): rear=%umm\n",
                (m.status_flags & STATUS_TOF_OK) ? 1u : 0u,
                m.tof_resolution,
                m.min_front_mm,
                m.left_clear_mm,
                m.right_clear_mm,
                m.aux_sensor_mask,
                m.rear_mm);

  Serial.printf("[BENCH] IMU(0x%02X,mag=0x%02X,cal=%u): yaw=%.1fdeg gz=%.2frad/s acc=(%.2f,%.2f,%.2f)\n",
                m.imu_i2c_addr,
                m.mag_i2c_addr,
                m.imu_calibrating ? 1u : 0u,
                m.odom_yaw_rad * 57.2957795f,
                m.gyro_z_radps,
                m.accel_x_mps2,
                m.accel_y_mps2,
                m.accel_z_mps2);

  Serial.printf("[BENCH] ENC(dual=%u): L=%ld R=%ld PWM=(%d,%d) ODOM=(%.3fm,%.3fm)\n",
                (m.status_flags & STATUS_ENC_DUAL) ? 1u : 0u,
                static_cast<long>(m.enc_left_ticks),
                static_cast<long>(m.enc_right_ticks),
                m.pwm_left_permille,
                m.pwm_right_permille,
                m.odom_x_m,
                m.odom_y_m);

  Serial.printf("[BENCH] NET(wifi=%u,ch=%u,rssi=%d,espnow=%u): udp_rx=%lu espnow_rx=%lu\n",
                net.wifi_connected ? 1u : 0u,
                net.wifi_channel,
                net.wifi_rssi,
                net.espnow_ready ? 1u : 0u,
                static_cast<unsigned long>(net.udp_rx_packets),
                static_cast<unsigned long>(net.espnow_rx_packets));
}

void core1TaskEntry(void*) {
  pinMode(RoverConfig::PIN_ONBOARD_LED, OUTPUT);
  digitalWrite(RoverConfig::PIN_ONBOARD_LED, LOW);

  MotorDriver::begin();
  WheelEncoders::begin();

  pinMode(RoverConfig::PIN_TOF_LPN, OUTPUT);
  digitalWrite(RoverConfig::PIN_TOF_LPN, HIGH);
  delay(80);

  pinMode(RoverConfig::PIN_I2C_SDA, INPUT_PULLUP);
  pinMode(RoverConfig::PIN_I2C_SCL, INPUT_PULLUP);
  delay(2);
  int sda_lvl = digitalRead(RoverConfig::PIN_I2C_SDA);
  int scl_lvl = digitalRead(RoverConfig::PIN_I2C_SCL);
  if (sda_lvl == LOW && scl_lvl == HIGH) {
    pinMode(RoverConfig::PIN_I2C_SCL, OUTPUT);
    for (int p = 0; p < 9; ++p) {
      digitalWrite(RoverConfig::PIN_I2C_SCL, LOW);
      delayMicroseconds(5);
      digitalWrite(RoverConfig::PIN_I2C_SCL, HIGH);
      delayMicroseconds(5);
    }
    pinMode(RoverConfig::PIN_I2C_SCL, INPUT_PULLUP);
    delay(1);
    sda_lvl = digitalRead(RoverConfig::PIN_I2C_SDA);
    scl_lvl = digitalRead(RoverConfig::PIN_I2C_SCL);
  }
  Serial.printf("[CTRL] Pins ready, I2C idle SDA(19)=%d SCL(23)=%d\n", sda_lvl, scl_lvl);
  Serial.flush();

  Wire.setBufferSize(2048);
  Wire.begin(RoverConfig::PIN_I2C_SDA, RoverConfig::PIN_I2C_SCL);
  Wire.setClock(RoverConfig::I2C_CLOCK_DEFAULT_HZ);
  Wire.setTimeOut(120);
  bool current_i2c_1mhz = false;

  SemaphoreHandle_t i2c_mutex = xSemaphoreCreateMutex();

  uint8_t i2c_bitmap[16];
  memset(i2c_bitmap, 0, sizeof(i2c_bitmap));
  const SharedCommandState init_cmd = RoverState::getCommand();
  if (sda_lvl == HIGH && scl_lvl == HIGH) {
    ImuAhrs::begin(Wire, i2c_bitmap);
    Serial.println("[CTRL] ImuAhrs::begin done, starting async VL53L5CX task...");
  } else {
    Serial.println("[CTRL] WARN: I2C bus held LOW at boot - skipping initial scan, async ToF/IMU retry active");
  }
  Serial.flush();
  RearSensors::begin();
  TofManager::startBackgroundTask(Wire, i2c_mutex, init_cmd.requested_mode);
  Wire.setTimeOut(160);

  float odom_x_m = 0.0f;
  float odom_y_m = 0.0f;
  float odom_yaw_rad = 0.0f;
  float linear_vel_mps = 0.0f;
  float angular_vel_radps = 0.0f;
  float imu_dt_accum_sec = 0.0f;

  int32_t prev_left_ticks = 0;
  int32_t prev_right_ticks = 0;
  OdometryFusion::State odom_fusion;
  odom_fusion.reset();
  bool brownout_decayed = false;
  uint32_t last_tof_dropouts = TofManager::getDropoutCount();
  uint32_t last_tof_sag_ms = 0;
  float shaped_thr = 0.0f;
  float shaped_str = 0.0f;

  int16_t applied_left_permille = 0;
  int16_t applied_right_permille = 0;

  uint32_t handled_zero_odom_id = init_cmd.zero_odom_req_id;
  uint32_t handled_recalib_id = init_cmd.recalib_imu_req_id;
  uint32_t handled_scan_360_id = init_cmd.scan_360_req_id;

  bool scan_360_active = false;
  float scan_360_accum_rad = 0.0f;
  uint32_t scan_360_start_ms = 0;

  AutoEscape::State auto_escape;
  AutoEscape::CasterStuckMonitor caster_mon;
  BioNav::State bio_nav;
  AnimalBehavior::State animal_nav;
  AnimalBehavior::Output animal_out;
  auto_escape.reset();
  caster_mon.reset();
  bio_nav.reset();
  animal_nav.reset();
  g_local_map.reset(0.0f, 0.0f);
  uint32_t last_mapped_tof_frame = 0;
  uint32_t last_map_update_ms = 0;
  uint32_t last_visit_mark_ms = 0;
  uint32_t last_visit_decay_ms = 0;

  HeadingHoldPid hpid;
  float nav_w_err_i = 0.0f;
  RearSensorSnapshot rear_snap;
  memset(&rear_snap, 0, sizeof(rear_snap));
  rear_snap.rear_mm = ROVER2WD_TOF_INVALID_MM;
  rear_snap.front_us_mm = ROVER2WD_TOF_INVALID_MM;
  rear_snap.side_left_mm = ROVER2WD_TOF_INVALID_MM;
  rear_snap.side_right_mm = ROVER2WD_TOF_INVALID_MM;

  uint32_t last_bench_print_ms = 0;
  uint32_t bench_cycle_origin_ms = millis();
  uint32_t prev_us = micros();

  TofSnapshot tof_snap;
  memset(&tof_snap, 0, sizeof(tof_snap));
  for (int i = 0; i < 64; ++i) {
    tof_snap.tof_mm[i] = ROVER2WD_TOF_INVALID_MM;
  }
  tof_snap.min_front_mm = ROVER2WD_TOF_INVALID_MM;
  tof_snap.left_clear_mm = ROVER2WD_TOF_INVALID_MM;
  tof_snap.right_clear_mm = ROVER2WD_TOF_INVALID_MM;

  TickType_t last_wake = xTaskGetTickCount();

  ImuSample last_imu;
  uint8_t prev_active_mode = 255;
  uint8_t amap_stage = 0;
  uint32_t amap_stage_ms = 0;
  float amap_anchor_x = 0.0f;
  float amap_anchor_y = 0.0f;
  memset(&last_imu, 0, sizeof(last_imu));
  last_imu.quat_w = 1.0f;

  for (;;) {
    const uint32_t now_us = micros();
    float dt_sec = static_cast<float>(now_us - prev_us) * 1e-6f;
    prev_us = now_us;
    dt_sec = clampF(dt_sec, 0.001f, 0.050f);
    const uint32_t now_ms = millis();

    const SharedCommandState cmd = RoverState::getCommand();
    const SharedTuningState tuning = RoverState::getTuning();
    const SharedNetworkStatus net_status = RoverState::getNetworkStatus();

    if (tuning.i2c_1mhz != current_i2c_1mhz) {
      const uint32_t target_hz = tuning.i2c_1mhz
                                     ? RoverConfig::I2C_CLOCK_FAST_HZ
                                     : RoverConfig::I2C_CLOCK_DEFAULT_HZ;
      if (i2c_mutex == nullptr || xSemaphoreTake(i2c_mutex, pdMS_TO_TICKS(4)) == pdTRUE) {
        Wire.setClock(target_hz);
        TofManager::setTargetClockHz(target_hz);
        current_i2c_1mhz = tuning.i2c_1mhz;
        if (i2c_mutex != nullptr) xSemaphoreGive(i2c_mutex);
      }
    }

    if (cmd.recalib_imu_req_id != handled_recalib_id) {
      handled_recalib_id = cmd.recalib_imu_req_id;
      MotorDriver::emergencyStop();
      ImuAhrs::startCalibration();
    }

    static uint32_t last_imu_retry_ms = 0;
    if (!last_imu.imu_ok && (now_ms - last_imu_retry_ms) >= 2500u) {
      last_imu_retry_ms = now_ms;
      if (i2c_mutex == nullptr || xSemaphoreTake(i2c_mutex, pdMS_TO_TICKS(4)) == pdTRUE) {
        ImuAhrs::begin(Wire, i2c_bitmap);
        if (i2c_mutex != nullptr) xSemaphoreGive(i2c_mutex);
      }
    }

    imu_dt_accum_sec = clampF(imu_dt_accum_sec + dt_sec, 0.001f, 0.25f);
    if (i2c_mutex == nullptr || xSemaphoreTake(i2c_mutex, pdMS_TO_TICKS(4)) == pdTRUE) {
      last_imu = ImuAhrs::update(imu_dt_accum_sec, tuning.use_magnetometer, TofManager::isUploading());
      imu_dt_accum_sec = 0.0f;
      if (i2c_mutex != nullptr) xSemaphoreGive(i2c_mutex);
    }
    const uint32_t tof_dropouts = TofManager::getDropoutCount();
    if (tof_dropouts != last_tof_dropouts) {
      last_tof_dropouts = tof_dropouts;
      last_tof_sag_ms = now_ms;
      if (abs(applied_left_permille) >= 420 || abs(applied_right_permille) >= 420 ||
          (abs(applied_left_permille) + abs(applied_right_permille)) >= 760) {
        RoverState::raiseBrownoutLevel(3u);
        Serial.printf("[TOF] Sag under throttle (L=%d R=%d) -> brownout_lvl=%u\n",
                      applied_left_permille, applied_right_permille, RoverState::getBrownoutLevel());
      }
    }
    if (!brownout_decayed && now_ms >= 120000u) {
      RoverState::decayBrownoutLevel();
      brownout_decayed = true;
    } else if (RoverState::getBrownoutLevel() > 0u &&
               last_tof_sag_ms != 0u &&
               (now_ms - last_tof_sag_ms) >= 120000u) {
      RoverState::decayBrownoutLevel();
      last_tof_sag_ms = now_ms;
    }

    const ImuSample& imu = last_imu;
    const uint8_t active_mode = cmd.estop_latched ? static_cast<uint8_t>(MODE_ESTOP) : cmd.requested_mode;
    if (active_mode == MODE_TABLE && prev_active_mode != MODE_TABLE) {
      TableMode::reset(now_ms);
    }
    if (active_mode != prev_active_mode) {
      auto_escape.reset();
      caster_mon.reset();
      bio_nav.reset();
      animal_nav.reset(now_ms);
      amap_stage = 0;
      amap_stage_ms = now_ms;
      amap_anchor_x = odom_x_m;
      amap_anchor_y = odom_y_m;
    }
    prev_active_mode = active_mode;
    TofManager::update(active_mode, tuning.tof_pitch_deg, tof_snap);

    float imu_pitch_deg = 0.0f;
    if (imu.imu_ok && !imu.calibrating) {
      const float sinp = clampF(2.0f * (imu.quat_w * imu.quat_y - imu.quat_z * imu.quat_x), -1.0f, 1.0f);
      imu_pitch_deg = asinf(sinp) * 57.2957795f;
    }
    const int16_t avg_applied_fwd_pm = static_cast<int16_t>(
        (static_cast<int32_t>(applied_left_permille) + static_cast<int32_t>(applied_right_permille)) / 2);
    const bool rover_stationary_now = (abs(applied_left_permille) < 25 && abs(applied_right_permille) < 25) &&
                                      (fabsf(linear_vel_mps) < 0.02f) &&
                                      (!imu.imu_ok || fabsf(imu.gyro_z_radps) < 0.08f);
    RearSensors::update(now_ms,
                        rear_snap,
                        imu_pitch_deg,
                        rover_stationary_now,
                        tof_snap.tof_ok,
                        tof_snap.min_front_mm,
                        avg_applied_fwd_pm,
                        cmd.rear_guard_enabled);

    const bool rear_blocked = cmd.rear_guard_enabled && rear_snap.rear_blocked;
    const bool front_us_blocked = rear_snap.front_blocked;
    TofSnapshot nav_tof = tof_snap;
    const bool tof_clear_override = tof_snap.tof_ok && (tof_snap.min_front_mm >= 420u);
    if (front_us_blocked && !tof_clear_override && rear_snap.front_us_mm < nav_tof.min_front_mm) {
      nav_tof.min_front_mm = rear_snap.front_us_mm;
    }
    if (TofManager::isDeviceSeen()) {
      i2c_bitmap[0x29 >> 3] |= static_cast<uint8_t>(1u << (0x29 & 0x07u));
    } else {
      i2c_bitmap[0x29 >> 3] &= static_cast<uint8_t>(~(1u << (0x29 & 0x07u)));
    }

    if (cmd.zero_odom_req_id != handled_zero_odom_id) {
      handled_zero_odom_id = cmd.zero_odom_req_id;
      WheelEncoders::resetTicks();
      prev_left_ticks = 0;
      prev_right_ticks = 0;
      odom_fusion.reset();
      odom_x_m = 0.0f;
      odom_y_m = 0.0f;
      odom_yaw_rad = 0.0f;
      linear_vel_mps = 0.0f;
      angular_vel_radps = 0.0f;
      ImuAhrs::zeroYaw();
      last_imu.yaw_rad = 0.0f;
      g_local_map.reset(0.0f, 0.0f);
      auto_escape.reset();
      caster_mon.reset();
      bio_nav.reset();
      animal_nav.reset(now_ms);
    }

    int32_t left_ticks = 0;
    int32_t right_ticks = 0;
    WheelEncoders::readTicks(left_ticks, right_ticks);
    const int32_t d_left = left_ticks - prev_left_ticks;
    const int32_t d_right = right_ticks - prev_right_ticks;
    prev_left_ticks = left_ticks;
    prev_right_ticks = right_ticks;

    const float slots = static_cast<float>((tuning.encoder_slots > 0) ? tuning.encoder_slots : RoverConfig::ENC_DEFAULT_SLOTS);
    const float meters_per_tick = (TWO_PI_F * RoverConfig::WHEEL_RADIUS_M) / slots;
    const float wheel_sep = fmaxf(0.05f, tuning.wheel_separation_m);

    OdometryFusion::Input oin;
    oin.dt_sec = dt_sec;
    oin.d_left_ticks = d_left;
    oin.d_right_ticks = d_right;
    oin.meters_per_tick = meters_per_tick;
    oin.wheel_sep_m = wheel_sep;
    oin.applied_left_pm = applied_left_permille;
    oin.applied_right_pm = applied_right_permille;
    oin.single_enc_flag = ((tuning.flags & TUNE_FLAG_SINGLE_ENC) != 0);
    oin.imu_ok = imu.imu_ok && !imu.calibrating;
    oin.imu_yaw_rad = imu.yaw_rad;
    oin.gyro_z_radps = imu.gyro_z_radps;
    oin.accel_x_mps2 = imu.accel_x_mps2;
    oin.accel_y_mps2 = imu.accel_y_mps2;
    oin.tof_ok = tof_snap.tof_ok && ((now_ms - tof_snap.last_frame_ms) <= 800u);
    oin.tof_min_front_mm = tof_snap.min_front_mm;
    oin.external_slip_freeze = caster_mon.isSlipSuspected();

    const OdometryFusion::Output oout = odom_fusion.step(oin);
    const float d_yaw = oout.d_yaw_rad;
    odom_yaw_rad = oout.odom_yaw_rad;
    angular_vel_radps = oout.angular_vel_radps;
    const float ds_center = oout.ds_center_m;
    const float omega_enc = oout.omega_enc_radps;

    const bool freeze_odom = auto_escape.isCoasting() || oout.motion_frozen || caster_mon.isSlipSuspected();
    if (!freeze_odom) {
      const float mid_yaw = odom_yaw_rad - 0.5f * d_yaw;
      odom_x_m += ds_center * cosf(mid_yaw);
      odom_y_m += ds_center * sinf(mid_yaw);
      linear_vel_mps = 0.70f * linear_vel_mps + 0.30f * (ds_center / dt_sec);
    } else {
      linear_vel_mps = 0.0f;
    }

    const bool tof_alive_global = tof_snap.tof_ok && ((now_ms - tof_snap.last_frame_ms) <= 800u);
    const bool dual_enc_healthy = (oout.active_tier == 1u);
    bool caster_stuck_now = false;
    bool caster_rollback = false;
    float caster_ckpt_x = odom_x_m;
    float caster_ckpt_y = odom_y_m;
    if (auto_escape.phase == AutoEscape::Phase::NONE &&
        (active_mode == MODE_HIGH_SPEED_SCURVE ||
         active_mode == MODE_SEMI_AUTO_ASSIST ||
         active_mode == MODE_ROS2_NAV ||
         active_mode == MODE_AUTO_MAP ||
         active_mode == MODE_ANIMAL ||
         active_mode == MODE_MANUAL)) {
      caster_stuck_now = caster_mon.update(
          now_ms,
          dt_sec,
          imu.imu_ok && !imu.calibrating,
          imu.accel_x_mps2,
          imu.accel_y_mps2,
          imu.gyro_z_radps,
          imu.quat_w,
          imu.quat_x,
          imu.quat_y,
          imu.quat_z,
          odom_x_m,
          odom_y_m,
          odom_yaw_rad,
          applied_left_permille,
          applied_right_permille,
          odom_fusion.ever_saw_ticks,
          dual_enc_healthy,
          linear_vel_mps,
          ds_center,
          omega_enc,
          tof_alive_global,
          tof_snap.col_min_mm,
          rear_snap.front_ok && !rear_snap.front_floor_clutter,
          rear_snap.front_us_mm,
          rear_snap.rear_ok && !rear_snap.rear_floor_clutter,
          rear_snap.rear_mm,
          caster_rollback,
          caster_ckpt_x,
          caster_ckpt_y);
      if (caster_stuck_now && caster_rollback) {
        odom_x_m = caster_ckpt_x;
        odom_y_m = caster_ckpt_y;
        linear_vel_mps = 0.0f;
        bio_nav.reset();
      }
      if (active_mode == MODE_MANUAL) {
        caster_stuck_now = false;
      }
    } else {
      caster_mon.resetWindow();
    }

    if (!freeze_odom && !caster_stuck_now && fabsf(linear_vel_mps) > 0.04f &&
        (now_ms - last_visit_mark_ms) >= 350u) {
      last_visit_mark_ms = now_ms;
      g_local_map.markVisited(odom_x_m, odom_y_m, 8u);
    }
    if ((now_ms - last_visit_decay_ms) >= 6000u) {
      last_visit_decay_ms = now_ms;
      g_local_map.decayVisited(1u);
    }

    const bool tof_new_frame = tof_snap.tof_ok && (tof_snap.frame_count != last_mapped_tof_frame);
    if (tof_new_frame || ((now_ms - last_map_update_ms) >= 100u)) {
      if (tof_new_frame) last_mapped_tof_frame = tof_snap.frame_count;
      last_map_update_ms = now_ms;
      const bool rear_map_ok = rear_snap.rear_ok && !rear_snap.rear_floor_clutter;
      const bool front_map_ok = rear_snap.front_ok && !rear_snap.front_floor_clutter;
      g_local_map.updateFromSensors(
          odom_x_m, odom_y_m, odom_yaw_rad,
          tof_snap.tof_mm, tof_snap.tof_ok, tof_snap.resolution, tuning.tof_pitch_deg,
          rear_snap.rear_mm, rear_map_ok,
          rear_snap.front_us_mm, front_map_ok);
    }

    if (cmd.scan_360_req_id != handled_scan_360_id) {
      handled_scan_360_id = cmd.scan_360_req_id;
      if (active_mode != MODE_ESTOP && !imu.calibrating) {
        scan_360_active = true;
        scan_360_accum_rad = 0.0f;
        scan_360_start_ms = now_ms;
      }
    }
    if (active_mode == MODE_ESTOP) {
      scan_360_active = false;
      auto_escape.reset();
      caster_mon.reset();
      bio_nav.reset();
      animal_nav.reset(now_ms);
    }

    int16_t target_left = 0;
    int16_t target_right = 0;
    bool active_brake = false;
    const float max_cap = clampF(static_cast<float>(tuning.max_pwm_pct) * 10.0f,
                                 100.0f, static_cast<float>(RoverConfig::DRV_HARD_MAX_PWM_PCT) * 10.0f);
    const float auto_cap = fminf(max_cap, static_cast<float>(RoverConfig::DRV_AUTO_MAX_PWM_PCT) * 10.0f);
    bool use_auto_pwm_cap = false;
    const bool cmd_fresh = (cmd.last_cmd_ms != 0) && ((now_ms - cmd.last_cmd_ms) <= RoverConfig::CMD_VEL_WATCHDOG_MS);

    if (imu.calibrating) {
      target_left = 0;
      target_right = 0;
      bench_cycle_origin_ms = now_ms;
    } else if (active_mode == MODE_ESTOP) {
      target_left = 0;
      target_right = 0;
      active_brake = true;
    } else if (scan_360_active) {
      use_auto_pwm_cap = true;
      const float spin_step = (imu.imu_ok || dual_enc_healthy) ? fabsf(d_yaw) : (1.5f * dt_sec);
      scan_360_accum_rad += spin_step;
      if (scan_360_accum_rad >= TWO_PI_F || (now_ms - scan_360_start_ms) > 9000u) {
        scan_360_active = false;
        target_left = 0;
        target_right = 0;
        active_brake = true;
      } else {
        const int16_t spin_pwm = clampPermille(fminf(380.0f, auto_cap));
        target_left = static_cast<int16_t>(-spin_pwm);
        target_right = spin_pwm;
      }
    } else if (cmd.return_home_active && cmd_fresh) {
      use_auto_pwm_cap = true;
      const float dist_home = hypotf(odom_x_m, odom_y_m);
      if (dist_home > 0.08f) {
        const float goal_yaw = atan2f(-odom_y_m, -odom_x_m);
        const float yaw_err = wrapPi(goal_yaw - odom_yaw_rad);
        const float fwd_req = clampF(dist_home * 700.0f, 240.0f, fminf(520.0f, auto_cap));
        const float heading_bias = clampF(yaw_err * 320.0f, -450.0f, 450.0f);
        if ((tof_snap.tof_ok && nav_tof.min_front_mm < tuning.emergency_stop_mm) || front_us_blocked) {
          target_left = -380;
          target_right = 380;
          bio_nav.reset();
        } else if (tof_snap.tof_ok) {
          computeBioDrive(bio_nav, fwd_req, heading_bias, nav_tof, imu.imu_ok && !imu.calibrating,
                          odom_x_m, odom_y_m, odom_yaw_rad, imu.gyro_z_radps, dt_sec, tuning, auto_cap,
                          false, &g_local_map, now_ms, target_left, target_right);
        } else {
          target_left = clampPermille(fwd_req - heading_bias);
          target_right = clampPermille(fwd_req + heading_bias);
        }
      }
    } else {
      auto buildEscapeInput = [&]() -> AutoEscape::Input {
        AutoEscape::Input ei;
        ei.now_ms = now_ms;
        ei.dt_sec = dt_sec;
        ei.imu_ok = imu.imu_ok && !imu.calibrating;
        ei.enc_alive = odom_fusion.ever_saw_ticks && !oout.both_fault;
        ei.odom_x_m = odom_x_m;
        ei.odom_y_m = odom_y_m;
        ei.odom_yaw_rad = odom_yaw_rad;
        ei.linear_vel_mps = linear_vel_mps;
        ei.angular_vel_radps = angular_vel_radps;
        ei.applied_left_permille = applied_left_permille;
        ei.applied_right_permille = applied_right_permille;
        ei.min_front_mm = nav_tof.min_front_mm;
        ei.left_clear_mm = nav_tof.left_clear_mm;
        ei.right_clear_mm = nav_tof.right_clear_mm;
        ei.stop_mm = tuning.emergency_stop_mm;
        ei.max_cap = auto_cap;
        ei.rear_ok = rear_snap.rear_ok && !rear_snap.rear_floor_clutter;
        ei.rear_mm = rear_snap.rear_mm;
        ei.rear_blocked = rear_blocked;
        ei.caster_stuck = caster_stuck_now;
        ei.map = &g_local_map;
        return ei;
      };

      switch (active_mode) {
        case MODE_MANUAL: {
          auto_escape.reset();
          nav_w_err_i = 0.0f;
          if (cmd_fresh) {
            int16_t raw_thr = cmd.throttle_permille;
            int16_t raw_str = cmd.steer_permille;
            if (raw_thr == 0 && raw_str == 0 && ((cmd.s3_flags & S3_FLAG_AIR_GESTURE) != 0)) {
              raw_thr = clampPermille(static_cast<float>(-cmd.air_pitch_cdeg) / 3.0f);
              raw_str = clampPermille(static_cast<float>(cmd.air_roll_cdeg) / 3.0f);
            } else if (raw_thr == 0 && raw_str == 0 &&
                       (fabsf(cmd.linear_vel_mps) > 0.005f || fabsf(cmd.angular_vel_radps) > 0.01f)) {
              raw_thr = clampPermille((cmd.linear_vel_mps / RoverConfig::MAX_LINEAR_VEL_MPS) * 1000.0f);
              raw_str = clampPermille((-cmd.angular_vel_radps / RoverConfig::MAX_ANGULAR_VEL_RADPS) * 1000.0f);
            }
            if (abs(raw_thr) < 35) raw_thr = 0;
            if (abs(raw_str) < 35) raw_str = 0;
            const float u_thr = static_cast<float>(raw_thr) * 0.001f;
            const float u_str = static_cast<float>(raw_str) * 0.001f;
            const float goal_thr = (0.65f * u_thr + 0.35f * u_thr * fabsf(u_thr)) * 1000.0f;
            const float goal_str = (0.55f * u_str + 0.45f * u_str * fabsf(u_str)) * 1000.0f;
            const float slew = 3200.0f * dt_sec;
            shaped_thr += clampF(goal_thr - shaped_thr, -slew, slew);
            shaped_str += clampF(goal_str - shaped_str, -slew, slew);
            int16_t thr = clampPermille(shaped_thr);
            const int16_t str = clampPermille(shaped_str);

            const bool manual_front_block =
                front_us_blocked && !(tof_snap.tof_ok && tof_snap.min_front_mm >= 450u);
            if (thr < 0 && rear_blocked) {
              thr = 0;
              shaped_thr = 0.0f;
            } else if (thr > 0 && manual_front_block) {
              thr = 0;
              shaped_thr = 0.0f;
            }
            const float scale = max_cap / 1000.0f;
            const float fwd = static_cast<float>(thr) * scale;
            float ccw_corr = 0.0f;
            if (abs(str) <= 60 && abs(thr) >= 120) {
              const float hold_lim = fminf(150.0f, 0.38f * fabsf(fwd));
              ccw_corr = hpid.step(imu.imu_ok && !imu.calibrating, odom_yaw_rad,
                                   imu.gyro_z_radps, dt_sec, hold_lim, now_ms);
            } else {
              hpid.disarm(now_ms);
              if (imu.imu_ok && !imu.calibrating && abs(str) > 80) {
                const float w_target = (-static_cast<float>(str) / 1000.0f) * 3.0f;
                ccw_corr = clampF((w_target - imu.gyro_z_radps) * 16.0f, -0.18f * max_cap, 0.18f * max_cap);
              }
            }
            const float turn_cw = static_cast<float>(str) * scale * 0.85f - ccw_corr;
            target_left = clampPermille(fwd + turn_cw);
            target_right = clampPermille(fwd - turn_cw);
          } else {
            shaped_thr = 0.0f;
            shaped_str = 0.0f;
            hpid.disarm(now_ms);
          }
          break;
        }

        case MODE_HIGH_SPEED_SCURVE: {
          use_auto_pwm_cap = true;
          nav_w_err_i = 0.0f;
          const bool tof_alive = tof_snap.tof_ok && ((now_ms - tof_snap.last_frame_ms) <= 800u);
          if (!tof_alive) {
            auto_escape.reset();
            hpid.disarm(now_ms);
            target_left = 0;
            target_right = 0;
            break;
          }

          if (auto_escape.step(buildEscapeInput(), target_left, target_right, active_brake)) {
            hpid.disarm(now_ms);
            bio_nav.reset();
          } else {
            const float base_fwd = fminf(static_cast<float>(RoverConfig::SCURVE_BASE_SPEED_PERMILLE), auto_cap);
            computeBioDrive(bio_nav, base_fwd, 0.0f, nav_tof, imu.imu_ok && !imu.calibrating,
                            odom_x_m, odom_y_m, odom_yaw_rad, imu.gyro_z_radps, dt_sec, tuning, auto_cap,
                            true, &g_local_map, now_ms, target_left, target_right);
          }
          break;
        }

        case MODE_SEMI_AUTO_ASSIST: {
          use_auto_pwm_cap = true;
          nav_w_err_i = 0.0f;
          if (!cmd_fresh) {
            auto_escape.reset();
            hpid.disarm(now_ms);
            target_left = 0;
            target_right = 0;
            break;
          }

          int16_t thr = cmd.throttle_permille;
          int16_t str = cmd.steer_permille;
          if (thr == 0 && fabsf(cmd.linear_vel_mps) > 0.005f) {
            thr = clampPermille((cmd.linear_vel_mps / RoverConfig::MAX_LINEAR_VEL_MPS) * 1000.0f);
          }
          if (str == 0 && fabsf(cmd.angular_vel_radps) > 0.01f) {
            str = clampPermille((-cmd.angular_vel_radps / RoverConfig::MAX_ANGULAR_VEL_RADPS) * 1000.0f);
          }

          const float scale = auto_cap / 1000.0f;
          if (thr <= 30) {
            auto_escape.reset();
            hpid.disarm(now_ms);
            if (thr < 0 && rear_blocked) {
              thr = 0;
              active_brake = (rear_snap.rear_mm < RoverConfig::REAR_US_HARD_STOP_MM);
            } else if (thr > 0 && front_us_blocked) {
              thr = 0;
              active_brake = (rear_snap.front_us_mm < RoverConfig::FRONT_US_HARD_STOP_MM);
            }
            const float fwd = static_cast<float>(thr) * scale;
            const float turn_cw = static_cast<float>(str) * scale * 0.70f;
            target_left = clampPermille(fwd + turn_cw);
            target_right = clampPermille(fwd - turn_cw);
            break;
          }

          const bool tof_alive = tof_snap.tof_ok && ((now_ms - tof_snap.last_frame_ms) <= 800u);
          if (!tof_alive) {
            auto_escape.reset();
            target_left = 0;
            target_right = 0;
            break;
          }

          if (auto_escape.step(buildEscapeInput(), target_left, target_right, active_brake)) {
            hpid.disarm(now_ms);
            bio_nav.reset();
          } else {
            const float user_fwd = static_cast<float>(thr) * scale;
            const float user_ccw = -static_cast<float>(str) * scale * 0.65f;
            computeBioDrive(bio_nav, user_fwd, user_ccw, nav_tof, imu.imu_ok && !imu.calibrating,
                            odom_x_m, odom_y_m, odom_yaw_rad, imu.gyro_z_radps, dt_sec, tuning, auto_cap,
                            false, &g_local_map, now_ms, target_left, target_right);
          }
          break;
        }

        case MODE_ROS2_NAV: {
          const bool pc_nav_active = (cmd.last_pc_drive_ms != 0) &&
                                     ((now_ms - cmd.last_pc_drive_ms) <= 650u) &&
                                     (fabsf(cmd.linear_vel_mps) > 0.005f || fabsf(cmd.angular_vel_radps) > 0.01f);
          const bool s3_alive = (cmd.last_s3_cmd_ms != 0) && ((now_ms - cmd.last_s3_cmd_ms) <= 800u);
          const bool pc_recent = (cmd.last_pc_cmd_ms != 0) && ((now_ms - cmd.last_pc_cmd_ms) <= 3000u);

          if (pc_nav_active) {
            auto_escape.reset();
            hpid.disarm(now_ms);
            float v = cmd.linear_vel_mps;
            const float w = cmd.angular_vel_radps;
            if (v > 0.02f &&
                (front_us_blocked ||
                 (tof_snap.tof_ok &&
                  nav_tof.min_front_mm < static_cast<uint16_t>((tuning.emergency_stop_mm * 3u) / 4u)))) {
              v = 0.0f;
              active_brake = front_us_blocked;
            } else if (v < -0.02f && rear_blocked) {
              v = 0.0f;
              active_brake = true;
            }
            const float v_left = v - 0.5f * w * wheel_sep;
            const float v_right = v + 0.5f * w * wheel_sep;
            float ff_left = (v_left / RoverConfig::MAX_LINEAR_VEL_MPS) * max_cap;
            float ff_right = (v_right / RoverConfig::MAX_LINEAR_VEL_MPS) * max_cap;

            if (imu.imu_ok && (fabsf(v) > 0.01f || fabsf(w) > 0.02f)) {
              const float w_err = clampF(w - angular_vel_radps, -2.5f, 2.5f);
              nav_w_err_i = clampF(nav_w_err_i + w_err * dt_sec, -0.6f, 0.6f);
              const float yaw_trim = w_err * 85.0f + nav_w_err_i * 18.0f;
              ff_left -= yaw_trim;
              ff_right += yaw_trim;
            } else {
              nav_w_err_i = 0.0f;
            }

            target_left = clampPermille(ff_left);
            target_right = clampPermille(ff_right);
          } else if (s3_alive && !pc_recent) {
            use_auto_pwm_cap = true;
            // Standalone onboard 8x8 ToF + 2D local map frontier explorer when driven from S3 battery without PC
            nav_w_err_i = 0.0f;
            const bool tof_alive = tof_snap.tof_ok && ((now_ms - tof_snap.last_frame_ms) <= 800u);
            if (!tof_alive) {
              auto_escape.reset();
              hpid.disarm(now_ms);
              target_left = 0;
              target_right = 0;
              break;
            }
            if (auto_escape.step(buildEscapeInput(), target_left, target_right, active_brake)) {
              hpid.disarm(now_ms);
              bio_nav.reset();
            } else {
              const float base_fwd = fminf(640.0f, auto_cap);
              computeBioDrive(bio_nav, base_fwd, 0.0f, nav_tof, imu.imu_ok && !imu.calibrating,
                              odom_x_m, odom_y_m, odom_yaw_rad, imu.gyro_z_radps, dt_sec, tuning, auto_cap,
                              true, &g_local_map, now_ms, target_left, target_right);
            }
          } else {
            auto_escape.reset();
            hpid.disarm(now_ms);
            nav_w_err_i = 0.0f;
            target_left = 0;
            target_right = 0;
          }
          break;
        }

        case MODE_AUTO_MAP: {
          use_auto_pwm_cap = true;
          const float map_cap = fminf(440.0f, auto_cap);
          const bool pc_nav_active = (cmd.last_pc_drive_ms != 0) &&
                                     ((now_ms - cmd.last_pc_drive_ms) <= 650u) &&
                                     (fabsf(cmd.linear_vel_mps) > 0.005f || fabsf(cmd.angular_vel_radps) > 0.01f);
          const bool pc_supervising = (cmd.last_pc_cmd_ms != 0) && ((now_ms - cmd.last_pc_cmd_ms) <= 1500u);

          if (pc_nav_active) {
            auto_escape.reset();
            hpid.disarm(now_ms);
            float v = clampF(cmd.linear_vel_mps, -0.24f, 0.24f);
            const float w = clampF(cmd.angular_vel_radps, -0.50f, 0.50f);
            if (v > 0.02f &&
                (front_us_blocked ||
                 (tof_snap.tof_ok &&
                  nav_tof.min_front_mm < static_cast<uint16_t>((tuning.emergency_stop_mm * 3u) / 4u)))) {
              v = 0.0f;
              active_brake = front_us_blocked;
            } else if (v < -0.02f && rear_blocked) {
              v = 0.0f;
              active_brake = true;
            }
            const float v_left = v - 0.5f * w * wheel_sep;
            const float v_right = v + 0.5f * w * wheel_sep;
            float ff_left = (v_left / RoverConfig::MAX_LINEAR_VEL_MPS) * max_cap;
            float ff_right = (v_right / RoverConfig::MAX_LINEAR_VEL_MPS) * max_cap;

            if (imu.imu_ok && (fabsf(v) > 0.01f || fabsf(w) > 0.02f)) {
              const float w_err = clampF(w - angular_vel_radps, -2.0f, 2.0f);
              nav_w_err_i = clampF(nav_w_err_i + w_err * dt_sec, -0.5f, 0.5f);
              const float yaw_trim = w_err * 85.0f + nav_w_err_i * 18.0f;
              ff_left -= yaw_trim;
              ff_right += yaw_trim;
            } else {
              nav_w_err_i = 0.0f;
            }
            target_left = clampPermille(clampF(ff_left, -map_cap, map_cap));
            target_right = clampPermille(clampF(ff_right, -map_cap, map_cap));
          } else if (pc_supervising) {
            auto_escape.reset();
            hpid.disarm(now_ms);
            nav_w_err_i = 0.0f;
            target_left = 0;
            target_right = 0;
          } else {
            nav_w_err_i = 0.0f;
            const bool tof_alive = tof_snap.tof_ok && ((now_ms - tof_snap.last_frame_ms) <= 800u);
            if (!tof_alive) {
              auto_escape.reset();
              hpid.disarm(now_ms);
              target_left = 0;
              target_right = 0;
              break;
            }
            if (auto_escape.step(buildEscapeInput(), target_left, target_right, active_brake)) {
              hpid.disarm(now_ms);
              bio_nav.reset();
              amap_stage = 0;
              amap_stage_ms = now_ms;
              amap_anchor_x = odom_x_m;
              amap_anchor_y = odom_y_m;
              break;
            }
            const float dist_moved = hypotf(odom_x_m - amap_anchor_x, odom_y_m - amap_anchor_y);
            if (amap_stage == 0) {
              if (dist_moved >= 1.10f || (now_ms - amap_stage_ms) >= 7500u) {
                amap_stage = 1;
                amap_stage_ms = now_ms;
                target_left = 0;
                target_right = 0;
              } else {
                const float base_fwd = fminf(360.0f, map_cap);
                computeBioDrive(bio_nav, base_fwd, 0.0f, nav_tof, imu.imu_ok && !imu.calibrating,
                                odom_x_m, odom_y_m, odom_yaw_rad, imu.gyro_z_radps, dt_sec, tuning, fminf(420.0f, map_cap),
                                true, &g_local_map, now_ms, target_left, target_right);
              }
            } else if (amap_stage == 1) {
              target_left = 0;
              target_right = 0;
              if ((now_ms - amap_stage_ms) >= 450u) {
                amap_stage = 2;
                amap_stage_ms = now_ms;
              }
            } else if (amap_stage == 2) {
              const int16_t sweep_pwm = clampPermille(fminf(240.0f, map_cap));
              target_left = static_cast<int16_t>(-sweep_pwm);
              target_right = sweep_pwm;
              if ((now_ms - amap_stage_ms) >= 1200u) {
                amap_stage = 3;
                amap_stage_ms = now_ms;
              }
            } else if (amap_stage == 3) {
              const int16_t sweep_pwm = clampPermille(fminf(240.0f, map_cap));
              target_left = sweep_pwm;
              target_right = static_cast<int16_t>(-sweep_pwm);
              if ((now_ms - amap_stage_ms) >= 1200u) {
                amap_stage = 0;
                amap_stage_ms = now_ms;
                amap_anchor_x = odom_x_m;
                amap_anchor_y = odom_y_m;
                bio_nav.reset();
              }
            } else {
              amap_stage = 0;
              amap_stage_ms = now_ms;
            }
          }
          break;
        }

        case MODE_TABLE: {
          use_auto_pwm_cap = true;
          auto_escape.reset();
          hpid.disarm(now_ms);
          TableInput ti;
          ti.tof = &nav_tof;
          ti.now_ms = now_ms;
          ti.imu_ok = imu.imu_ok && !imu.calibrating;
          ti.ax = imu.accel_x_mps2;
          ti.ay = imu.accel_y_mps2;
          ti.az = imu.accel_z_mps2;
          ti.yaw_rad = odom_yaw_rad;
          ti.gyro_z_radps = imu.gyro_z_radps;
          ti.ds_center_m = ds_center;
          ti.cruise_permille = clampPermille(fminf(static_cast<float>(RoverConfig::TABLE_CRUISE_PERMILLE), auto_cap));
          ti.turn_permille = clampPermille(fminf(static_cast<float>(RoverConfig::TABLE_TURN_PERMILLE), auto_cap));
          ti.rear_blocked = rear_blocked;
          ti.front_us_blocked = front_us_blocked;
          const TableOutput to = TableMode::update(ti);
          target_left = to.left;
          target_right = to.right;
          active_brake = to.brake;
          break;
        }

        case MODE_ANIMAL: {
          use_auto_pwm_cap = true;
          hpid.disarm(now_ms);
          if (auto_escape.step(buildEscapeInput(), target_left, target_right, active_brake)) {
            bio_nav.reset();
            animal_nav.reset(now_ms);
          } else {
            float imu_roll_deg = 0.0f;
            if (imu.imu_ok && !imu.calibrating) {
              const float sinr_cosp = 2.0f * (imu.quat_w * imu.quat_x + imu.quat_y * imu.quat_z);
              const float cosr_cosp = 1.0f - 2.0f * (imu.quat_x * imu.quat_x + imu.quat_y * imu.quat_y);
              imu_roll_deg = atan2f(sinr_cosp, cosr_cosp) * 57.2957795f;
            }
            AnimalBehavior::Input ain{};
            ain.now_ms = now_ms;
            ain.dt_sec = dt_sec;
            ain.tof_ok = tof_snap.tof_ok && ((now_ms - tof_snap.last_frame_ms) <= 800u);
            for (int c = 0; c < 8; ++c) ain.col_min_mm[c] = nav_tof.col_min_mm[c];
            ain.min_front_mm = nav_tof.min_front_mm;
            ain.left_clear_mm = nav_tof.left_clear_mm;
            ain.right_clear_mm = nav_tof.right_clear_mm;
            ain.front_us_blocked = front_us_blocked;
            ain.rear_ok = rear_snap.rear_ok && !rear_snap.rear_floor_clutter;
            ain.rear_mm = rear_snap.rear_mm;
            ain.rear_blocked = rear_blocked;
            ain.imu_ok = imu.imu_ok && !imu.calibrating;
            ain.ax = imu.accel_x_mps2;
            ain.ay = imu.accel_y_mps2;
            ain.az = imu.accel_z_mps2;
            ain.roll_deg = imu_roll_deg;
            ain.pitch_deg = imu_pitch_deg;
            ain.yaw_rad = odom_yaw_rad;
            ain.gz_radps = imu.gyro_z_radps;
            ain.odom_x_m = odom_x_m;
            ain.odom_y_m = odom_y_m;
            ain.stop_mm = tuning.emergency_stop_mm;
            ain.max_cap_pm = fminf(480.0f, auto_cap);
            ain.scurve_kp = tuning.scurve_kp;
            ain.map = &g_local_map;
            animal_out = animal_nav.step(ain, bio_nav);
            target_left = animal_out.left_pm;
            target_right = animal_out.right_pm;
            active_brake = animal_out.active_brake;
          }
          break;
        }

        case MODE_BENCH_TEST: {
          auto_escape.reset();
          const uint32_t phase_ms = (now_ms - bench_cycle_origin_ms) % 8000u;
          const int16_t pulse = clampPermille(fminf(280.0f, max_cap));
          if (phase_ms < 1000u) {
            target_left = pulse;
            target_right = 0;
          } else if (phase_ms >= 2000u && phase_ms < 3000u) {
            target_left = static_cast<int16_t>(-pulse);
            target_right = 0;
          } else if (phase_ms >= 4000u && phase_ms < 5000u) {
            target_left = 0;
            target_right = pulse;
          } else if (phase_ms >= 6000u && phase_ms < 7000u) {
            target_left = 0;
            target_right = static_cast<int16_t>(-pulse);
          } else {
            target_left = 0;
            target_right = 0;
          }
          break;
        }

        default: {
          target_left = 0;
          target_right = 0;
          break;
        }
      }
    }

    SharedTuningState eff_tuning = tuning;
    if ((use_auto_pwm_cap || (auto_escape.phase != AutoEscape::Phase::NONE)) &&
        eff_tuning.max_pwm_pct > RoverConfig::DRV_AUTO_MAX_PWM_PCT) {
      eff_tuning.max_pwm_pct = RoverConfig::DRV_AUTO_MAX_PWM_PCT;
    }
    if (TofManager::isUploading()) {
      const int16_t rec_cap = static_cast<int16_t>(RoverConfig::DRV_TOF_RECOVERY_CAP_PERMILLE);
      target_left = clampPermille(fmaxf(-static_cast<float>(rec_cap), fminf(static_cast<float>(rec_cap), static_cast<float>(target_left))));
      target_right = clampPermille(fmaxf(-static_cast<float>(rec_cap), fminf(static_cast<float>(rec_cap), static_cast<float>(target_right))));
      if (eff_tuning.max_pwm_pct > 35u) {
        eff_tuning.max_pwm_pct = 35u;
      }
    }

    const float eff_wheel_spd = odom_fusion.ever_saw_ticks
                                    ? ((oout.motion_frozen || caster_mon.isSlipSuspected()) ? 0.0f : fabsf(linear_vel_mps))
                                    : ((imu.imu_ok && !oout.motion_frozen && !caster_mon.isSlipSuspected() && fabsf(linear_vel_mps) > 0.05f)
                                           ? fminf(0.50f, fabsf(linear_vel_mps))
                                           : 0.0f);

    MotorDriver::update(target_left,
                        target_right,
                        eff_tuning,
                        dt_sec,
                        active_brake,
                        applied_left_permille,
                        applied_right_permille,
                        eff_wheel_spd);

    uint8_t status_flags = 0;
    if (tof_snap.tof_ok) status_flags |= STATUS_TOF_OK;
    if (imu.imu_ok) status_flags |= STATUS_IMU_OK;
    if (imu.mag_ok) status_flags |= STATUS_MAG_OK;
    if (tuning.use_magnetometer && imu.mag_ok) status_flags |= STATUS_USE_MAG;
    if (net_status.espnow_ready) status_flags |= STATUS_ESPNOW_READY;
    if (dual_enc_healthy || (!odom_fusion.ever_saw_ticks &&
                             ((tuning.flags & TUNE_FLAG_SINGLE_ENC) == 0) &&
                             !oout.left_fault && !oout.right_fault)) {
      status_flags |= STATUS_ENC_DUAL;
    }
    if (active_mode == MODE_ESTOP) status_flags |= STATUS_ESTOP_ACTIVE;
    if (scan_360_active || (auto_escape.phase == AutoEscape::Phase::SCAN_360)) {
      status_flags |= STATUS_360_SPIN_ACTIVE;
    }

    SharedCore1Metrics metrics;
    memset(&metrics, 0, sizeof(metrics));
    metrics.active_mode = active_mode;
    metrics.status_flags = status_flags;
    metrics.tof_resolution = tof_snap.resolution;
    metrics.odom_x_m = odom_x_m;
    metrics.odom_y_m = odom_y_m;
    metrics.odom_yaw_rad = odom_yaw_rad;
    metrics.linear_vel_mps = linear_vel_mps;
    metrics.angular_vel_radps = angular_vel_radps;
    metrics.enc_left_ticks = left_ticks;
    metrics.enc_right_ticks = right_ticks;
    metrics.pwm_left_permille = applied_left_permille;
    metrics.pwm_right_permille = applied_right_permille;
    metrics.quat_w = imu.quat_w;
    metrics.quat_x = imu.quat_x;
    metrics.quat_y = imu.quat_y;
    metrics.quat_z = imu.quat_z;
    metrics.gyro_x_radps = imu.gyro_x_radps;
    metrics.gyro_y_radps = imu.gyro_y_radps;
    metrics.gyro_z_radps = imu.gyro_z_radps;
    metrics.accel_x_mps2 = imu.accel_x_mps2;
    metrics.accel_y_mps2 = imu.accel_y_mps2;
    metrics.accel_z_mps2 = imu.accel_z_mps2;
    metrics.battery_mv = RoverConfig::DEFAULT_BATTERY_MV;
    metrics.battery_pct = batteryMvToPct(metrics.battery_mv);
    metrics.imu_i2c_addr = imu.imu_addr;
    metrics.mag_i2c_addr = imu.mag_addr;
    memcpy(metrics.tof_mm, tof_snap.tof_mm, sizeof(metrics.tof_mm));
    metrics.min_front_mm = tof_snap.min_front_mm;
    metrics.left_clear_mm = tof_snap.left_clear_mm;
    metrics.right_clear_mm = tof_snap.right_clear_mm;
    metrics.rear_mm = (rear_snap.rear_floor_clutter && !rear_blocked) ? ROVER2WD_TOF_INVALID_MM : rear_snap.rear_mm;
    metrics.side_left_mm = (rear_snap.front_floor_clutter && !front_us_blocked) ? ROVER2WD_TOF_INVALID_MM : rear_snap.side_left_mm;
    metrics.side_right_mm = rear_snap.side_right_mm;
    metrics.aux_sensor_mask = static_cast<uint8_t>(rear_snap.sensor_mask | (rear_blocked ? AUX_FLAG_REAR_STOP : 0u));
    metrics.aux_cliff_mask = rear_snap.cliff_mask;
    memcpy(metrics.i2c_found_bitmap, i2c_bitmap, sizeof(i2c_bitmap));
    metrics.imu_calibrating = imu.calibrating;

    RoverState::publishCore1Metrics(metrics);

    updateStatusLed(active_mode, imu.calibrating, now_ms);

    if ((now_ms - last_bench_print_ms) >= (active_mode == MODE_BENCH_TEST ? 500u : 1500u)) {
      last_bench_print_ms = now_ms;
      if (!RoverState::isSerialBinaryActive()) {
        printBenchDiagnostics(metrics, net_status);
        if (active_mode == MODE_TABLE) {
          Serial.printf("[TABLE] phase=%s zones=%u bad=%u edges=%u\n",
                        TableMode::phaseName(),
                        TableMode::baselineZones(),
                        TableMode::lastBadZones(),
                        TableMode::edgeCount());
        } else if (active_mode == MODE_ANIMAL) {
          Serial.printf("[ANIMAL] mood=%s cur=%.2f caut=%.2f ene=%.2f\n",
                        AnimalBehavior::moodName(animal_out.mood),
                        animal_out.curiosity,
                        animal_out.caution,
                        animal_out.energy);
        }
      }
    }

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
  }
}

}  // namespace

namespace ControlTask {

void startTask() {
  xTaskCreatePinnedToCore(core1TaskEntry, "rt_core1", 16384, nullptr, 5, nullptr, 1);
}

}  // namespace ControlTask
