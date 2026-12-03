#pragma once

#include <stdint.h>

namespace RoverConfig {

static constexpr uint8_t PIN_ONBOARD_LED = 22;

static constexpr uint8_t PIN_I2C_SDA = 19;
static constexpr uint8_t PIN_I2C_SCL = 23;
static constexpr uint32_t I2C_CLOCK_DEFAULT_HZ = 400000u;
static constexpr uint32_t I2C_CLOCK_FAST_HZ = 1000000u;
static constexpr uint8_t PIN_TOF_LPN = 18;
static constexpr uint8_t PIN_FRONT_US_TRIG = 4;
static constexpr uint8_t PIN_FRONT_US_ECHO = 34;
static constexpr uint8_t PIN_REAR_US_TRIG = 5;
static constexpr uint8_t PIN_REAR_US_ECHO = 35;
static constexpr uint16_t FRONT_US_STOP_MM = 200u;
static constexpr uint16_t FRONT_US_HARD_STOP_MM = 105u;
static constexpr uint16_t REAR_GUARD_STOP_MM = 180u;
static constexpr uint16_t REAR_US_HARD_STOP_MM = 105u;
static constexpr uint16_t REAR_GUARD_CLEAR_MIN_MM = 220u;
static constexpr float US_MOUNT_HEIGHT_MM = 55.0f;
static constexpr float US_HALF_CONE_DEG = 15.0f;

static constexpr uint8_t PIN_DRV_LEFT_IN1 = 25;
static constexpr uint8_t PIN_DRV_LEFT_IN2 = 26;
static constexpr uint8_t PIN_DRV_LEFT_IN2_ALT = 13;
static constexpr uint8_t PIN_DRV_RIGHT_IN3 = 27;
static constexpr uint8_t PIN_DRV_RIGHT_IN4 = 14;
static constexpr uint8_t PIN_DRV_RIGHT_IN4_ALT = 16;
static constexpr uint32_t DRV_PWM_FREQ_HZ = 18000u;
static constexpr uint8_t DRV_PWM_RES_BITS = 10u;
static constexpr uint32_t DRV_PWM_MAX_DUTY = (1u << DRV_PWM_RES_BITS) - 1u;
static constexpr uint8_t DRV_DEFAULT_MAX_PWM_PCT = 85u;
static constexpr uint8_t DRV_HARD_MAX_PWM_PCT = 95u;
static constexpr uint8_t DRV_AUTO_MAX_PWM_PCT = 58u;
static constexpr uint16_t DRV_MIN_MOVE_PERMILLE = 260u;
static constexpr uint16_t DRV_TOF_RECOVERY_CAP_PERMILLE = 320u;
static constexpr uint32_t DRV_SOFT_START_RAMP_MS = 460u;
static constexpr uint32_t DRV_DECEL_RAMP_MS = 180u;
static constexpr uint32_t DRV_REVERSE_DEADTIME_MS = 160u;
static constexpr uint32_t DRV_LAUNCH_STAGGER_MS = 45u;
static constexpr uint32_t TOF_STALL_TIMEOUT_MS = 1000u;

static constexpr uint8_t PIN_ENC_LEFT_DO = 32;
static constexpr uint8_t PIN_ENC_RIGHT_DO = 33;
static constexpr uint16_t ENC_DEFAULT_SLOTS = 20u;
static constexpr int64_t ENC_DEBOUNCE_MIN_US = 2200;

static constexpr float WHEEL_RADIUS_M = 0.0325f;
static constexpr float DEFAULT_WHEEL_SEPARATION_M = 0.136f;

static constexpr float TOF_MOUNT_Z_MM = 155.0f;
static constexpr float TOF_DEFAULT_PITCH_DEG = 0.0f;
static constexpr float TOF_FOV_DEG = 45.0f;
static constexpr float GROUND_FILTER_MARGIN_MM = 35.0f;

static constexpr uint32_t IMU_BOOT_CALIB_MS = 1500u;
static constexpr float IMU_MADGWICK_BETA = 0.08f;

static constexpr float MAX_LINEAR_VEL_MPS = 0.95f;
static constexpr float MAX_ANGULAR_VEL_RADPS = 4.20f;
static constexpr uint32_t CMD_VEL_WATCHDOG_MS = 500u;

static constexpr float SCURVE_DEFAULT_KP = 0.85f;
static constexpr int16_t SCURVE_BASE_SPEED_PERMILLE = 620;
static constexpr uint16_t SCURVE_DEFAULT_STOP_MM = 250u;
static constexpr uint16_t SCURVE_CAUTION_SLOW_MM = 550u;
static constexpr uint16_t SCURVE_CLEAR_CRUISE_MM = 950u;
static constexpr uint32_t SCURVE_REVERSE_ESCAPE_MS = 380u;
static constexpr uint32_t SCURVE_PIVOT_ESCAPE_MS = 420u;
static constexpr uint32_t SCURVE_STALL_DETECT_MS = 650u;

static constexpr int16_t TABLE_CRUISE_PERMILLE = 320;
static constexpr int16_t TABLE_TURN_PERMILLE = 400;

static constexpr uint16_t DEFAULT_BATTERY_MV = 7800u;
static constexpr uint32_t TELEM_INTERVAL_NORMAL_MS = 40u;
static constexpr uint32_t TELEM_INTERVAL_HIGHSPEED_MS = 50u;
static constexpr uint32_t ESPNOW_TELEM_INTERVAL_MS = 50u;

}  // namespace RoverConfig
