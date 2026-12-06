#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ROVER2WD_SOF0            0xA5u
#define ROVER2WD_SOF1            0x5Au
#define ROVER2WD_PROTO_VERSION   1u
#define ROVER2WD_ESPNOW_MAGIC    0xA7u

#define ROVER2WD_UDP_CMD_PORT    14550u
#define ROVER2WD_UDP_TELEM_PORT  14551u

#define ROVER2WD_TOF_INVALID_MM  4000u
#define ROVER2WD_TOF_CELLS_4X4   16u
#define ROVER2WD_TOF_CELLS_8X8   64u

typedef enum : uint8_t {
  MODE_MANUAL            = 0,
  MODE_HIGH_SPEED_SCURVE = 1,
  MODE_SEMI_AUTO_ASSIST  = 2,
  MODE_ROS2_NAV          = 3,
  MODE_BENCH_TEST        = 4,
  MODE_TABLE             = 5,
  MODE_AUTO_MAP          = 6,
  MODE_ANIMAL            = 7,
  MODE_ESTOP             = 255
} RoverMode;

typedef enum : uint8_t {
  PKT_PC_TO_ROVER_CMD      = 0x01,
  PKT_PC_TO_ROVER_TUNING   = 0x02,
  PKT_ROVER_TO_PC_TELEM    = 0x10,
  PKT_ROVER_TO_PC_AUX      = 0x11,
  PKT_ESPNOW_S3_CMD        = 0xE1,
  PKT_ESPNOW_ROVER_TELEM   = 0xE2,
  PKT_ESPNOW_ROVER_TOF_GRID = 0xE3,
  PKT_ESPNOW_ROVER_AUX     = 0xE4
} RoverPktType;

// Aux rear / blind-spot sensor flags (RoverToAuxSensors.sensor_mask)
#define AUX_SENS_US_REAR         (1u << 0)
#define AUX_SENS_L0X_REAR        (1u << 1)
#define AUX_SENS_L0X_LEFT        (1u << 2)
#define AUX_SENS_US_FRONT        AUX_SENS_L0X_LEFT
#define AUX_SENS_L0X_RIGHT       (1u << 3)
#define AUX_SENS_CLIFF_REAR      (1u << 4)
#define AUX_FLAG_REAR_STOP       (1u << 5)

// Optional feature flags packed in S3ToRoverCmd.reserved
#define S3_RESV_REAR_GUARD_OFF   (1u << 0)
#define S3_RESV_MODE_EXPLICIT    (1u << 1)
#define S3_RESV_PWM_EXPLICIT     (1u << 2)

// Command bitflags (PcToRoverCmd.cmd_flags)
#define CMD_FLAG_ESTOP           (1u << 0)
#define CMD_FLAG_360_SCAN_SPIN   (1u << 1)
#define CMD_FLAG_ZERO_ODOM       (1u << 2)
#define CMD_FLAG_RECALIB_IMU     (1u << 3)
#define CMD_FLAG_USE_MAG         (1u << 4)
#define CMD_FLAG_I2C_1MHZ        (1u << 5)
#define CMD_FLAG_EXPLICIT_MODE   (1u << 6)

// Tuning bitflags (PcToRoverTuning.flags)
#define TUNE_FLAG_USE_MAG        (1u << 0)
#define TUNE_FLAG_SINGLE_ENC     (1u << 1)
#define TUNE_FLAG_I2C_1MHZ       (1u << 2)
#define TUNE_FLAG_INVERT_LEFT    (1u << 3)
#define TUNE_FLAG_INVERT_RIGHT   (1u << 4)

// Status bitflags (RoverToPcTelemetry.status_flags & RoverToS3Telemetry.status_flags)
#define STATUS_TOF_OK            (1u << 0)
#define STATUS_IMU_OK            (1u << 1)
#define STATUS_MAG_OK            (1u << 2)
#define STATUS_USE_MAG           (1u << 3)
#define STATUS_ESPNOW_READY      (1u << 4)
#define STATUS_ENC_DUAL          (1u << 5)
#define STATUS_ESTOP_ACTIVE      (1u << 6)
#define STATUS_360_SPIN_ACTIVE   (1u << 7)

// Phase 2 S3 ESP-NOW command flags (S3ToRoverCmd.flags)
#define S3_FLAG_ESTOP            (1u << 0)
#define S3_FLAG_DEADMAN_HELD     (1u << 1)
#define S3_FLAG_AIR_GESTURE      (1u << 2)
#define S3_FLAG_360_SCAN         (1u << 3)
#define S3_FLAG_RETURN_HOME      (1u << 4)
#define S3_FLAG_USE_MAG          (1u << 5)
#define S3_FLAG_INVERT_LEFT      (1u << 6)
#define S3_FLAG_INVERT_RIGHT     (1u << 7)

#pragma pack(push, 1)

// PC -> ESP32 UDP velocity / mode command (24 bytes, little-endian)
// Python struct format: "<BBBBIBBffhhH"
typedef struct {
  uint8_t  sof0;               // ROVER2WD_SOF0 (0xA5)
  uint8_t  sof1;               // ROVER2WD_SOF1 (0x5A)
  uint8_t  pkt_type;           // PKT_PC_TO_ROVER_CMD (0x01)
  uint8_t  version;            // ROVER2WD_PROTO_VERSION (1)
  uint32_t seq;                // Monotonic sequence counter
  uint8_t  mode;               // RoverMode
  uint8_t  cmd_flags;          // CMD_FLAG_*
  float    linear_vel_mps;     // Forward target velocity (m/s)
  float    angular_vel_radps;  // Yaw target velocity (rad/s, +CCW)
  int16_t  throttle_permille;  // -1000..+1000 (manual / semi-auto forward throttle)
  int16_t  steer_permille;     // -1000..+1000 (manual / semi-auto steer bias)
  uint16_t crc16;              // CRC16-CCITT over bytes [0 .. sizeof-3]
} PcToRoverCmd;

// PC -> ESP32 UDP runtime tuning packet (32 bytes, little-endian)
// Python struct format: "<BBBBBbbBfffHH6sH"
typedef struct {
  uint8_t  sof0;               // ROVER2WD_SOF0 (0xA5)
  uint8_t  sof1;               // ROVER2WD_SOF1 (0x5A)
  uint8_t  pkt_type;           // PKT_PC_TO_ROVER_TUNING (0x02)
  uint8_t  version;            // ROVER2WD_PROTO_VERSION (1)
  uint8_t  max_pwm_pct;        // 10..100 (default 70%)
  int8_t   left_trim_pct;      // -30..+30%
  int8_t   right_trim_pct;     // -30..+30%
  uint8_t  flags;              // TUNE_FLAG_*
  float    scurve_kp;          // Proportional S-curve gain (default 0.85)
  float    tof_pitch_deg;      // Forward ToF mount pitch deg (default 0.0)
  float    wheel_separation_m; // Track width center-to-center (default 0.136 m)
  uint16_t encoder_slots;      // Optical disc slots per rev (default 20)
  uint16_t emergency_stop_mm;  // Emergency brake/reverse threshold (default 250 mm)
  uint8_t  s3_peer_mac[6];     // Optional ESP32-S3 peer MAC (all-zero = disabled)
  uint16_t crc16;              // CRC16-CCITT over bytes [0 .. sizeof-3]
} PcToRoverTuning;

// ESP32 -> PC UDP full sensor & pose telemetry (222 bytes, little-endian)
// Python struct format: "<BBBBIIBBBB5f2i2h10fHBB64HH"
typedef struct {
  uint8_t  sof0;               // ROVER2WD_SOF0 (0xA5)
  uint8_t  sof1;               // ROVER2WD_SOF1 (0x5A)
  uint8_t  pkt_type;           // PKT_ROVER_TO_PC_TELEM (0x10)
  uint8_t  version;            // ROVER2WD_PROTO_VERSION (1)
  uint32_t seq;                // Monotonic packet sequence
  uint32_t timestamp_ms;       // ESP32 millis()
  uint8_t  mode;               // Active RoverMode
  uint8_t  status_flags;       // STATUS_*
  uint8_t  wifi_channel;       // Active Wi-Fi / ESP-NOW channel (1..14)
  uint8_t  tof_resolution;     // 16 (4x4 @ 60Hz) or 64 (8x8 @ 15Hz)
  float    odom_x_m;           // Wheel+IMU integrated x (m)
  float    odom_y_m;           // Wheel+IMU integrated y (m)
  float    odom_yaw_rad;       // Fused heading yaw (rad, -pi..+pi)
  float    linear_vel_mps;     // Measured/estimated linear speed (m/s)
  float    angular_vel_radps;  // Measured yaw rate (rad/s)
  int32_t  enc_left_ticks;     // Cumulative signed left encoder ticks
  int32_t  enc_right_ticks;    // Cumulative signed right encoder ticks
  int16_t  pwm_left_permille;  // Applied left motor duty (-1000..+1000)
  int16_t  pwm_right_permille; // Applied right motor duty (-1000..+1000)
  float    quat_w;             // AHRS orientation quaternion W
  float    quat_x;             // AHRS orientation quaternion X
  float    quat_y;             // AHRS orientation quaternion Y
  float    quat_z;             // AHRS orientation quaternion Z
  float    gyro_x_radps;       // Calibrated gyro X (rad/s)
  float    gyro_y_radps;       // Calibrated gyro Y (rad/s)
  float    gyro_z_radps;       // Calibrated gyro Z (rad/s)
  float    accel_x_mps2;       // Accelerometer X (m/s^2)
  float    accel_y_mps2;       // Accelerometer Y (m/s^2)
  float    accel_z_mps2;       // Accelerometer Z (m/s^2)
  uint16_t battery_mv;         // Battery rail millivolts (if sensed, else 7800)
  uint8_t  imu_i2c_addr;       // Detected 6-DOF/9-DOF I2C address (e.g. 0x68)
  uint8_t  mag_i2c_addr;       // Detected Magnetometer I2C address (e.g. 0x0D)
  uint16_t tof_mm[64];         // Row-major sanitized ToF distances in mm (invalid -> 4000)
  uint16_t crc16;              // CRC16-CCITT over bytes [0 .. sizeof-3]
} RoverToPcTelemetry;

// Phase 2: Waveshare ESP32-S3 Remote -> Rover ESP-NOW command (20 bytes)
// Python struct format: "<BBHBBhhBBhhHH"
typedef struct {
  uint8_t  magic;              // ROVER2WD_ESPNOW_MAGIC (0xA7)
  uint8_t  pkt_type;           // PKT_ESPNOW_S3_CMD (0xE1)
  uint16_t seq;                // Rolling sequence counter
  uint8_t  mode;               // RoverMode (Manual, S-Curve, Semi-Auto Eyes-Closed, ROS2)
  uint8_t  flags;              // S3_FLAG_*
  int16_t  throttle_permille;  // -1000..+1000 (Joystick VRy IO4 / Eyes-Closed forward speed)
  int16_t  steer_permille;     // -1000..+1000 (Joystick VRx IO2 / manual turn bias)
  uint8_t  max_pwm_pct;        // 0 = unchanged, 10..100 = override max PWM cap
  uint8_t  wifi_channel_hint;  // 0 = current, 1..14 = channel sync hint
  int16_t  air_pitch_cdeg;     // Optional QMI8658 air-gesture pitch (centi-deg)
  int16_t  air_roll_cdeg;      // Optional QMI8658 air-gesture roll (centi-deg)
  uint16_t reserved;           // Reserved (0)
  uint16_t crc16;              // CRC16-CCITT over bytes [0 .. sizeof-3]
} S3ToRoverCmd;

// Phase 2: Rover -> Waveshare ESP32-S3 Remote ESP-NOW telemetry (32 bytes)
// Python struct format: "<BBHiihBBBBHhhHHHH"
typedef struct {
  uint8_t  magic;              // ROVER2WD_ESPNOW_MAGIC (0xA7)
  uint8_t  pkt_type;           // PKT_ESPNOW_ROVER_TELEM (0xE2)
  uint16_t seq;                // Rolling sequence counter
  int32_t  x_mm;               // Live rover X position in millimeters
  int32_t  y_mm;               // Live rover Y position in millimeters
  int16_t  yaw_cdeg;           // Live rover heading in centi-degrees (-18000..+18000)
  uint8_t  mode;               // Active RoverMode
  uint8_t  wifi_channel;       // Active rover Wi-Fi / ESP-NOW channel (1..14)
  uint8_t  status_flags;       // STATUS_*
  uint8_t  battery_pct;        // Estimated 2S Li-ion state of charge (0..100%)
  uint16_t battery_mv;         // Battery voltage in mV
  int16_t  linear_vel_mms;     // Forward speed in mm/s
  int16_t  angular_vel_dps10;  // Yaw rate in 0.1 deg/s
  uint16_t min_front_mm;       // Minimum center-zone obstacle distance (for S3 IO21 haptics)
  uint16_t left_clear_mm;      // Mean left-sector clearance in mm (for ST7789 HUD arc)
  uint16_t right_clear_mm;     // Mean right-sector clearance in mm (for ST7789 HUD arc)
  uint16_t crc16;              // CRC16-CCITT over bytes [0 .. sizeof-3]
} RoverToS3Telemetry;

// Phase 2: Rover -> Waveshare ESP32-S3 8x8 VL53L5CX Matrix & Sensor Diag (82 bytes)
typedef struct {
  uint8_t  magic;              // ROVER2WD_ESPNOW_MAGIC (0xA7)
  uint8_t  pkt_type;           // PKT_ESPNOW_ROVER_TOF_GRID (0xE3)
  uint16_t seq;                // Rolling sequence counter
  uint8_t  resolution;         // 16 (4x4) or 64 (8x8)
  uint8_t  imu_i2c_addr;       // Detected IMU I2C addr (0x68, etc., 0=none)
  uint8_t  mag_i2c_addr;       // Detected Mag I2C addr (0x0D, etc., 0=none)
  uint8_t  i2c_dev_count;      // Total I2C devices responding on SDA=19, SCL=23
  int16_t  enc_left_ticks_lo;  // Signed left wheel encoder ticks (low 16b)
  int16_t  enc_right_ticks_lo; // Signed right wheel encoder ticks (low 16b)
  int16_t  pitch_cdeg;         // Rover pitch centi-deg
  int16_t  roll_cdeg;          // Rover roll centi-deg
  uint8_t  cells_2cm[64];      // 0..200 = distance in 2cm units (0..4000mm), 255 = INF/invalid
  uint16_t crc16;              // CRC16-CCITT over bytes [0 .. sizeof-3]
} RoverToS3TofGrid;

// Rear & blind-spot auxiliary sensor frame (16 bytes, UDP 0x11 or ESP-NOW 0xE4)
// Python struct format: "<BBHHHHBBHH"
typedef struct {
  uint8_t  magic;              // ROVER2WD_ESPNOW_MAGIC (0xA7) or ROVER2WD_SOF0 (0xA5)
  uint8_t  pkt_type;           // PKT_ESPNOW_ROVER_AUX (0xE4) or PKT_ROVER_TO_PC_AUX (0x11)
  uint16_t seq;                // Rolling sequence counter
  uint16_t rear_mm;            // Rear obstacle distance in mm (4000 = invalid/clear)
  uint16_t side_left_mm;       // Optional side-left distance in mm (4000 = unmounted)
  uint16_t side_right_mm;      // Optional side-right distance in mm (4000 = unmounted)
  uint8_t  sensor_mask;        // AUX_SENS_* / AUX_FLAG_*
  uint8_t  cliff_mask;         // Bit0 = rear cliff detected
  uint16_t reserved;           // 0
  uint16_t crc16;              // CRC16-CCITT over bytes [0 .. sizeof-3]
} RoverToAuxSensors;

#pragma pack(pop)

// CRC16-CCITT (poly 0x1021, init 0xFFFF, no reflection, no final XOR)
static inline uint16_t rover2wd_crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)((uint16_t)data[i] << 8);
    for (uint8_t b = 0; b < 8; ++b) {
      if (crc & 0x8000u) {
        crc = (uint16_t)((crc << 1) ^ 0x1021u);
      } else {
        crc = (uint16_t)(crc << 1);
      }
    }
  }
  return crc;
}

#ifdef __cplusplus
static_assert(sizeof(PcToRoverCmd) == 24, "PcToRoverCmd must be 24 bytes");
static_assert(sizeof(PcToRoverTuning) == 32, "PcToRoverTuning must be 32 bytes");
static_assert(sizeof(RoverToPcTelemetry) == 222, "RoverToPcTelemetry must be 222 bytes");
static_assert(sizeof(S3ToRoverCmd) == 20, "S3ToRoverCmd must be 20 bytes");
static_assert(sizeof(RoverToS3Telemetry) == 32, "RoverToS3Telemetry must be 32 bytes");
static_assert(sizeof(RoverToS3TofGrid) == 82, "RoverToS3TofGrid must be 82 bytes");
static_assert(sizeof(RoverToAuxSensors) == 16, "RoverToAuxSensors must be 16 bytes");
}  // extern "C"
#endif
