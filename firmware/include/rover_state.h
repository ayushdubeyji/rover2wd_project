#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <stdint.h>

#include "protocol.h"
#include "rover_arbitration.h"
#include "rover_pins_config.h"

struct SharedCore1Metrics {
  uint8_t active_mode;
  uint8_t status_flags;
  uint8_t tof_resolution;
  float odom_x_m;
  float odom_y_m;
  float odom_yaw_rad;
  float linear_vel_mps;
  float angular_vel_radps;
  int32_t enc_left_ticks;
  int32_t enc_right_ticks;
  int16_t pwm_left_permille;
  int16_t pwm_right_permille;
  float quat_w;
  float quat_x;
  float quat_y;
  float quat_z;
  float gyro_x_radps;
  float gyro_y_radps;
  float gyro_z_radps;
  float accel_x_mps2;
  float accel_y_mps2;
  float accel_z_mps2;
  uint16_t battery_mv;
  uint8_t battery_pct;
  uint8_t imu_i2c_addr;
  uint8_t mag_i2c_addr;
  uint16_t tof_mm[64];
  uint16_t min_front_mm;
  uint16_t left_clear_mm;
  uint16_t right_clear_mm;
  uint16_t rear_mm;
  uint16_t side_left_mm;
  uint16_t side_right_mm;
  uint8_t aux_sensor_mask;
  uint8_t aux_cliff_mask;
  uint8_t i2c_found_bitmap[16];
  bool imu_calibrating;
};

struct SharedNetworkStatus {
  uint8_t wifi_channel;
  bool espnow_ready;
  bool wifi_connected;
  int8_t wifi_rssi;
  uint32_t local_ip_u32;
  uint32_t udp_rx_packets;
  uint32_t espnow_rx_packets;
};

namespace RoverState {

void init();

void applyPcCmd(const PcToRoverCmd& cmd, uint32_t now_ms);
void applyPcTuning(const PcToRoverTuning& tuning);
void applyS3Cmd(const S3ToRoverCmd& cmd, const uint8_t src_mac[6], uint32_t now_ms);
void forceEstop();

SharedCommandState getCommand();
SharedTuningState getTuning();

void publishCore1Metrics(const SharedCore1Metrics& metrics);
SharedCore1Metrics getCore1Metrics();

void publishNetworkStatus(const SharedNetworkStatus& net);
SharedNetworkStatus getNetworkStatus();

void setSerialBinaryActive(bool active);
bool isSerialBinaryActive();

void getS3PeerMac(uint8_t out_mac[6]);
bool isMacNonZero(const uint8_t mac[6]);

void setBrownoutLevel(uint8_t level);
void raiseBrownoutLevel(uint8_t max_level = 3u);
uint8_t getBrownoutLevel();
void decayBrownoutLevel();

}  // namespace RoverState
