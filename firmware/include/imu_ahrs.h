#pragma once

#include <Wire.h>
#include <stdint.h>

struct ImuSample {
  bool imu_ok;
  bool mag_ok;
  bool calibrating;
  uint8_t imu_addr;
  uint8_t mag_addr;
  float quat_w;
  float quat_x;
  float quat_y;
  float quat_z;
  float yaw_rad;
  float gyro_x_radps;
  float gyro_y_radps;
  float gyro_z_radps;
  float accel_x_mps2;
  float accel_y_mps2;
  float accel_z_mps2;
};

namespace ImuAhrs {

void begin(TwoWire& wire, uint8_t i2c_found_bitmap[16]);
void startCalibration();
void zeroYaw();
ImuSample update(float dt_sec, bool use_magnetometer, bool tof_uploading = false);

}  // namespace ImuAhrs
