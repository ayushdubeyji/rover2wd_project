#include "imu_ahrs.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "imu_yaw_math.h"
#include "rover_pins_config.h"

namespace {

enum class ImuChip : uint8_t {
  NONE = 0,
  MPU6050_COMPAT,
  ICM20948,
  BNO055,
  BNO085
};

enum class MagChip : uint8_t {
  NONE = 0,
  QMC5883L,
  HMC5883L,
  MMC5603,
  AK8963,
  AK09916,
  BNO_INTERNAL
};

TwoWire* g_wire = nullptr;
ImuChip g_imu_chip = ImuChip::NONE;
MagChip g_mag_chip = MagChip::NONE;
uint8_t g_imu_addr = 0;
uint8_t g_mag_addr = 0;

bool g_calibrating = false;
uint32_t g_calib_start_ms = 0;
float g_calib_active_sec = 0.0f;
double g_calib_sum_gx = 0.0;
double g_calib_sum_gy = 0.0;
double g_calib_sum_gz = 0.0;
double g_calib_sum_ax = 0.0;
double g_calib_sum_ay = 0.0;
double g_calib_sum_az = 0.0;
uint32_t g_calib_samples = 0;

float g_gyro_bias_x = 0.0f;
float g_gyro_bias_y = 0.0f;
float g_gyro_bias_z = 0.0f;

float g_q6w = 1.0f;
float g_q6x = 0.0f;
float g_q6y = 0.0f;
float g_q6z = 0.0f;
float g_q9w = 1.0f;
float g_q9x = 0.0f;
float g_q9y = 0.0f;
float g_q9z = 0.0f;
bool g_q9_initialized = false;
ImuYawMath::DualYawTracker g_yaw_tracker;
ImuYawMath::MagCalibrator g_mag_cal;

float g_last_ax = 0.0f;
float g_last_ay = 0.0f;
float g_last_az = 9.80665f;
float g_last_gx = 0.0f;
float g_last_gy = 0.0f;
float g_last_gz = 0.0f;
float g_last_mx = 0.0f;
float g_last_my = 0.0f;
float g_last_mz = 0.0f;
bool g_last_mag_valid = false;
uint8_t g_shtp_seq = 0;

static constexpr float GRAVITY_MPS2 = 9.80665f;
static constexpr float DEG2RAD_F = 0.01745329252f;

bool i2cPing(uint8_t addr) {
  g_wire->beginTransmission(addr);
  return (g_wire->endTransmission() == 0);
}

bool i2cWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
  g_wire->beginTransmission(addr);
  g_wire->write(reg);
  g_wire->write(val);
  return (g_wire->endTransmission() == 0);
}

bool i2cReadBytes(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len) {
  g_wire->beginTransmission(addr);
  g_wire->write(reg);
  if (g_wire->endTransmission(false) != 0) {
    return false;
  }
  const size_t got = g_wire->requestFrom(static_cast<int>(addr), static_cast<int>(len));
  if (got != len) {
    return false;
  }
  for (size_t i = 0; i < len; ++i) {
    buf[i] = static_cast<uint8_t>(g_wire->read());
  }
  return true;
}

bool i2cReadReg(uint8_t addr, uint8_t reg, uint8_t& out) {
  return i2cReadBytes(addr, reg, &out, 1);
}

void bno085EnableFeature(uint8_t addr, uint8_t report_id, uint32_t interval_us) {
  uint8_t pkt[21];
  memset(pkt, 0, sizeof(pkt));
  pkt[0] = 21;
  pkt[1] = 0;
  pkt[2] = 2;
  pkt[3] = g_shtp_seq++;
  pkt[4] = 0xFD;
  pkt[5] = report_id;
  pkt[9] = static_cast<uint8_t>(interval_us & 0xFFu);
  pkt[10] = static_cast<uint8_t>((interval_us >> 8) & 0xFFu);
  pkt[11] = static_cast<uint8_t>((interval_us >> 16) & 0xFFu);
  pkt[12] = static_cast<uint8_t>((interval_us >> 24) & 0xFFu);
  g_wire->beginTransmission(addr);
  g_wire->write(pkt, sizeof(pkt));
  g_wire->endTransmission();
}

bool initImuDevice() {
  const uint8_t mpu_addrs[2] = {0x68, 0x69};
  for (size_t i = 0; i < 2; ++i) {
    const uint8_t addr = mpu_addrs[i];
    if (!i2cPing(addr)) continue;

    uint8_t who75 = 0;
    if (i2cReadReg(addr, 0x75, who75)) {
      if (who75 == 0x68 || who75 == 0x70 || who75 == 0x71 || who75 == 0x72 || who75 == 0x73 || who75 == 0x98) {
        i2cWriteReg(addr, 0x6B, 0x01);
        delay(10);
        i2cWriteReg(addr, 0x19, 0x04);
        i2cWriteReg(addr, 0x1A, 0x03);
        i2cWriteReg(addr, 0x1B, 0x08);
        i2cWriteReg(addr, 0x1C, 0x08);
        i2cWriteReg(addr, 0x6A, 0x00);
        i2cWriteReg(addr, 0x37, 0x02);
        delay(5);
        g_imu_chip = ImuChip::MPU6050_COMPAT;
        g_imu_addr = addr;
        return true;
      }
    }

    i2cWriteReg(addr, 0x7F, 0x00);
    uint8_t who00 = 0;
    if (i2cReadReg(addr, 0x00, who00) && who00 == 0xEA) {
      i2cWriteReg(addr, 0x06, 0x01);
      delay(10);
      i2cWriteReg(addr, 0x03, 0x00);
      i2cWriteReg(addr, 0x0F, 0x02);
      i2cWriteReg(addr, 0x7F, 0x20);
      i2cWriteReg(addr, 0x01, 0x1B);
      i2cWriteReg(addr, 0x14, 0x1B);
      i2cWriteReg(addr, 0x7F, 0x00);
      delay(5);
      g_imu_chip = ImuChip::ICM20948;
      g_imu_addr = addr;
      return true;
    }
  }

  if (i2cPing(0x28)) {
    uint8_t chip_id = 0;
    if (i2cReadReg(0x28, 0x00, chip_id) && chip_id == 0xA0) {
      i2cWriteReg(0x28, 0x3D, 0x00);
      delay(20);
      i2cWriteReg(0x28, 0x07, 0x00);
      i2cWriteReg(0x28, 0x3E, 0x00);
      delay(10);
      i2cWriteReg(0x28, 0x3B, 0x00);
      i2cWriteReg(0x28, 0x3D, 0x07);
      delay(20);
      g_imu_chip = ImuChip::BNO055;
      g_imu_addr = 0x28;
      g_mag_chip = MagChip::BNO_INTERNAL;
      g_mag_addr = 0x28;
      return true;
    }
  }

  if (i2cPing(0x4A)) {
    for (int flush = 0; flush < 4; ++flush) {
      g_wire->requestFrom(0x4A, 32);
      while (g_wire->available()) {
        g_wire->read();
      }
      delay(2);
    }
    bno085EnableFeature(0x4A, 0x01, 10000u);
    delay(2);
    bno085EnableFeature(0x4A, 0x02, 10000u);
    delay(2);
    bno085EnableFeature(0x4A, 0x03, 20000u);
    g_imu_chip = ImuChip::BNO085;
    g_imu_addr = 0x4A;
    g_mag_chip = MagChip::BNO_INTERNAL;
    g_mag_addr = 0x4A;
    return true;
  }

  return false;
}

void initMagnetometer() {
  if (g_mag_chip == MagChip::BNO_INTERNAL) {
    g_mag_cal.reset(true);
    return;
  }
  if (g_mag_chip != MagChip::NONE) {
    return;
  }

  if (i2cPing(0x0D)) {
    i2cWriteReg(0x0D, 0x0B, 0x01);
    delay(5);
    i2cWriteReg(0x0D, 0x09, 0x1D);
    g_mag_chip = MagChip::QMC5883L;
    g_mag_addr = 0x0D;
    g_mag_cal.reset(false);
    return;
  }

  if (i2cPing(0x1E)) {
    i2cWriteReg(0x1E, 0x00, 0x78);
    i2cWriteReg(0x1E, 0x01, 0x20);
    i2cWriteReg(0x1E, 0x02, 0x00);
    g_mag_chip = MagChip::HMC5883L;
    g_mag_addr = 0x1E;
    g_mag_cal.reset(false);
    return;
  }

  if (i2cPing(0x30)) {
    i2cWriteReg(0x30, 0x1A, 100);
    i2cWriteReg(0x30, 0x1B, 0xA0);
    i2cWriteReg(0x30, 0x1C, 0x00);
    i2cWriteReg(0x30, 0x1D, 0x10);
    g_mag_chip = MagChip::MMC5603;
    g_mag_addr = 0x30;
    g_mag_cal.reset(false);
    return;
  }

  if (i2cPing(0x0C)) {
    uint8_t ak8963_id = 0;
    uint8_t ak09916_id = 0;
    if (i2cReadReg(0x0C, 0x00, ak8963_id) && ak8963_id == 0x48) {
      i2cWriteReg(0x0C, 0x0A, 0x16);
      g_mag_chip = MagChip::AK8963;
      g_mag_addr = 0x0C;
      g_mag_cal.reset(false);
    } else if (i2cReadReg(0x0C, 0x01, ak09916_id) && ak09916_id == 0x09) {
      i2cWriteReg(0x0C, 0x31, 0x08);
      g_mag_chip = MagChip::AK09916;
      g_mag_addr = 0x0C;
      g_mag_cal.reset(false);
    }
  }
}

bool readRawImuAndMag(float& ax, float& ay, float& az,
                      float& gx, float& gy, float& gz,
                      float& mx, float& my, float& mz,
                      bool& mag_valid) {
  mag_valid = false;
  if (g_imu_chip == ImuChip::MPU6050_COMPAT) {
    uint8_t raw[14];
    if (!i2cReadBytes(g_imu_addr, 0x3B, raw, 14)) {
      return false;
    }
    const int16_t rax = static_cast<int16_t>((raw[0] << 8) | raw[1]);
    const int16_t ray = static_cast<int16_t>((raw[2] << 8) | raw[3]);
    const int16_t raz = static_cast<int16_t>((raw[4] << 8) | raw[5]);
    const int16_t rgx = static_cast<int16_t>((raw[8] << 8) | raw[9]);
    const int16_t rgy = static_cast<int16_t>((raw[10] << 8) | raw[11]);
    const int16_t rgz = static_cast<int16_t>((raw[12] << 8) | raw[13]);

    ax = (static_cast<float>(rax) / 8192.0f) * GRAVITY_MPS2;
    ay = (static_cast<float>(ray) / 8192.0f) * GRAVITY_MPS2;
    az = (static_cast<float>(raz) / 8192.0f) * GRAVITY_MPS2;
    gx = (static_cast<float>(rgx) / 65.5f) * DEG2RAD_F;
    gy = (static_cast<float>(rgy) / 65.5f) * DEG2RAD_F;
    gz = (static_cast<float>(rgz) / 65.5f) * DEG2RAD_F;
  } else if (g_imu_chip == ImuChip::ICM20948) {
    uint8_t raw[12];
    if (!i2cReadBytes(g_imu_addr, 0x2D, raw, 12)) {
      return false;
    }
    const int16_t rax = static_cast<int16_t>((raw[0] << 8) | raw[1]);
    const int16_t ray = static_cast<int16_t>((raw[2] << 8) | raw[3]);
    const int16_t raz = static_cast<int16_t>((raw[4] << 8) | raw[5]);
    const int16_t rgx = static_cast<int16_t>((raw[6] << 8) | raw[7]);
    const int16_t rgy = static_cast<int16_t>((raw[8] << 8) | raw[9]);
    const int16_t rgz = static_cast<int16_t>((raw[10] << 8) | raw[11]);

    ax = (static_cast<float>(rax) / 8192.0f) * GRAVITY_MPS2;
    ay = (static_cast<float>(ray) / 8192.0f) * GRAVITY_MPS2;
    az = (static_cast<float>(raz) / 8192.0f) * GRAVITY_MPS2;
    gx = (static_cast<float>(rgx) / 65.5f) * DEG2RAD_F;
    gy = (static_cast<float>(rgy) / 65.5f) * DEG2RAD_F;
    gz = (static_cast<float>(rgz) / 65.5f) * DEG2RAD_F;
  } else if (g_imu_chip == ImuChip::BNO055) {
    uint8_t raw[18];
    if (!i2cReadBytes(g_imu_addr, 0x08, raw, 18)) {
      return false;
    }
    const int16_t rax = static_cast<int16_t>((raw[1] << 8) | raw[0]);
    const int16_t ray = static_cast<int16_t>((raw[3] << 8) | raw[2]);
    const int16_t raz = static_cast<int16_t>((raw[5] << 8) | raw[4]);
    const int16_t rmx = static_cast<int16_t>((raw[7] << 8) | raw[6]);
    const int16_t rmy = static_cast<int16_t>((raw[9] << 8) | raw[8]);
    const int16_t rmz = static_cast<int16_t>((raw[11] << 8) | raw[10]);
    const int16_t rgx = static_cast<int16_t>((raw[13] << 8) | raw[12]);
    const int16_t rgy = static_cast<int16_t>((raw[15] << 8) | raw[14]);
    const int16_t rgz = static_cast<int16_t>((raw[17] << 8) | raw[16]);

    ax = static_cast<float>(rax) * 0.01f;
    ay = static_cast<float>(ray) * 0.01f;
    az = static_cast<float>(raz) * 0.01f;
    gx = (static_cast<float>(rgx) / 16.0f) * DEG2RAD_F;
    gy = (static_cast<float>(rgy) / 16.0f) * DEG2RAD_F;
    gz = (static_cast<float>(rgz) / 16.0f) * DEG2RAD_F;
    mx = static_cast<float>(rmx) / 16.0f;
    my = static_cast<float>(rmy) / 16.0f;
    mz = static_cast<float>(rmz) / 16.0f;
    mag_valid = (fabsf(mx) + fabsf(my) + fabsf(mz)) > 0.5f;
    return true;
  } else if (g_imu_chip == ImuChip::BNO085) {
    bool got_any = false;
    for (int poll = 0; poll < 2; ++poll) {
      const size_t n = g_wire->requestFrom(static_cast<int>(g_imu_addr), 32);
      if (n < 5) break;
      uint8_t pkt[32];
      for (size_t i = 0; i < n; ++i) {
        pkt[i] = static_cast<uint8_t>(g_wire->read());
      }
      const uint16_t cargo_len = static_cast<uint16_t>(pkt[0] | ((pkt[1] & 0x7Fu) << 8));
      if (cargo_len < 5 || cargo_len == 0x7FFFu) break;
      if (pkt[2] == 3 && n >= 19 && pkt[4] == 0xFB) {
        size_t idx = 9;
        while (idx + 10 <= n && idx + 10 <= cargo_len) {
          const uint8_t rep_id = pkt[idx];
          const int16_t v0 = static_cast<int16_t>(pkt[idx + 4] | (pkt[idx + 5] << 8));
          const int16_t v1 = static_cast<int16_t>(pkt[idx + 6] | (pkt[idx + 7] << 8));
          const int16_t v2 = static_cast<int16_t>(pkt[idx + 8] | (pkt[idx + 9] << 8));
          if (rep_id == 0x01) {
            g_last_ax = static_cast<float>(v0) / 256.0f;
            g_last_ay = static_cast<float>(v1) / 256.0f;
            g_last_az = static_cast<float>(v2) / 256.0f;
            got_any = true;
          } else if (rep_id == 0x02) {
            g_last_gx = static_cast<float>(v0) / 512.0f;
            g_last_gy = static_cast<float>(v1) / 512.0f;
            g_last_gz = static_cast<float>(v2) / 512.0f;
            got_any = true;
          } else if (rep_id == 0x03) {
            g_last_mx = static_cast<float>(v0) / 16.0f;
            g_last_my = static_cast<float>(v1) / 16.0f;
            g_last_mz = static_cast<float>(v2) / 16.0f;
            g_last_mag_valid = (fabsf(g_last_mx) + fabsf(g_last_my) + fabsf(g_last_mz)) > 0.5f;
            got_any = true;
          }
          idx += 10;
        }
      }
    }
    ax = g_last_ax;
    ay = g_last_ay;
    az = g_last_az;
    gx = g_last_gx;
    gy = g_last_gy;
    gz = g_last_gz;
    mx = g_last_mx;
    my = g_last_my;
    mz = g_last_mz;
    mag_valid = g_last_mag_valid && g_mag_cal.updateAndFilter(mx, my, mz, 10.0f);
    return got_any || true;
  } else {
    return false;
  }

  float min_span = 200.0f;
  bool raw_mag_ok = false;
  if (g_mag_chip == MagChip::QMC5883L) {
    uint8_t mraw[7];
    if (i2cReadBytes(g_mag_addr, 0x00, mraw, 7) && ((mraw[6] & 0x02u) == 0u)) {
      mx = static_cast<float>(static_cast<int16_t>((mraw[1] << 8) | mraw[0]));
      my = static_cast<float>(static_cast<int16_t>((mraw[3] << 8) | mraw[2]));
      mz = static_cast<float>(static_cast<int16_t>((mraw[5] << 8) | mraw[4]));
      raw_mag_ok = (fabsf(mx) + fabsf(my) + fabsf(mz)) > 1.0f;
      min_span = 400.0f;
    }
  } else if (g_mag_chip == MagChip::HMC5883L) {
    uint8_t mraw[6];
    if (i2cReadBytes(g_mag_addr, 0x03, mraw, 6)) {
      mx = static_cast<float>(static_cast<int16_t>((mraw[0] << 8) | mraw[1]));
      mz = static_cast<float>(static_cast<int16_t>((mraw[2] << 8) | mraw[3]));
      my = static_cast<float>(static_cast<int16_t>((mraw[4] << 8) | mraw[5]));
      raw_mag_ok = (fabsf(mx) + fabsf(my) + fabsf(mz)) > 1.0f;
      min_span = 220.0f;
    }
  } else if (g_mag_chip == MagChip::MMC5603) {
    uint8_t mraw[6];
    if (i2cReadBytes(g_mag_addr, 0x00, mraw, 6)) {
      const int32_t rx = static_cast<int32_t>((mraw[0] << 8) | mraw[1]) - 32768;
      const int32_t ry = static_cast<int32_t>((mraw[2] << 8) | mraw[3]) - 32768;
      const int32_t rz = static_cast<int32_t>((mraw[4] << 8) | mraw[5]) - 32768;
      mx = static_cast<float>(rx);
      my = static_cast<float>(ry);
      mz = static_cast<float>(rz);
      raw_mag_ok = (fabsf(mx) + fabsf(my) + fabsf(mz)) > 1.0f;
      min_span = 220.0f;
    }
  } else if (g_mag_chip == MagChip::AK8963) {
    uint8_t mraw[7];
    if (i2cReadBytes(g_mag_addr, 0x03, mraw, 7) && ((mraw[6] & 0x08u) == 0)) {
      mx = static_cast<float>(static_cast<int16_t>((mraw[1] << 8) | mraw[0]));
      my = static_cast<float>(static_cast<int16_t>((mraw[3] << 8) | mraw[2]));
      mz = static_cast<float>(static_cast<int16_t>((mraw[5] << 8) | mraw[4]));
      raw_mag_ok = (fabsf(mx) + fabsf(my) + fabsf(mz)) > 1.0f;
      min_span = 120.0f;
    }
  } else if (g_mag_chip == MagChip::AK09916) {
    uint8_t mraw[8];
    if (i2cReadBytes(g_mag_addr, 0x11, mraw, 8) && ((mraw[7] & 0x08u) == 0)) {
      mx = static_cast<float>(static_cast<int16_t>((mraw[1] << 8) | mraw[0]));
      my = static_cast<float>(static_cast<int16_t>((mraw[3] << 8) | mraw[2]));
      mz = static_cast<float>(static_cast<int16_t>((mraw[5] << 8) | mraw[4]));
      raw_mag_ok = (fabsf(mx) + fabsf(my) + fabsf(mz)) > 1.0f;
      min_span = 120.0f;
    }
  }
  if (raw_mag_ok) {
    mag_valid = g_mag_cal.updateAndFilter(mx, my, mz, min_span);
  }

  return true;
}

void madgwickUpdate6DOF(float& qw, float& qx, float& qy, float& qz,
                        float gx, float gy, float gz,
                        float ax, float ay, float az, float dt) {
  float q0 = qw, q1 = qx, q2 = qy, q3 = qz;
  float qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  float qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
  float qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
  float qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

  const float a_norm_sq = ax * ax + ay * ay + az * az;
  if (a_norm_sq > 0.1f) {
    const float recip_norm = 1.0f / sqrtf(a_norm_sq);
    ax *= recip_norm;
    ay *= recip_norm;
    az *= recip_norm;

    const float _2q0 = 2.0f * q0;
    const float _2q1 = 2.0f * q1;
    const float _2q2 = 2.0f * q2;
    const float _2q3 = 2.0f * q3;
    const float _4q0 = 4.0f * q0;
    const float _4q1 = 4.0f * q1;
    const float _4q2 = 4.0f * q2;
    const float _8q1 = 8.0f * q1;
    const float _8q2 = 8.0f * q2;
    const float q0q0 = q0 * q0;
    const float q1q1 = q1 * q1;
    const float q2q2 = q2 * q2;
    const float q3q3 = q3 * q3;

    float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    float s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    float s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    float s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

    const float s_norm = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    if (s_norm > 1e-6f) {
      const float inv_s = RoverConfig::IMU_MADGWICK_BETA / s_norm;
      qDot1 -= s0 * inv_s;
      qDot2 -= s1 * inv_s;
      qDot3 -= s2 * inv_s;
      qDot4 -= s3 * inv_s;
    }
  }

  q0 += qDot1 * dt;
  q1 += qDot2 * dt;
  q2 += qDot3 * dt;
  q3 += qDot4 * dt;

  const float q_norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  if (q_norm > 1e-6f) {
    const float inv_q = 1.0f / q_norm;
    qw = q0 * inv_q;
    qx = q1 * inv_q;
    qy = q2 * inv_q;
    qz = q3 * inv_q;
  }
}

void madgwickUpdate9DOF(float& qw, float& qx, float& qy, float& qz,
                        float gx, float gy, float gz,
                        float ax, float ay, float az,
                        float mx, float my, float mz, float dt) {
  const float m_norm_sq = mx * mx + my * my + mz * mz;
  const float a_norm_sq = ax * ax + ay * ay + az * az;
  if (m_norm_sq < 1e-4f || a_norm_sq < 0.1f) {
    madgwickUpdate6DOF(qw, qx, qy, qz, gx, gy, gz, ax, ay, az, dt);
    return;
  }

  float q0 = qw, q1 = qx, q2 = qy, q3 = qz;
  float qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  float qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
  float qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
  float qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

  const float inv_a = 1.0f / sqrtf(a_norm_sq);
  ax *= inv_a;
  ay *= inv_a;
  az *= inv_a;

  const float inv_m = 1.0f / sqrtf(m_norm_sq);
  mx *= inv_m;
  my *= inv_m;
  mz *= inv_m;

  const float _2q0mx = 2.0f * q0 * mx;
  const float _2q0my = 2.0f * q0 * my;
  const float _2q0mz = 2.0f * q0 * mz;
  const float _2q1mx = 2.0f * q1 * mx;
  const float _2q0 = 2.0f * q0;
  const float _2q1 = 2.0f * q1;
  const float _2q2 = 2.0f * q2;
  const float _2q3 = 2.0f * q3;
  const float _2q0q2 = 2.0f * q0 * q2;
  const float _2q2q3 = 2.0f * q2 * q3;
  const float q0q0 = q0 * q0;
  const float q0q1 = q0 * q1;
  const float q0q2 = q0 * q2;
  const float q0q3 = q0 * q3;
  const float q1q1 = q1 * q1;
  const float q1q2 = q1 * q2;
  const float q1q3 = q1 * q3;
  const float q2q2 = q2 * q2;
  const float q2q3 = q2 * q3;
  const float q3q3 = q3 * q3;

  const float hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1 + _2q1 * my * q2 + _2q1 * mz * q3 - mx * q2q2 - mx * q3q3;
  const float hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2 - my * q1q1 + my * q2q2 + _2q2 * mz * q3 - my * q3q3;
  const float _2bx = sqrtf(hx * hx + hy * hy);
  const float _2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + _2q1mx * q3 - mz * q1q1 + _2q2 * my * q3 - mz * q2q2 + mz * q3q3;
  const float _4bx = 2.0f * _2bx;
  const float _4bz = 2.0f * _2bz;

  const float s0 = -_2q2 * (2.0f * q1q3 - _2q0q2 - ax) + _2q1 * (2.0f * q0q1 + _2q2q3 - ay) -
                   _2bz * q2 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) +
                   (-_2bx * q3 + _2bz * q1) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) +
                   _2bx * q2 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
  const float s1 = _2q3 * (2.0f * q1q3 - _2q0q2 - ax) + _2q0 * (2.0f * q0q1 + _2q2q3 - ay) -
                   4.0f * q1 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az) +
                   _2bz * q3 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) +
                   (_2bx * q2 + _2bz * q0) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) +
                   (_2bx * q3 - _4bz * q1) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
  const float s2 = -_2q0 * (2.0f * q1q3 - _2q0q2 - ax) + _2q3 * (2.0f * q0q1 + _2q2q3 - ay) -
                   4.0f * q2 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az) +
                   (-_4bx * q2 - _2bz * q0) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) +
                   (_2bx * q1 + _2bz * q3) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) +
                   (_2bx * q0 - _4bz * q2) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
  const float s3 = _2q1 * (2.0f * q1q3 - _2q0q2 - ax) + _2q2 * (2.0f * q0q1 + _2q2q3 - ay) +
                   (-_4bx * q3 + _2bz * q1) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) +
                   (-_2bx * q0 + _2bz * q2) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) +
                   _2bx * q1 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

  const float s_norm = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
  if (s_norm > 1e-6f) {
    const float inv_s = RoverConfig::IMU_MADGWICK_BETA / s_norm;
    qDot1 -= s0 * inv_s;
    qDot2 -= s1 * inv_s;
    qDot3 -= s2 * inv_s;
    qDot4 -= s3 * inv_s;
  }

  q0 += qDot1 * dt;
  q1 += qDot2 * dt;
  q2 += qDot3 * dt;
  q3 += qDot4 * dt;

  const float q_norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  if (q_norm > 1e-6f) {
    const float inv_q = 1.0f / q_norm;
    qw = q0 * inv_q;
    qx = q1 * inv_q;
    qy = q2 * inv_q;
    qz = q3 * inv_q;
  }
}

void initTiltFromGravity(float ax, float ay, float az, float& qw, float& qx, float& qy, float& qz) {
  const float norm = sqrtf(ax * ax + ay * ay + az * az);
  if (norm < 1.0f) {
    qw = 1.0f;
    qx = 0.0f;
    qy = 0.0f;
    qz = 0.0f;
    return;
  }
  const float ux = ax / norm;
  const float uy = ay / norm;
  const float uz = az / norm;
  const float d = uz;
  if (d < -0.999f) {
    qw = 0.0f;
    qx = 1.0f;
    qy = 0.0f;
    qz = 0.0f;
    return;
  }
  const float w = 1.0f + d;
  const float cx = uy;
  const float cy = -ux;
  const float cz = 0.0f;
  const float qn = sqrtf(w * w + cx * cx + cy * cy + cz * cz);
  qw = w / qn;
  qx = cx / qn;
  qy = cy / qn;
  qz = cz / qn;
}

void initQ9FromTiltAndMag(float mx, float my, float mz) {
  g_q9w = g_q6w;
  g_q9x = g_q6x;
  g_q9y = g_q6y;
  g_q9z = g_q6z;
  const float mn = sqrtf(mx * mx + my * my + mz * mz);
  if (mn > 1e-3f) {
    const float heading = atan2f(-my, mx);
    ImuYawMath::setQuatYaw(heading, g_q9w, g_q9x, g_q9y, g_q9z);
  }
  g_q9_initialized = true;
}

}  // namespace

namespace ImuAhrs {

void begin(TwoWire& wire, uint8_t i2c_found_bitmap[16]) {
  g_wire = &wire;
  memset(i2c_found_bitmap, 0, 16);
  for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
    if (i2cPing(addr)) {
      i2c_found_bitmap[addr >> 3] |= static_cast<uint8_t>(1u << (addr & 0x07u));
    }
  }

  g_imu_chip = ImuChip::NONE;
  g_mag_chip = MagChip::NONE;
  g_imu_addr = 0;
  g_mag_addr = 0;

  const bool imu_found = initImuDevice();
  initMagnetometer();

  if (g_mag_addr != 0) {
    i2c_found_bitmap[g_mag_addr >> 3] |= static_cast<uint8_t>(1u << (g_mag_addr & 0x07u));
  }

  if (imu_found) {
    startCalibration();
  }
}

void startCalibration() {
  if (g_imu_chip == ImuChip::NONE) {
    return;
  }
  g_calibrating = true;
  g_calib_start_ms = millis();
  g_calib_active_sec = 0.0f;
  g_calib_sum_gx = 0.0;
  g_calib_sum_gy = 0.0;
  g_calib_sum_gz = 0.0;
  g_calib_sum_ax = 0.0;
  g_calib_sum_ay = 0.0;
  g_calib_sum_az = 0.0;
  g_calib_samples = 0;
  g_q9_initialized = false;
  g_yaw_tracker.reset();
}

void zeroYaw() {
  const float q9_y = g_q9_initialized ? ImuYawMath::quatYaw(g_q9w, g_q9x, g_q9y, g_q9z) : 0.0f;
  g_yaw_tracker.zeroYaw(g_q6w, g_q6x, g_q6y, g_q6z, g_q9_initialized, q9_y);
}

ImuSample update(float dt_sec, bool use_magnetometer, bool tof_uploading) {
  ImuSample out;
  memset(&out, 0, sizeof(out));
  out.imu_ok = (g_imu_chip != ImuChip::NONE);
  out.mag_ok = (g_mag_chip != MagChip::NONE);
  out.imu_addr = g_imu_addr;
  out.mag_addr = g_mag_addr;

  if (!out.imu_ok) {
    out.quat_w = 1.0f;
    return out;
  }

  float ax = g_last_ax, ay = g_last_ay, az = g_last_az;
  float gx = 0.0f, gy = 0.0f, gz = 0.0f;
  float mx = 0.0f, my = 0.0f, mz = 0.0f;
  bool mag_valid = false;

  const bool read_ok = readRawImuAndMag(ax, ay, az, gx, gy, gz, mx, my, mz, mag_valid);
  if (read_ok) {
    g_last_ax = ax;
    g_last_ay = ay;
    g_last_az = az;
  } else {
    ax = g_last_ax;
    ay = g_last_ay;
    az = g_last_az;
  }

  if (g_mag_chip == MagChip::BNO_INTERNAL && read_ok) {
    mag_valid = g_last_mag_valid && g_mag_cal.updateAndFilter(mx, my, mz, 1.0f);
  }

  if (g_calibrating) {
    if (read_ok && fabsf(gx) < 2.0f && fabsf(gy) < 2.0f && fabsf(gz) < 2.0f) {
      g_calib_sum_gx += gx;
      g_calib_sum_gy += gy;
      g_calib_sum_gz += gz;
      g_calib_sum_ax += ax;
      g_calib_sum_ay += ay;
      g_calib_sum_az += az;
      g_calib_samples++;
    }
    if (!tof_uploading && read_ok) {
      g_calib_active_sec += (dt_sec < 0.001f) ? 0.001f : ((dt_sec > 0.10f) ? 0.10f : dt_sec);
    }
    const bool time_and_samples_ready =
        (g_calib_active_sec >= (static_cast<float>(RoverConfig::IMU_BOOT_CALIB_MS) * 0.001f)) &&
        (g_calib_samples >= 80u);
    const bool hard_timeout = (millis() - g_calib_start_ms) >= 6500u;
    if (time_and_samples_ready || hard_timeout) {
      if (g_calib_samples >= 10u) {
        const double inv_n = 1.0 / static_cast<double>(g_calib_samples);
        g_gyro_bias_x = static_cast<float>(g_calib_sum_gx * inv_n);
        g_gyro_bias_y = static_cast<float>(g_calib_sum_gy * inv_n);
        g_gyro_bias_z = static_cast<float>(g_calib_sum_gz * inv_n);
        initTiltFromGravity(static_cast<float>(g_calib_sum_ax * inv_n),
                            static_cast<float>(g_calib_sum_ay * inv_n),
                            static_cast<float>(g_calib_sum_az * inv_n),
                            g_q6w, g_q6x, g_q6y, g_q6z);
        g_q9w = g_q6w;
        g_q9x = g_q6x;
        g_q9y = g_q6y;
        g_q9z = g_q6z;
        g_q9_initialized = false;
        g_yaw_tracker.reset();
      }
      g_calibrating = false;
    }
  }

  float cal_gx = gx - g_gyro_bias_x;
  float cal_gy = gy - g_gyro_bias_y;
  float cal_gz = gz - g_gyro_bias_z;

  static uint16_t still_count = 0;
  const bool gyro_still = !g_calibrating && read_ok && (fabsf(cal_gx) < 0.025f) &&
                          (fabsf(cal_gy) < 0.025f) && (fabsf(cal_gz) < 0.025f);
  if (gyro_still) {
    if (still_count < 1000u) {
      ++still_count;
    }
    if (still_count >= 30u) {
      g_gyro_bias_x += 0.002f * cal_gx;
      g_gyro_bias_y += 0.002f * cal_gy;
      g_gyro_bias_z += 0.002f * cal_gz;
      cal_gx = gx - g_gyro_bias_x;
      cal_gy = gy - g_gyro_bias_y;
      cal_gz = gz - g_gyro_bias_z;
    }
  } else if (read_ok) {
    still_count = 0;
  }

  const float gx_eff = (fabsf(cal_gx) < 0.022f) ? 0.0f : cal_gx;
  const float gy_eff = (fabsf(cal_gy) < 0.022f) ? 0.0f : cal_gy;
  const float gz_eff = (fabsf(cal_gz) < 0.018f) ? 0.0f : cal_gz;

  float out_qw = g_q6w, out_qx = g_q6x, out_qy = g_q6y, out_qz = g_q6z;
  if (!g_calibrating) {
    const float clamped_dt = (dt_sec < 0.0005f) ? 0.0005f : ((dt_sec > 0.25f) ? 0.25f : dt_sec);
    int steps = static_cast<int>(ceilf(clamped_dt / 0.020f));
    if (steps < 1) steps = 1;
    if (steps > 16) steps = 16;
    const float sub_dt = clamped_dt / static_cast<float>(steps);
    for (int s = 0; s < steps; ++s) {
      madgwickUpdate6DOF(g_q6w, g_q6x, g_q6y, g_q6z, gx_eff, gy_eff, gz_eff, ax, ay, az, sub_dt);
      if (out.mag_ok && mag_valid) {
        if (!g_q9_initialized) {
          initQ9FromTiltAndMag(mx, my, mz);
        }
        madgwickUpdate9DOF(g_q9w, g_q9x, g_q9y, g_q9z, gx_eff, gy_eff, gz_eff, ax, ay, az, mx, my, mz, sub_dt);
      }
    }
    const bool mag_ready = out.mag_ok && mag_valid && g_q9_initialized;
    g_yaw_tracker.step(use_magnetometer, mag_ready, gz_eff, clamped_dt,
                       g_q6w, g_q6x, g_q6y, g_q6z,
                       g_q9w, g_q9x, g_q9y, g_q9z,
                       out_qw, out_qx, out_qy, out_qz);
  }

  out.calibrating = g_calibrating;
  out.quat_w = out_qw;
  out.quat_x = out_qx;
  out.quat_y = out_qy;
  out.quat_z = out_qz;
  out.yaw_rad = g_yaw_tracker.yaw_out_rad;
  out.gyro_x_radps = g_calibrating ? 0.0f : gx_eff;
  out.gyro_y_radps = g_calibrating ? 0.0f : gy_eff;
  out.gyro_z_radps = g_calibrating ? 0.0f : gz_eff;
  out.accel_x_mps2 = ax;
  out.accel_y_mps2 = ay;
  out.accel_z_mps2 = az;
  return out;
}

}  // namespace ImuAhrs
