#pragma once

#include <stdint.h>

#include "tof_manager.h"

struct TableInput {
  const TofSnapshot* tof;
  uint32_t now_ms;
  bool imu_ok;
  float ax, ay, az;
  float yaw_rad;
  float gyro_z_radps;
  float ds_center_m;
  int16_t cruise_permille;
  int16_t turn_permille;
  bool rear_blocked;
  bool front_us_blocked;
};

struct TableOutput {
  int16_t left;
  int16_t right;
  bool brake;
};

namespace TableMode {

enum Phase : uint8_t { PH_CAL = 0, PH_CRUISE, PH_EDGE_STOP, PH_REVERSE, PH_TURN, PH_FAULT };

void reset(uint32_t now_ms);
TableOutput update(const TableInput& in);
uint8_t phase();
const char* phaseName();
uint8_t lastBadZones();
uint8_t baselineZones();
uint16_t edgeCount();

}  // namespace TableMode
