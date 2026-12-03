#pragma once

#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <stdint.h>

struct TofSnapshot {
  bool tof_ok;
  uint8_t resolution;
  uint16_t tof_mm[64];
  uint16_t col_min_mm[8];
  uint16_t min_front_mm;
  uint16_t left_clear_mm;
  uint16_t right_clear_mm;
  uint32_t last_frame_ms;
  uint32_t frame_count;
};

namespace TofManager {

void startBackgroundTask(TwoWire& wire, SemaphoreHandle_t i2c_mutex, uint8_t initial_mode);
void update(uint8_t active_mode, float tof_pitch_deg, TofSnapshot& out);
void setTargetClockHz(uint32_t hz);
bool isDeviceSeen();
bool isUploading();
uint8_t getDiagFlags();
uint32_t getDropoutCount();

}  // namespace TofManager
