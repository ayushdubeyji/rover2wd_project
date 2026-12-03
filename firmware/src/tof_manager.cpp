#include "tof_manager.h"

#include <Arduino.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <freertos/task.h>
#include <math.h>
#include <string.h>

#include "protocol.h"
#include "rover_pins_config.h"
#include "tof_projection.h"

namespace {

SparkFun_VL53L5CX g_imager;
VL53L5CX_ResultsData g_results;
portMUX_TYPE g_tof_mux = portMUX_INITIALIZER_UNLOCKED;

TwoWire* g_wire_ptr = nullptr;
SemaphoreHandle_t g_i2c_mtx = nullptr;
bool g_imager_allocated = false;
volatile bool g_device_seen = false;
volatile bool g_uploading = false;
volatile bool g_tof_ok = false;
bool g_is_4x4 = false;
bool g_had_healthy_stream = false;
uint8_t g_init_fail_count = 0;
uint8_t g_read_fail_count = 0;
uint32_t g_runtime_dropout_count = 0;
uint8_t g_resolution = ROVER2WD_TOF_CELLS_8X8;
uint16_t g_shared_mm[64];
uint16_t g_shared_col_min[8];
uint32_t g_last_frame_ms = 0;
uint32_t g_shared_frame_count = 0;

volatile uint8_t g_req_mode = MODE_MANUAL;
volatile float g_req_pitch_deg = 0.0f;
volatile uint32_t g_target_i2c_hz = RoverConfig::I2C_CLOCK_DEFAULT_HZ;
uint16_t g_shared_min_front = ROVER2WD_TOF_INVALID_MM;
uint16_t g_shared_left_clear = ROVER2WD_TOF_INVALID_MM;
uint16_t g_shared_right_clear = ROVER2WD_TOF_INVALID_MM;

uint32_t effectiveWireClock() {
  if (g_runtime_dropout_count > 0u && g_target_i2c_hz > 250000u) {
    return (g_runtime_dropout_count >= 2u) ? 150000u : 250000u;
  }
  return g_target_i2c_hz;
}

void restoreTargetWireClock() {
  if (g_wire_ptr == nullptr) return;
  if (g_i2c_mtx != nullptr) xSemaphoreTake(g_i2c_mtx, portMAX_DELAY);
  g_wire_ptr->setClock(effectiveWireClock());
  if (g_i2c_mtx != nullptr) xSemaphoreGive(g_i2c_mtx);
}

void recoverI2cBusLocked() {
  if (g_wire_ptr == nullptr) return;
  if (g_i2c_mtx != nullptr) xSemaphoreTake(g_i2c_mtx, portMAX_DELAY);
  g_wire_ptr->end();
  pinMode(RoverConfig::PIN_I2C_SDA, INPUT_PULLUP);
  pinMode(RoverConfig::PIN_I2C_SCL, INPUT_PULLUP);
  delay(2);
  if (digitalRead(RoverConfig::PIN_I2C_SDA) == LOW) {
    pinMode(RoverConfig::PIN_I2C_SCL, OUTPUT);
    for (int p = 0; p < 9; ++p) {
      digitalWrite(RoverConfig::PIN_I2C_SCL, LOW);
      delayMicroseconds(6);
      digitalWrite(RoverConfig::PIN_I2C_SCL, HIGH);
      delayMicroseconds(6);
    }
    pinMode(RoverConfig::PIN_I2C_SCL, INPUT_PULLUP);
    delay(1);
  }
  g_wire_ptr->setBufferSize(2048);
  g_wire_ptr->begin(RoverConfig::PIN_I2C_SDA, RoverConfig::PIN_I2C_SCL);
  g_wire_ptr->setClock(effectiveWireClock());
  g_wire_ptr->setTimeOut(80);
  if (g_i2c_mtx != nullptr) xSemaphoreGive(g_i2c_mtx);
}

bool i2cDevicePresent(TwoWire& wire, uint8_t addr) {
  if (g_i2c_mtx != nullptr) xSemaphoreTake(g_i2c_mtx, portMAX_DELAY);
  wire.beginTransmission(addr);
  const uint8_t err = wire.endTransmission();
  if (g_i2c_mtx != nullptr) xSemaphoreGive(g_i2c_mtx);
  return (err == 0);
}

bool modeUses4x4(uint8_t mode) {
  (void)mode;
  return false;
}

bool applyProfile(bool use_4x4, bool stop_first) {
  if (stop_first) {
    g_imager.stopRanging();
  }
  bool ok = true;
  if (use_4x4) {
    ok &= g_imager.setResolution(VL53L5CX_RESOLUTION_4X4);
    ok &= g_imager.setRangingFrequency(60);
    g_resolution = ROVER2WD_TOF_CELLS_4X4;
  } else {
    ok &= g_imager.setResolution(VL53L5CX_RESOLUTION_8X8);
    ok &= g_imager.setRangingFrequency(15);
    g_resolution = ROVER2WD_TOF_CELLS_8X8;
  }
  ok &= g_imager.startRanging();
  g_is_4x4 = use_4x4;
  return ok;
}

bool tryInitImager() {
  if (g_wire_ptr == nullptr) return false;
  if (g_runtime_dropout_count > 0u || g_init_fail_count > 0u) {
    recoverI2cBusLocked();
  }
  pinMode(RoverConfig::PIN_TOF_LPN, OUTPUT);
  digitalWrite(RoverConfig::PIN_TOF_LPN, LOW);
  vTaskDelay(pdMS_TO_TICKS(25));
  digitalWrite(RoverConfig::PIN_TOF_LPN, HIGH);
  vTaskDelay(pdMS_TO_TICKS(45));

  if (!i2cDevicePresent(*g_wire_ptr, 0x29)) {
    recoverI2cBusLocked();
    if (!i2cDevicePresent(*g_wire_ptr, 0x29)) {
      g_device_seen = false;
      return false;
    }
  }
  g_device_seen = true;

  bool clock_changed_for_retry = false;
  if (g_init_fail_count > 0u || g_runtime_dropout_count > 0u) {
    const uint32_t clk = (g_init_fail_count & 1u) ? 100000u : 200000u;
    if (g_i2c_mtx != nullptr) xSemaphoreTake(g_i2c_mtx, portMAX_DELAY);
    g_wire_ptr->setClock(clk);
    if (g_i2c_mtx != nullptr) xSemaphoreGive(g_i2c_mtx);
    clock_changed_for_retry = true;
    Serial.printf("[TOF] Re-init (dropouts=%lu retry=%u) @ %lu Hz...\n",
                  static_cast<unsigned long>(g_runtime_dropout_count),
                  g_init_fail_count,
                  static_cast<unsigned long>(clk));
  } else {
    Serial.println("[TOF] 0x29 detected, uploading 84KB ULD firmware...");
  }

  g_uploading = true;
  bool ok = g_imager.begin(0x29, *g_wire_ptr);
  g_uploading = false;
  g_imager_allocated = true;
  if (clock_changed_for_retry) {
    restoreTargetWireClock();
  }
  if (!ok) {
    ++g_init_fail_count;
    Serial.printf("[TOF] WARN: begin() failed (code=%d val=%lu)\n",
                  static_cast<int>(g_imager.lastError.lastErrorCode),
                  static_cast<unsigned long>(g_imager.lastError.lastErrorValue));
    return false;
  }
  // Short 32-byte I2C transactions resist high-throttle motor switching noise
  g_imager.setWireMaxPacketSize(32);
  const bool want_4x4 = modeUses4x4(g_req_mode);
  const bool prof_ok = applyProfile(want_4x4, false);
  if (!prof_ok) {
    ++g_init_fail_count;
    Serial.println("[TOF] WARN: applyProfile() failed");
    return false;
  }
  g_init_fail_count = 0;
  g_read_fail_count = 0;
  g_last_frame_ms = millis();
  g_had_healthy_stream = true;
  Serial.printf("[TOF] VL53L5CX active! profile=%s clk=%luHz\n",
                want_4x4 ? "4x4@60Hz" : "8x8@15Hz",
                static_cast<unsigned long>(effectiveWireClock()));
  return true;
}

void tofTaskEntry(void*) {
  uint16_t local_mm[64];
  for (int i = 0; i < 64; ++i) local_mm[i] = ROVER2WD_TOF_INVALID_MM;

  vTaskDelay(pdMS_TO_TICKS(220));
  g_tof_ok = tryInitImager();
  if (g_tof_ok) {
    g_last_frame_ms = millis();
  }
  uint32_t last_retry_ms = millis();

  for (;;) {
    const uint32_t now_ms = millis();
    if (!g_tof_ok) {
      const uint32_t retry_gap = (g_runtime_dropout_count > 0u && g_init_fail_count == 0u) ? 350u : 1500u;
      if ((now_ms - last_retry_ms) >= retry_gap) {
        last_retry_ms = now_ms;
        g_tof_ok = tryInitImager();
        if (g_tof_ok) g_last_frame_ms = millis();
      }
      vTaskDelay(pdMS_TO_TICKS(35));
      continue;
    }

    const uint8_t mode_now = g_req_mode;
    const bool want_4x4 = modeUses4x4(mode_now);
    if (want_4x4 != g_is_4x4) {
      applyProfile(want_4x4, true);
      for (int i = 0; i < 64; ++i) local_mm[i] = ROVER2WD_TOF_INVALID_MM;
    }

    if (g_imager.isDataReady()) {
      if (g_imager.getRangingData(&g_results)) {
        g_read_fail_count = 0;
        const uint32_t frame_ms = millis();
        const int active_cells = static_cast<int>(g_resolution);
        for (int i = 0; i < active_cells; ++i) {
          const uint8_t st = g_results.target_status[i];
          const int16_t dist = g_results.distance_mm[i];
          const bool valid_st = (st == 5u || st == 6u || st == 9u || st == 10u || st == 12u);
          if (!valid_st || dist < 15 || dist >= static_cast<int16_t>(ROVER2WD_TOF_INVALID_MM)) {
            local_mm[i] = ROVER2WD_TOF_INVALID_MM;
          } else {
            local_mm[i] = static_cast<uint16_t>(dist);
          }
        }
        for (int i = active_cells; i < 64; ++i) {
          local_mm[i] = ROVER2WD_TOF_INVALID_MM;
        }

        uint16_t col_min[8];
        uint16_t min_f = ROVER2WD_TOF_INVALID_MM;
        uint16_t clr_l = ROVER2WD_TOF_INVALID_MM;
        uint16_t clr_r = ROVER2WD_TOF_INVALID_MM;
        TofProjection::computeClearances(local_mm, true, g_is_4x4, g_req_pitch_deg, col_min, min_f, clr_l, clr_r);

        portENTER_CRITICAL(&g_tof_mux);
        memcpy(g_shared_mm, local_mm, sizeof(g_shared_mm));
        memcpy(g_shared_col_min, col_min, sizeof(g_shared_col_min));
        g_last_frame_ms = frame_ms;
        g_shared_frame_count++;
        g_shared_min_front = min_f;
        g_shared_left_clear = clr_l;
        g_shared_right_clear = clr_r;
        portEXIT_CRITICAL(&g_tof_mux);
      } else {
        ++g_read_fail_count;
        if (g_read_fail_count >= 6u) {
          Serial.println("[TOF] WARN: getRangingData failures, recovering...");
          g_read_fail_count = 0;
          if (g_had_healthy_stream) ++g_runtime_dropout_count;
          g_tof_ok = false;
        }
      }
    } else if ((now_ms - g_last_frame_ms) >= RoverConfig::TOF_STALL_TIMEOUT_MS) {
      Serial.println("[TOF] WARN: ToF brownout/frame stall (>1.0s), recovering...");
      if (g_had_healthy_stream) ++g_runtime_dropout_count;
      g_tof_ok = false;
    }

    vTaskDelay(pdMS_TO_TICKS(g_is_4x4 ? 10 : 20));
  }
}

}  // namespace

namespace TofManager {

void startBackgroundTask(TwoWire& wire, SemaphoreHandle_t i2c_mutex, uint8_t initial_mode) {
  g_wire_ptr = &wire;
  g_i2c_mtx = i2c_mutex;
  SparkFun_VL53L5CX_IO::s_busMutex = i2c_mutex;
  g_req_mode = initial_mode;
  portENTER_CRITICAL(&g_tof_mux);
  for (int i = 0; i < 64; ++i) g_shared_mm[i] = ROVER2WD_TOF_INVALID_MM;
  for (int c = 0; c < 8; ++c) g_shared_col_min[c] = ROVER2WD_TOF_INVALID_MM;
  g_shared_frame_count = 0;
  g_shared_min_front = ROVER2WD_TOF_INVALID_MM;
  g_shared_left_clear = ROVER2WD_TOF_INVALID_MM;
  g_shared_right_clear = ROVER2WD_TOF_INVALID_MM;
  portEXIT_CRITICAL(&g_tof_mux);

  xTaskCreatePinnedToCore(tofTaskEntry, "tof_bg", 12288, nullptr, 2, nullptr, 1);
}

void update(uint8_t active_mode, float tof_pitch_deg, TofSnapshot& out) {
  g_req_mode = active_mode;
  g_req_pitch_deg = tof_pitch_deg;

  portENTER_CRITICAL(&g_tof_mux);
  out.tof_ok = g_tof_ok;
  out.resolution = g_resolution;
  memcpy(out.tof_mm, g_shared_mm, sizeof(out.tof_mm));
  memcpy(out.col_min_mm, g_shared_col_min, sizeof(out.col_min_mm));
  out.last_frame_ms = g_last_frame_ms;
  out.frame_count = g_shared_frame_count;
  out.min_front_mm = g_shared_min_front;
  out.left_clear_mm = g_shared_left_clear;
  out.right_clear_mm = g_shared_right_clear;
  portEXIT_CRITICAL(&g_tof_mux);
}

void setTargetClockHz(uint32_t hz) {
  g_target_i2c_hz = hz;
}

bool isDeviceSeen() {
  return g_device_seen;
}

bool isUploading() {
  return g_uploading;
}

uint8_t getDiagFlags() {
  return static_cast<uint8_t>((g_device_seen ? 0x40u : 0x00u) | (g_uploading ? 0x80u : 0x00u));
}

uint32_t getDropoutCount() {
  return g_runtime_dropout_count;
}

}  // namespace TofManager
