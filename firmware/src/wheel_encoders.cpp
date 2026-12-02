#include "wheel_encoders.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

#include "rover_pins_config.h"

namespace {

static constexpr int64_t ENC_COAST_HOLD_US = 700000;
static constexpr int64_t ENC_IDLE_PAIR_US = 350000;

struct EncChannelState {
  uint8_t pin;
  int32_t ticks;
  int8_t dir;
  int64_t last_pulse_us;
  int64_t last_drive_us;
  bool idle_pending;
};

portMUX_TYPE g_enc_mux = portMUX_INITIALIZER_UNLOCKED;
EncChannelState g_left = {RoverConfig::PIN_ENC_LEFT_DO, 0, 1, 0, 0, false};
EncChannelState g_right = {RoverConfig::PIN_ENC_RIGHT_DO, 0, 1, 0, 0, false};

void IRAM_ATTR handleEncoderPulseISR(EncChannelState& ch) {
  if (gpio_get_level(static_cast<gpio_num_t>(ch.pin)) == 0) {
    return;
  }
  const int64_t now_us = esp_timer_get_time();
  if ((now_us - ch.last_pulse_us) < RoverConfig::ENC_DEBOUNCE_MIN_US) {
    return;
  }
  portENTER_CRITICAL_ISR(&g_enc_mux);
  const int64_t prev_pulse_us = ch.last_pulse_us;
  ch.last_pulse_us = now_us;
  const bool actively_driven = (ch.last_drive_us != 0) && ((now_us - ch.last_drive_us) <= ENC_COAST_HOLD_US);
  if (actively_driven) {
    ch.idle_pending = false;
    ch.ticks += static_cast<int32_t>(ch.dir);
  } else if (ch.idle_pending && ((now_us - prev_pulse_us) <= ENC_IDLE_PAIR_US)) {
    ch.ticks += static_cast<int32_t>(ch.dir);
  } else {
    ch.idle_pending = true;
  }
  portEXIT_CRITICAL_ISR(&g_enc_mux);
}

void IRAM_ATTR onLeftEncoderISR() {
  handleEncoderPulseISR(g_left);
}

void IRAM_ATTR onRightEncoderISR() {
  handleEncoderPulseISR(g_right);
}

}  // namespace

namespace WheelEncoders {

void begin() {
  pinMode(RoverConfig::PIN_ENC_LEFT_DO, INPUT_PULLUP);
  pinMode(RoverConfig::PIN_ENC_RIGHT_DO, INPUT_PULLUP);
  const int64_t now_us = esp_timer_get_time();
  portENTER_CRITICAL(&g_enc_mux);
  g_left.last_pulse_us = now_us;
  g_right.last_pulse_us = now_us;
  g_left.last_drive_us = 0;
  g_right.last_drive_us = 0;
  g_left.idle_pending = false;
  g_right.idle_pending = false;
  portEXIT_CRITICAL(&g_enc_mux);
  attachInterrupt(digitalPinToInterrupt(RoverConfig::PIN_ENC_LEFT_DO), onLeftEncoderISR, RISING);
  attachInterrupt(digitalPinToInterrupt(RoverConfig::PIN_ENC_RIGHT_DO), onRightEncoderISR, RISING);
}

void setDirections(int8_t left_dir, int8_t right_dir) {
  const int64_t now_us = esp_timer_get_time();
  portENTER_CRITICAL(&g_enc_mux);
  if (left_dir != 0) {
    g_left.dir = (left_dir > 0) ? 1 : -1;
    g_left.last_drive_us = now_us;
  }
  if (right_dir != 0) {
    g_right.dir = (right_dir > 0) ? 1 : -1;
    g_right.last_drive_us = now_us;
  }
  portEXIT_CRITICAL(&g_enc_mux);
}

void setMotionContext(int16_t logical_left_permille, int16_t logical_right_permille, uint32_t now_ms) {
  (void)now_ms;
  const int64_t now_us = esp_timer_get_time();
  portENTER_CRITICAL(&g_enc_mux);
  if (abs(static_cast<int>(logical_left_permille)) >= 60) {
    g_left.dir = (logical_left_permille > 0) ? 1 : -1;
    g_left.last_drive_us = now_us;
    g_left.idle_pending = false;
  }
  if (abs(static_cast<int>(logical_right_permille)) >= 60) {
    g_right.dir = (logical_right_permille > 0) ? 1 : -1;
    g_right.last_drive_us = now_us;
    g_right.idle_pending = false;
  }
  portEXIT_CRITICAL(&g_enc_mux);
}

void readTicks(int32_t& left_ticks, int32_t& right_ticks) {
  portENTER_CRITICAL(&g_enc_mux);
  left_ticks = g_left.ticks;
  right_ticks = g_right.ticks;
  portEXIT_CRITICAL(&g_enc_mux);
}

void resetTicks() {
  portENTER_CRITICAL(&g_enc_mux);
  g_left.ticks = 0;
  g_right.ticks = 0;
  g_left.idle_pending = false;
  g_right.idle_pending = false;
  portEXIT_CRITICAL(&g_enc_mux);
}

}  // namespace WheelEncoders
