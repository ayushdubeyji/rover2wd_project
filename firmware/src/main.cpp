#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_system.h>

#include "control_task.h"
#include "network_task.h"
#include "protocol.h"
#include "rover_pins_config.h"
#include "rover_state.h"

namespace {

static constexpr uint32_t RTC_BO_MAGIC = 0xB007B007u;
RTC_NOINIT_ATTR uint32_t g_rtc_bo_magic;
RTC_NOINIT_ATTR uint8_t g_rtc_bo_streak;

void driveAllMotorPinsLow() {
  const gpio_num_t pins[6] = {
      static_cast<gpio_num_t>(RoverConfig::PIN_DRV_LEFT_IN1),
      static_cast<gpio_num_t>(RoverConfig::PIN_DRV_LEFT_IN2),
      static_cast<gpio_num_t>(RoverConfig::PIN_DRV_LEFT_IN2_ALT),
      static_cast<gpio_num_t>(RoverConfig::PIN_DRV_RIGHT_IN3),
      static_cast<gpio_num_t>(RoverConfig::PIN_DRV_RIGHT_IN4),
      static_cast<gpio_num_t>(RoverConfig::PIN_DRV_RIGHT_IN4_ALT),
  };
  for (int i = 0; i < 6; ++i) {
    gpio_reset_pin(pins[i]);
    gpio_set_direction(pins[i], GPIO_MODE_OUTPUT);
    gpio_set_level(pins[i], 0);
  }
}

static void __attribute__((constructor(101))) earlyHoldMotorsLow() {
  driveAllMotorPinsLow();
}

const char* resetReasonLabel(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_SW: return "SW";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    default: return "OTHER";
  }
}

}  // namespace

void setup() {
  driveAllMotorPinsLow();
  Serial.setRxBufferSize(512);
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  delay(30);
  const esp_reset_reason_t rst = esp_reset_reason();
  if (rst == ESP_RST_BROWNOUT) {
    if (g_rtc_bo_magic == RTC_BO_MAGIC) {
      if (g_rtc_bo_streak < 4u) {
        ++g_rtc_bo_streak;
      }
    } else {
      g_rtc_bo_magic = RTC_BO_MAGIC;
      g_rtc_bo_streak = 1u;
    }
  } else if (rst == ESP_RST_POWERON || rst == ESP_RST_SW) {
    g_rtc_bo_magic = RTC_BO_MAGIC;
    g_rtc_bo_streak = 0u;
  } else if (g_rtc_bo_magic != RTC_BO_MAGIC) {
    g_rtc_bo_magic = RTC_BO_MAGIC;
    g_rtc_bo_streak = 0u;
  }
  Serial.printf("\n[ROVER] Boot setup() start | Reset reason: %d (%s) | bo_streak=%u\n",
                static_cast<int>(rst), resetReasonLabel(rst), g_rtc_bo_streak);
  Serial.flush();
  RoverState::init();
  RoverState::setBrownoutLevel(g_rtc_bo_streak);
  NetworkTask::startTask();
  ControlTask::startTask();
  Serial.println("[ROVER] Tasks launched");
  Serial.flush();
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}
