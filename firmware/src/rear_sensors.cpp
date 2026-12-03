#include "rear_sensors.h"

#include <Arduino.h>

#include "protocol.h"
#include "rover_pins_config.h"
#include "ultrasonic_filter.h"

namespace {

struct UsHardwareChannel {
  uint8_t trig_pin;
  uint8_t echo_pin;
  volatile uint32_t trig_us;
  volatile uint32_t rise_us;
  volatile uint32_t echo_us;
  volatile bool awaiting_echo;
  volatile bool new_sample;
  volatile uint32_t last_echo_ms;
  UltrasonicFilter::ChannelFilter filter;
};

UsHardwareChannel g_front = {
    RoverConfig::PIN_FRONT_US_TRIG, RoverConfig::PIN_FRONT_US_ECHO, 0, 0, 0, false, false, 0, {}};
UsHardwareChannel g_rear = {
    RoverConfig::PIN_REAR_US_TRIG, RoverConfig::PIN_REAR_US_ECHO, 0, 0, 0, false, false, 0, {}};

volatile uint8_t g_active_ping_ch = 0;
UltrasonicFilter::PingScheduler g_sched;

void IRAM_ATTR handleEchoIsr(UsHardwareChannel& ch, uint8_t channel_id) {
  if (!ch.awaiting_echo || g_active_ping_ch != channel_id) {
    return;
  }
  const uint32_t now_us = micros();
  const uint32_t since_trig = now_us - ch.trig_us;
  if (since_trig > 32000u) {
    ch.awaiting_echo = false;
    ch.rise_us = 0;
    return;
  }
  if (digitalRead(ch.echo_pin) == HIGH) {
    // HC-SR04 hardware asserts ECHO synchronously 200-800us after TRIG; reject stray motor EMI >1.2ms
    if (ch.rise_us == 0 && since_trig >= 150u && since_trig <= 1200u) {
      ch.rise_us = now_us;
    } else {
      ch.rise_us = 0;
    }
  } else if (ch.rise_us != 0) {
    const uint32_t width = now_us - ch.rise_us;
    ch.rise_us = 0;
    ch.awaiting_echo = false;
    if (UltrasonicFilter::ChannelFilter::isValidPulse(since_trig, width)) {
      ch.echo_us = width;
      ch.new_sample = true;
      ch.last_echo_ms = millis();
    }
  }
}

void IRAM_ATTR frontEchoIsr() {
  handleEchoIsr(g_front, 0u);
}

void IRAM_ATTR rearEchoIsr() {
  handleEchoIsr(g_rear, 1u);
}

void triggerChannel(UsHardwareChannel& ch, uint8_t channel_id) {
  g_front.awaiting_echo = false;
  g_rear.awaiting_echo = false;
  g_active_ping_ch = channel_id;
  ch.rise_us = 0;
  ch.trig_us = micros();
  ch.awaiting_echo = true;
  digitalWrite(ch.trig_pin, HIGH);
  delayMicroseconds(10);
  digitalWrite(ch.trig_pin, LOW);
}

void consumeEchoSample(UsHardwareChannel& ch) {
  if (ch.new_sample) {
    ch.new_sample = false;
    ch.filter.onEcho(ch.echo_us, ch.last_echo_ms);
  }
}

}  // namespace

namespace RearSensors {

void begin() {
  g_front.filter.reset();
  g_rear.filter.reset();
  g_front.new_sample = false;
  g_rear.new_sample = false;
  g_sched.reset();

  pinMode(g_front.trig_pin, OUTPUT);
  digitalWrite(g_front.trig_pin, LOW);
  pinMode(g_front.echo_pin, INPUT);
  attachInterrupt(digitalPinToInterrupt(g_front.echo_pin), frontEchoIsr, CHANGE);

  pinMode(g_rear.trig_pin, OUTPUT);
  digitalWrite(g_rear.trig_pin, LOW);
  pinMode(g_rear.echo_pin, INPUT);
  attachInterrupt(digitalPinToInterrupt(g_rear.echo_pin), rearEchoIsr, CHANGE);

  Serial.printf("[AUX] Dual HC-SR04 ready: Front(0deg TRIG=%u,ECHO=%u) Rear(180deg TRIG=%u,ECHO=%u) @10Hz alt\n",
                g_front.trig_pin, g_front.echo_pin, g_rear.trig_pin, g_rear.echo_pin);
}

void update(uint32_t now_ms,
            RearSensorSnapshot& out,
            float pitch_deg,
            bool is_stationary,
            bool tof_ok,
            uint16_t tof_min_front_mm,
            int16_t cmd_fwd_pm,
            bool rear_guard_enabled) {
  consumeEchoSample(g_front);
  consumeEchoSample(g_rear);

  uint8_t ping_ch = 0u;
  if (g_sched.pollNextChannel(now_ms, ping_ch)) {
    g_front.filter.checkTimeout(now_ms);
    g_rear.filter.checkTimeout(now_ms);
    if (ping_ch == 0u) {
      triggerChannel(g_front, 0u);
    } else {
      triggerChannel(g_rear, 1u);
    }
  }

  const bool tof_clear_ahead = tof_ok && (tof_min_front_mm >= 450u);
  g_front.filter.updateFloorBaseline(is_stationary, pitch_deg, tof_clear_ahead);
  g_rear.filter.updateFloorBaseline(is_stationary, -pitch_deg, true);

  uint8_t mask = 0;
  if (g_rear.filter.detected) mask |= AUX_SENS_US_REAR;
  if (g_front.filter.detected) mask |= AUX_SENS_US_FRONT;

  out.rear_mm = g_rear.filter.dist_mm;
  out.front_us_mm = g_front.filter.dist_mm;
  out.side_left_mm = g_front.filter.dist_mm;
  out.side_right_mm = ROVER2WD_TOF_INVALID_MM;
  out.sensor_mask = mask;
  out.cliff_mask = 0u;
  out.rear_ok = g_rear.filter.detected;
  out.front_ok = g_front.filter.detected;
  out.front_range_rate_mmps = g_front.filter.range_rate_mmps;
  out.rear_range_rate_mmps = g_rear.filter.range_rate_mmps;
  out.front_floor_clutter = g_front.filter.isFloorClutter(pitch_deg);
  out.rear_floor_clutter = g_rear.filter.isFloorClutter(-pitch_deg);
  out.front_blocked = UltrasonicFilter::evaluateFrontBlock(
      g_front.filter, tof_ok, tof_min_front_mm, RoverConfig::FRONT_US_STOP_MM, pitch_deg, cmd_fwd_pm);
  out.rear_blocked = UltrasonicFilter::evaluateRearBlock(
      g_rear.filter, rear_guard_enabled, RoverConfig::REAR_GUARD_STOP_MM, pitch_deg, cmd_fwd_pm);
}

}  // namespace RearSensors
