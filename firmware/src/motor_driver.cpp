#include "motor_driver.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <math.h>

#include "motor_ramp_math.h"
#include "protocol.h"
#include "rover_pins_config.h"
#include "wheel_encoders.h"

namespace {

MotorRampMath::DualRampState g_ramp;

void writeLead(uint8_t pin, uint32_t duty) {
  ledcWrite(pin, duty);
  if (pin == RoverConfig::PIN_DRV_LEFT_IN2) {
    ledcWrite(RoverConfig::PIN_DRV_LEFT_IN2_ALT, duty);
  } else if (pin == RoverConfig::PIN_DRV_RIGHT_IN4) {
    ledcWrite(RoverConfig::PIN_DRV_RIGHT_IN4_ALT, duty);
  }
}

void writeDrv8833Pair(uint8_t pin_in1, uint8_t pin_in2, int16_t permille, uint32_t max_cap_permille, bool active_brake) {
  if (active_brake) {
    writeLead(pin_in1, RoverConfig::DRV_PWM_MAX_DUTY);
    writeLead(pin_in2, RoverConfig::DRV_PWM_MAX_DUTY);
    return;
  }
  if (abs(static_cast<int>(permille)) < 25) {
    writeLead(pin_in1, 0);
    writeLead(pin_in2, 0);
    return;
  }
  uint32_t mag = static_cast<uint32_t>(abs(static_cast<int>(permille)));
  const uint32_t hard_permille = static_cast<uint32_t>(RoverConfig::DRV_HARD_MAX_PWM_PCT) * 10u;
  const uint32_t top_pm = (max_cap_permille > hard_permille) ? hard_permille : ((max_cap_permille < 100u) ? 100u : max_cap_permille);
  if (mag > top_pm) mag = top_pm;
  uint32_t duty = (mag * RoverConfig::DRV_PWM_MAX_DUTY + 500u) / 1000u;
  const uint32_t hard_duty = (RoverConfig::DRV_PWM_MAX_DUTY * RoverConfig::DRV_HARD_MAX_PWM_PCT) / 100u;
  if (duty > hard_duty) {
    duty = hard_duty;
  }
  if (permille > 0) {
    // DRV8833 slow-decay (brake) PWM @ 20kHz: silent operation & full low/high-RPM torque
    writeLead(pin_in1, RoverConfig::DRV_PWM_MAX_DUTY);
    writeLead(pin_in2, RoverConfig::DRV_PWM_MAX_DUTY - duty);
  } else {
    writeLead(pin_in1, RoverConfig::DRV_PWM_MAX_DUTY - duty);
    writeLead(pin_in2, RoverConfig::DRV_PWM_MAX_DUTY);
  }
}

}  // namespace

namespace MotorDriver {

void begin() {
  const uint8_t pins[6] = {
      RoverConfig::PIN_DRV_LEFT_IN1,
      RoverConfig::PIN_DRV_LEFT_IN2,
      RoverConfig::PIN_DRV_LEFT_IN2_ALT,
      RoverConfig::PIN_DRV_RIGHT_IN3,
      RoverConfig::PIN_DRV_RIGHT_IN4,
      RoverConfig::PIN_DRV_RIGHT_IN4_ALT,
  };
  for (int i = 0; i < 6; ++i) {
    gpio_reset_pin(static_cast<gpio_num_t>(pins[i]));
    ledcAttach(pins[i], RoverConfig::DRV_PWM_FREQ_HZ, RoverConfig::DRV_PWM_RES_BITS);
  }
  emergencyStop();
}

void update(int16_t target_left_permille,
            int16_t target_right_permille,
            const SharedTuningState& tuning,
            float dt_sec,
            bool active_brake,
            int16_t& applied_left_permille,
            int16_t& applied_right_permille,
            float wheel_speed_mps) {
  const float hard_cap = static_cast<float>(RoverConfig::DRV_HARD_MAX_PWM_PCT) * 10.0f;
  const float max_cap = MotorRampMath::clampFloat(static_cast<float>(tuning.max_pwm_pct) * 10.0f, 100.0f, hard_cap);
  const float left_trim_gain = 1.0f + static_cast<float>(tuning.left_trim_pct) * 0.01f;
  const float right_trim_gain = 1.0f + static_cast<float>(tuning.right_trim_pct) * 0.01f;

  const float trimmed_left = MotorRampMath::clampFloat(static_cast<float>(target_left_permille) * left_trim_gain, -max_cap, max_cap);
  const float trimmed_right = MotorRampMath::clampFloat(static_cast<float>(target_right_permille) * right_trim_gain, -max_cap, max_cap);

  const uint32_t now_ms = millis();
  bool hw_brake = false;
  g_ramp.step(trimmed_left, trimmed_right, max_cap, dt_sec, now_ms, active_brake, hw_brake, RoverState::getBrownoutLevel(), wheel_speed_mps);

  if (hw_brake) {
    writeDrv8833Pair(RoverConfig::PIN_DRV_LEFT_IN1, RoverConfig::PIN_DRV_LEFT_IN2, 0, 0, true);
    writeDrv8833Pair(RoverConfig::PIN_DRV_RIGHT_IN3, RoverConfig::PIN_DRV_RIGHT_IN4, 0, 0, true);
    applied_left_permille = 0;
    applied_right_permille = 0;
    return;
  }

  const int16_t logical_left = static_cast<int16_t>(lroundf(g_ramp.left));
  const int16_t logical_right = static_cast<int16_t>(lroundf(g_ramp.right));

  WheelEncoders::setMotionContext(logical_left, logical_right, now_ms);

  const int16_t hw_left = ((tuning.flags & TUNE_FLAG_INVERT_LEFT) != 0) ? static_cast<int16_t>(-logical_left) : logical_left;
  const int16_t hw_right = ((tuning.flags & TUNE_FLAG_INVERT_RIGHT) != 0) ? static_cast<int16_t>(-logical_right) : logical_right;

  const uint32_t max_cap_pm = static_cast<uint32_t>(lroundf(max_cap));
  writeDrv8833Pair(RoverConfig::PIN_DRV_LEFT_IN1, RoverConfig::PIN_DRV_LEFT_IN2, hw_left, max_cap_pm, false);
  writeDrv8833Pair(RoverConfig::PIN_DRV_RIGHT_IN3, RoverConfig::PIN_DRV_RIGHT_IN4, hw_right, max_cap_pm, false);

  applied_left_permille = logical_left;
  applied_right_permille = logical_right;
}

void emergencyStop() {
  g_ramp.reset();
  ledcWrite(RoverConfig::PIN_DRV_LEFT_IN1, 0);
  ledcWrite(RoverConfig::PIN_DRV_LEFT_IN2, 0);
  ledcWrite(RoverConfig::PIN_DRV_LEFT_IN2_ALT, 0);
  ledcWrite(RoverConfig::PIN_DRV_RIGHT_IN3, 0);
  ledcWrite(RoverConfig::PIN_DRV_RIGHT_IN4, 0);
  ledcWrite(RoverConfig::PIN_DRV_RIGHT_IN4_ALT, 0);
}

}  // namespace MotorDriver
