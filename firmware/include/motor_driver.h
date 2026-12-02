#pragma once

#include <stdint.h>

#include "rover_state.h"

namespace MotorDriver {

void begin();

void update(int16_t target_left_permille,
            int16_t target_right_permille,
            const SharedTuningState& tuning,
            float dt_sec,
            bool active_brake,
            int16_t& applied_left_permille,
            int16_t& applied_right_permille);

void emergencyStop();

}  // namespace MotorDriver
