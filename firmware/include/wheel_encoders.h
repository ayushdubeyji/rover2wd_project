#pragma once

#include <stdint.h>

namespace WheelEncoders {

void begin();
void setDirections(int8_t left_dir, int8_t right_dir);
void setMotionContext(int16_t logical_left_permille, int16_t logical_right_permille, uint32_t now_ms);
void readTicks(int32_t& left_ticks, int32_t& right_ticks);
void resetTicks();

}  // namespace WheelEncoders
