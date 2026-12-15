#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H
#include "mecanum_kinematics.h"

#define CHASSIS_VELOCITY_TIMEOUT_MS 250u
#define CHASSIS_MOTION_TIMEOUT_MS 30000u
#define CHASSIS_CALIBRATION { \
    .wheelbase_mm = 0.0f, .track_mm = 0.0f, \
    .pulses_per_mm = 0.0f, \
    .diameter_mm = 0.0f, .pulses_per_wheel_rev = 0.0f, \
    .max_wheel_mm_s = 0.0f, .verified = false \
}
#endif
