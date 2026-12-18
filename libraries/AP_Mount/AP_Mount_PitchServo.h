#pragma once

#include "AP_Mount_config.h"

#if HAL_MOUNT_SERVO_ENABLED
#include <AP_Math/AP_Math.h>

namespace AP_Mount_PitchServo
{
// down_bf is the NED down unit vector expressed in aircraft body coordinates.
float target_angle(const Vector3f &down_bf, float elevation_rad, float previous_rad);
}
#endif // HAL_MOUNT_SERVO_ENABLED
