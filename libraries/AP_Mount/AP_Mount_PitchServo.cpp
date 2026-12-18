#include "AP_Mount_PitchServo.h"

#if HAL_MOUNT_SERVO_ENABLED

#include "AP_Mount_Servo.h"
#include <AP_AHRS/AP_AHRS.h>

float AP_Mount_PitchServo::target_angle(const Vector3f &down_bf, float elevation_rad, float previous_rad)
{
    const float authority = norm(down_bf.x, down_bf.z);
    if (authority < 0.01f) {
        // Pitch has no useful elevation authority when its axis is vertical.
        return previous_rad;
    }

    // Camera ray in body coordinates is (cos(angle), 0, -sin(angle)).
    // Its dot product with down_bf must equal -sin(elevation).
    const float base = atan2f(down_bf.x, down_bf.z);
    const float offset = safe_asin(sinf(elevation_rad) / authority);
    return previous_rad + wrap_PI(base + offset - previous_rad);
}

void AP_Mount_Servo::update_pitch_only_output(const MountAngleTarget& angle_rad)
{
    if (!pitch_range_valid()) {
        _angle_bf_output_rad.y = 0;
        return;
    }

    if (!angle_rad.pitch_is_ef) {
        _pitch_only_output_rad = angle_rad.pitch;
    } else {
        Quaternion attitude;
        if (AP::ahrs().get_quaternion(attitude)) {
            Matrix3f body_to_ned;
            attitude.rotation_matrix(body_to_ned);
            // The third row gives earth down expressed in the aircraft frame.
            _pitch_only_output_rad = AP_Mount_PitchServo::target_angle(
                                         body_to_ned.c, angle_rad.pitch, _pitch_only_output_rad);
        }
    }

    _pitch_only_output_rad = constrain_float(_pitch_only_output_rad,
                             radians(_params.pitch_angle_min),
                             radians(_params.pitch_angle_max));
    _angle_bf_output_rad.y = _pitch_only_output_rad;
}

#endif // HAL_MOUNT_SERVO_ENABLED
