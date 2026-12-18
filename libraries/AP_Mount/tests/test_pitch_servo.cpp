#include <AP_gtest.h>
#include <AP_Mount/AP_Mount_PitchServo.h>

#if HAL_MOUNT_SERVO_ENABLED

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

static Vector3f down_in_body(float roll_deg, float pitch_deg, float yaw_deg)
{
    Quaternion attitude;
    attitude.from_euler(radians(roll_deg), radians(pitch_deg), radians(yaw_deg));
    Matrix3f rotation;
    attitude.rotation_matrix(rotation);
    return rotation.c;
}

TEST(PitchServo, TransitionThroughVertical)
{
    float previous = 0;
    for (int16_t pitch = 0; pitch <= 120; pitch++) {
        previous = AP_Mount_PitchServo::target_angle(down_in_body(0, pitch, 45), 0, previous);
        EXPECT_NEAR(previous, -radians(pitch), 1.0e-5f);
    }
    for (int16_t pitch = 120; pitch >= 0; pitch--) {
        previous = AP_Mount_PitchServo::target_angle(down_in_body(0, pitch, -80), 0, previous);
        EXPECT_NEAR(previous, -radians(pitch), 1.0e-5f);
    }
}

TEST(PitchServo, ElevationWithRoll)
{
    for (const float roll : {
             -40.0f, 0.0f, 40.0f
             }) {
        for (const float pitch : {
                 -20.0f, 0.0f, 70.0f, 100.0f
                 }) {
            for (const float elevation : {
                     -20.0f, 0.0f, 20.0f
                     }) {
                const Vector3f down = down_in_body(roll, pitch, 35);
                const float angle = AP_Mount_PitchServo::target_angle(down, radians(elevation), -radians(pitch));
                EXPECT_NEAR(down.x * cosf(angle) - down.z * sinf(angle), -sinf(radians(elevation)), 1.0e-5f);
            }
        }
    }
}

TEST(PitchServo, StartsPastVertical)
{
    EXPECT_NEAR(AP_Mount_PitchServo::target_angle(down_in_body(0, 110, 0), 0, 0),
                radians(-110), 1.0e-5f);
    EXPECT_NEAR(AP_Mount_PitchServo::target_angle(down_in_body(0, -110, 0), 0, 0),
                radians(110), 1.0e-5f);
}

TEST(PitchServo, VerticalAxisAndUnreachableElevation)
{
    const float previous = radians(-30);
    EXPECT_FLOAT_EQ(AP_Mount_PitchServo::target_angle(Vector3f(0, 1, 0), 0, previous), previous);
    const Vector3f down = down_in_body(80, 0, 0);
    const float angle = AP_Mount_PitchServo::target_angle(down, radians(60), 0);
    EXPECT_TRUE(std::isfinite(angle));
    EXPECT_NEAR(angle, radians(90), 1.0e-5f);
}

#endif // HAL_MOUNT_SERVO_ENABLED

AP_GTEST_MAIN()
