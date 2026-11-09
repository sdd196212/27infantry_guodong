#include <math.h>
#include <stdio.h>
#include "gimbal_task.h"

/* The runner extracts the real feedback function and encoder conversion. */
#include "gimbal_pitch_feedback_under_test.h"

static unsigned failures;
#define CHECK(condition, message) do { \
    if (!(condition)) { printf("FAIL: %s\n", message); ++failures; } \
} while (0)

static void test_measured_pitch_direction(void)
{
    gimbal_control_t control = {0};
    motor_measure_t pitch = {0}, yaw = {0};
    fp32 angles[3] = {0.4f, -0.7f, 0.0f};
    fp32 gyro[3] = {0.0f, -0.8f, 0.3f};
    const int encoder_deltas[] = {128, -128};
    const fp32 roll_samples[] = {0.09817477f, -0.09817477f};
    const fp32 x_rates[] = {0.2f, -0.2f};
    unsigned i;

    control.gimbal_INT_angle_point = angles;
    control.gimbal_INT_gyro_point = gyro;
    control.gimbal_pitch_motor.gimbal_motor_measure = &pitch;
    control.gimbal_yaw_motor.gimbal_motor_measure = &yaw;
    control.gimbal_pitch_motor.offset_ecd = 4096;
    control.gimbal_yaw_motor.offset_ecd = 4096;
    pitch.ecd = yaw.ecd = 4096;
    gimbal_feedback_update(&control);
    CHECK(fabsf(control.gimbal_pitch_motor.relative_angle) < 1e-6f,
          "reference encoder position has zero relative pitch");

    /* Hardware observation: raising the head increases encoder and raw roll/X.
     * Synthetic magnitudes cover both directions; other IMU axes are nonzero
     * so selecting pitch/Y instead of roll/X also fails this regression. */
    for (i = 0; i < 2; ++i) {
        pitch.ecd = (uint16_t)(4096 + encoder_deltas[i]);
        angles[INS_ROLL_ADDRESS_OFFSET] = roll_samples[i];
        gyro[INS_GYRO_X_ADDRESS_OFFSET] = x_rates[i];
        gimbal_feedback_update(&control);
        CHECK(control.gimbal_pitch_motor.absolute_angle * encoder_deltas[i] > 0,
              "absolute pitch follows the measured encoder direction");
        CHECK(control.gimbal_pitch_motor.motor_gyro * encoder_deltas[i] > 0,
              "pitch angular rate follows motion, allowing negative feedback");
        CHECK(fabsf(control.gimbal_pitch_motor.absolute_angle -
                    control.gimbal_pitch_motor.relative_angle) < 1e-5f,
              "moving pitch on a level stationary chassis preserves chassis tilt");
        CHECK(fabsf(control.gimbal_yaw_motor.absolute_angle - 0.4f) < 1e-6f &&
              fabsf(control.gimbal_yaw_motor.motor_gyro - 0.3f) < 1e-6f,
              "yaw still uses its own IMU channels");
    }
}

int main(void)
{
    test_measured_pitch_direction();
    printf("Gimbal pitch feedback tests: %u failure(s)\n", failures);
    return failures ? 1 : 0;
}
