#include <math.h>
#include <stdio.h>
#include "gimbal_task.h"
#include "user_lib.h"
#include "smc_controller.h"

#define PI 3.14159265358979323846f
#define User_yaw 1
#define User_pitch 2
#define PITCH_LIMIT_DEADZONE 0.05f
/* Inject the measured control period used by the production angle functions. */
static fp32 gimbal_control_dt_s = 0.001f;
static smc_controller_t yaw_smc_controller;
#include "yaw_angle_under_test.h"

static unsigned failures;
#define CHECK(condition, message) do { \
    if (!(condition)) { printf("FAIL: %s\n", message); ++failures; } \
} while (0)

static void test_no_input_holds_heading(void)
{
    gimbal_motor_t motor = {0};
    const fp32 measured[] = {0.0f, 2.5f, 3.13f, -3.13f, -2.5f, 0.0f};
    unsigned i;
    for (i = 0; i < sizeof(measured) / sizeof(measured[0]); ++i) {
        motor.absolute_angle = measured[i];
        gimbal_absolute_angle_limit(&motor, 0.0f, User_yaw);
        CHECK(fabsf(motor.absolute_angle_set) < 1e-6f,
              "external yaw movement must not drag a stationary target");
    }
}

static void test_wrap_uses_shortest_error(void)
{
    const fp32 actual[] = {3.13f, -3.13f};
    const fp32 target[] = {-3.13f, 3.13f};
    const fp32 expected[] = {0.02318531f, -0.02318531f};
    unsigned i;
    for (i = 0; i < 2; ++i) {
        gimbal_motor_t motor = {0};
        gimbal_PID_t pid = {0};
        pid.kp = 1.0f;
        pid.max_out = 10.0f;
        motor.absolute_angle = actual[i];
        motor.absolute_angle_set = target[i];
        gimbal_absolute_angle_limit(&motor, 0.0f, User_yaw);
        CHECK(fabsf(gimbal_PID_calc(&pid, motor.absolute_angle,
                                   motor.absolute_angle_set, 0.0f) - expected[i]) < 1e-5f,
              "crossing the angle boundary requests a small correction");
    }
}

static void test_input_wraps_without_discarding_target(void)
{
    gimbal_motor_t motor = {0};
    motor.absolute_angle = 3.0f;
    motor.absolute_angle_set = 3.141f;
    gimbal_absolute_angle_limit(&motor, 0.1f, User_yaw);
    CHECK(fabsf(motor.absolute_angle_set - (-3.14018531f)) < 1e-5f,
          "target crosses pi without being replaced by an angle near feedback");
}

static void test_pitch_still_obeys_mechanical_limits(void)
{
    gimbal_motor_t motor = {0};
    unsigned i;
    motor.max_relative_angle = 0.4f;
    motor.min_relative_angle = -0.2f;
    for (i = 0; i < 1000; ++i) gimbal_absolute_angle_limit(&motor, 1.0f, User_pitch);
    CHECK(fabsf(motor.absolute_angle_set - 0.35f) < 1e-6f, "pitch upper limit");
    for (i = 0; i < 1000; ++i) gimbal_absolute_angle_limit(&motor, -2.0f, User_pitch);
    CHECK(fabsf(motor.absolute_angle_set - (-0.15f)) < 1e-6f, "pitch lower limit");
}

static void test_held_input_cannot_lap_slow_or_stalled_motor(void)
{
    unsigned mode, moving, i;
    int direction;
    for (mode = 0; mode < 2; ++mode) {
        for (moving = 0; moving < 2; ++moving) {
            for (direction = -1; direction <= 1; direction += 2) {
                gimbal_motor_t motor = {0};
                fp32 actual = 1.7f, target = 1.7f;
                int wrong_direction = 0, excessive_lead = 0;
                for (i = 0; i < 6000; ++i) {
                    fp32 error;
                    actual = rad_format(actual + (fp32)direction * (fp32)moving * 0.0005f);
                    motor.absolute_angle = motor.relative_angle = actual;
                    motor.absolute_angle_set = motor.relative_angle_set = target;
                    if (mode == 0) {
                        gimbal_absolute_angle_limit(&motor, direction * 0.033f, User_yaw);
                        target = motor.absolute_angle_set;
                    } else {
                        gimbal_relative_angle_limit(&motor, direction * 0.033f, User_yaw);
                        target = motor.relative_angle_set;
                    }
                    error = rad_format(target - actual);
                    wrong_direction |= direction * error < -1e-5f;
                    excessive_lead |= fabsf(error) > 2.00001f;
                }
                CHECK(!wrong_direction, "held yaw input must not reverse position error by lapping feedback");
                CHECK(!excessive_lead, "slow/stalled motor must not accumulate more than 2 rad of target lead");
            }
        }
    }
}

static void test_limit_blocks_only_input_that_increases_excess_lead(void)
{
    gimbal_motor_t motor = {0};
    motor.absolute_angle_set = 2.5f; /* External disturbance already exceeds lead budget. */
    gimbal_absolute_angle_limit(&motor, 0.1f, User_yaw);
    CHECK(fabsf(motor.absolute_angle_set - 2.5f) < 1e-6f,
          "blocked input must not pull an existing target toward feedback");
    gimbal_absolute_angle_limit(&motor, -0.1f, User_yaw);
    CHECK(fabsf(motor.absolute_angle_set - 2.498f) < 1e-6f,
          "reverse input must be accepted to reduce existing excess lead");
    gimbal_absolute_angle_limit(&motor, 0.0f, User_yaw);
    CHECK(fabsf(motor.absolute_angle_set - 2.498f) < 1e-6f, "release holds the accepted target");
}

static void test_angle_rate_uses_elapsed_time_and_stops_on_release(void)
{
    unsigned mode, axis, period, i;
    const fp32 dt[] = {0.001f, 0.004f};
    const unsigned cycles[] = {100, 25};
    for (mode = 0; mode < 2; ++mode) {
        for (axis = User_yaw; axis <= User_pitch; ++axis) {
            for (period = 0; period < 2; ++period) {
                gimbal_motor_t motor = {0};
                fp32 target, expected = axis == User_yaw ? 0.2f : 0.1f;
                motor.max_relative_angle = 1.0f;
                motor.min_relative_angle = -1.0f;
                gimbal_control_dt_s = dt[period];
                for (i = 0; i < cycles[period]; ++i) {
                    if (mode == 0) gimbal_absolute_angle_limit(&motor, 1.0f, axis);
                    else gimbal_relative_angle_limit(&motor, 1.0f, axis);
                }
                target = mode == 0 ? motor.absolute_angle_set : motor.relative_angle_set;
                CHECK(fabsf(target - expected) < 1e-5f,
                      "100 ms of command respects yaw/pitch angular rate at either period");
                if (mode == 0) gimbal_absolute_angle_limit(&motor, 0.0f, axis);
                else gimbal_relative_angle_limit(&motor, 0.0f, axis);
                CHECK(fabsf((mode == 0 ? motor.absolute_angle_set : motor.relative_angle_set) - target) < 1e-6f,
                      "release must not drain a backlog of discarded input");
                for (i = 0; i < cycles[period]; ++i) {
                    if (mode == 0) gimbal_absolute_angle_limit(&motor, -1.0f, axis);
                    else gimbal_relative_angle_limit(&motor, -1.0f, axis);
                }
                CHECK(fabsf(mode == 0 ? motor.absolute_angle_set : motor.relative_angle_set) < 1e-5f,
                      "reverse command changes target direction immediately at the configured rate");
            }
        }
    }
    gimbal_control_dt_s = 0.001f;
}

static void test_zero_time_and_stalled_task_do_not_jump_target(void)
{
    gimbal_motor_t motor = {0};
    gimbal_control_dt_s = 0.0f;
    gimbal_absolute_angle_limit(&motor, 1.0f, User_yaw);
    CHECK(fabsf(motor.absolute_angle_set) < 1e-6f, "no elapsed time accepts no increment");
    gimbal_control_dt_s = 0.5f;
    gimbal_absolute_angle_limit(&motor, 1.0f, User_yaw);
    CHECK(fabsf(motor.absolute_angle_set - 0.02f) < 1e-6f,
          "long scheduling pause grants at most 10 ms of target movement");
    gimbal_control_dt_s = 0.001f;
}

static void test_mode_change_starts_at_feedback_without_old_target_backlog(void)
{
    gimbal_control_t control = {0};
    control.gimbal_yaw_motor.absolute_angle = 2.3f;
    control.gimbal_yaw_motor.absolute_angle_set = -2.8f;
    control.gimbal_pitch_motor.absolute_angle = 0.1f;
    control.gimbal_pitch_motor.absolute_angle_set = -0.1f;
    control.gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
    control.gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
    gimbal_mode_change_control_transit(&control);
    CHECK(fabsf(control.gimbal_yaw_motor.absolute_angle_set - 2.3f) < 1e-6f &&
          fabsf(control.gimbal_pitch_motor.absolute_angle_set - 0.1f) < 1e-6f,
          "entering gyro mode seeds both targets from feedback");
    gimbal_absolute_angle_limit(&control.gimbal_yaw_motor, 0.0f, User_yaw);
    CHECK(fabsf(control.gimbal_yaw_motor.absolute_angle_set - 2.3f) < 1e-6f,
          "no old target is replayed after switching modes");
    control.gimbal_yaw_motor.relative_angle = -1.4f;
    control.gimbal_pitch_motor.relative_angle = 0.05f;
    control.gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE;
    control.gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE;
    gimbal_mode_change_control_transit(&control);
    CHECK(fabsf(control.gimbal_yaw_motor.relative_angle_set + 1.4f) < 1e-6f &&
          fabsf(control.gimbal_pitch_motor.relative_angle_set - 0.05f) < 1e-6f,
          "entering encoder mode seeds both targets from feedback");
}

int main(void)
{
    test_no_input_holds_heading();
    test_wrap_uses_shortest_error();
    test_input_wraps_without_discarding_target();
    test_pitch_still_obeys_mechanical_limits();
    test_held_input_cannot_lap_slow_or_stalled_motor();
    test_limit_blocks_only_input_that_increases_excess_lead();
    test_angle_rate_uses_elapsed_time_and_stops_on_release();
    test_zero_time_and_stalled_task_do_not_jump_target();
    test_mode_change_starts_at_feedback_without_old_target_backlog();
    printf("Yaw angle tests: %u failure(s)\n", failures);
    return failures ? 1 : 0;
}
