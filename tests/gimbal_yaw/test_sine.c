#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include "gimbal_task.h"
#include "user_lib.h"
#include "gimbal_yaw_debug.h"
#define PI 3.14159265358979323846f
#define User_yaw 1
#define User_pitch 2
#define PITCH_LIMIT_DEADZONE 0.05f
#define DBUS_TOE 0
static fp32 gimbal_control_dt_s = 0.001f;
static uint32_t now_ms;
static int remote_error;
volatile gimbal_yaw_debug_t gimbal_yaw_debug;
static uint32_t HAL_GetTick(void) { return now_ms; }
static int toe_is_error(int device) { (void)device; return remote_error; }
#include "yaw_sine_under_test.h"
static unsigned failures;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); ++failures; } } while (0)
#define NEAR(a,b,t) CHECK(fabsf((a)-(b)) < (t))

int main(void)
{
    RC_ctrl_t rc = {0};
    gimbal_control_t control = {0};
    gimbal_motor_t *yaw = &control.gimbal_yaw_motor;
    unsigned i;
    float previous;
    control.gimbal_rc_ctrl = &rc;
    rc.rc.s[0] = RC_SW_MID;
    rc.rc.s[1] = RC_SW_DOWN;
    yaw->gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
    yaw->absolute_angle = 3.0f;
    yaw->absolute_angle_set = -2.0f;
    CHECK(!gimbal_yaw_sine_test_control(&control));
    rc.rc.s[1] = RC_SW_MID;
    now_ms = UINT32_MAX - 100U;
    CHECK(gimbal_yaw_sine_test_control(&control));
    NEAR(yaw->absolute_angle_set, 3.0f, 1e-6f);
    previous = yaw->absolute_angle_set;
    for (i = 1; i <= 1000; ++i) {
        float expected = rad_format(3.0f + 0.34906585f * sinf(2.0f * PI * 3.0f * i * 0.001f));
        ++now_ms;
        CHECK(gimbal_yaw_sine_test_control(&control));
        NEAR(rad_format(gimbal_yaw_debug.test_target - expected), 0.0f, 2e-5f);
        CHECK(fabsf(rad_format(yaw->absolute_angle_set - previous)) <=
              GIMBAL_YAW_ANGLE_RATE_RAD_S * 0.001f + 1e-5f);
        previous = yaw->absolute_angle_set;
    }
    CHECK(gimbal_yaw_debug.test_active);
    rc.rc.s[1] = RC_SW_DOWN;
    yaw->absolute_angle = 0.6f;
    CHECK(gimbal_yaw_sine_test_control(&control)); /* Exit owns this cycle. */
    NEAR(yaw->absolute_angle_set, 0.6f, 1e-6f);
    CHECK(!gimbal_yaw_debug.test_active);
    CHECK(!gimbal_yaw_sine_test_control(&control));
    rc.rc.s[1] = RC_SW_MID;
    yaw->gimbal_motor_mode = GIMBAL_MOTOR_RAW;
    CHECK(!gimbal_yaw_sine_test_control(&control));
    yaw->gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE;
    CHECK(!gimbal_yaw_sine_test_control(&control));
    yaw->gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
    remote_error = 1;
    CHECK(!gimbal_yaw_sine_test_control(&control));
    remote_error = 0;
    yaw->absolute_angle = -1.0f;
    CHECK(gimbal_yaw_sine_test_control(&control));
    NEAR(gimbal_yaw_debug.test_target, -1.0f, 1e-6f);
    now_ms += 250U; /* Sparse/jittered calls must not slow the 3 Hz waveform. */
    gimbal_yaw_sine_test_control(&control);
    NEAR(gimbal_yaw_debug.test_target, -1.34906585f, 1e-5f);
    remote_error = 1;
    gimbal_yaw_sine_test_control(&control);
    CHECK(!gimbal_yaw_debug.test_active);
    printf("Yaw sine tests: %u failure(s)\n", failures);
    return failures ? 1 : 0;
}
