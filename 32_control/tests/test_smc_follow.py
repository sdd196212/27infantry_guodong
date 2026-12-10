"""Run real SMC/waveform C and gimbal integration tests with host GCC.

Run: python tests/test_smc_follow.py
Set CC to a complete GCC installation if it is not on PATH.
Hardware clock/offline inputs use the existing host harness.
"""
from pathlib import Path
import os
import subprocess

import test_jetson_gimbal as host

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "work" / "smc-follow-test"

integration = r'''
static int failures;
#define CHECK(condition, label) do { if (!(condition)) { \
    printf("FAIL: %s (line %d)\n", label, __LINE__); ++failures; } } while (0)
#define NEAR(a, b) (fabsf((a) - (b)) < 0.00001f)
int main(void)
{
    RC_ctrl_t rc = {0};
    gimbal_control_t control = {0};
    gimbal_motor_t *yaw = &control.gimbal_yaw_motor;
    control.gimbal_rc_ctrl = &rc;
    yaw->gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
    smc_controller_init(&yaw_smc_controller);
    yaw_smc_follow_init(&yaw_smc_follow,
                        GIMBAL_YAW_SMC_FOLLOW_FREQUENCY_HZ,
                        20.0f * PI / 180.0f, /* Fixed amplitude fixture, independent of bench tuning. */
                        GIMBAL_YAW_SMC_FOLLOW_WAVEFORM);
    rc.rc.s[GIMBAL_YAW_SMC_FOLLOW_SWITCH_CHANNEL] = RC_SW_UP;
    CHECK(!gimbal_yaw_smc_follow_control(&control), "upper switch does not enable test");
    rc.rc.s[GIMBAL_YAW_SMC_FOLLOW_SWITCH_CHANNEL] = RC_SW_MID;
    CHECK(gimbal_yaw_smc_follow_control(&control), "middle switch enables test");
    CHECK(gimbal_yaw_debug.test_active && yaw->absolute_angle_set == 0.0f,
          "entry captures measured angle");
    now += 100U;
    gimbal_control_dt_s = 0.002f;
    gimbal_yaw_smc_follow_control(&control);
#if GIMBAL_YAW_SMC_FOLLOW_WAVEFORM == YAW_SMC_FOLLOW_WAVEFORM_SQUARE
    CHECK(NEAR(gimbal_yaw_debug.test_target, 0.34906585f), "macro selects square plateau");
#else
    CHECK(NEAR(gimbal_yaw_debug.test_target, 0.2824002f), "macro selects sine phase");
#endif
    CHECK(NEAR(yaw->absolute_angle_set, 0.014f), "test target obeys 7 rad/s slope at 2 ms");
    now += 234U;
    gimbal_yaw_smc_follow_control(&control);
    CHECK(gimbal_yaw_debug.test_target < 0.0f, "second half-cycle requests negative offset");
    CHECK(NEAR(yaw->absolute_angle_set, 0.0f), "negative transition is also slope limited");

    yaw->absolute_angle = 0.2f;
    rc.rc.s[GIMBAL_YAW_SMC_FOLLOW_SWITCH_CHANNEL] = RC_SW_DOWN;
    CHECK(gimbal_yaw_smc_follow_control(&control), "exit consumes one cycle");
    CHECK(!gimbal_yaw_debug.test_active && NEAR(yaw->absolute_angle_set, 0.2f),
          "exit holds measured angle");
    CHECK(!yaw_smc_controller.initialized, "exit resets SMC derivative history");
    CHECK(!gimbal_yaw_smc_follow_control(&control), "following cycles return normal control");
    rc.rc.s[GIMBAL_YAW_SMC_FOLLOW_SWITCH_CHANNEL] = RC_SW_MID;
    yaw->gimbal_motor_mode = GIMBAL_MOTOR_RAW;
    CHECK(!gimbal_yaw_smc_follow_control(&control), "raw mode cannot start test");
    yaw->gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
    offline = 1;
    CHECK(!gimbal_yaw_smc_follow_control(&control), "offline remote cannot start test");
    offline = 0;
    gimbal_yaw_smc_follow_control(&control);
    offline = 1;
    gimbal_yaw_smc_follow_control(&control);
    CHECK(!gimbal_yaw_debug.test_active, "remote loss stops active test");
    offline = 0;

    /* Exercise the actual gimbal-to-SMC call, not just the standalone API. */
    yaw->absolute_angle = -0.1f;
    yaw->absolute_angle_set = 0.0f;
    yaw->motor_gyro = 0.0f;
    gimbal_yaw_smc_angle_control(yaw);
    yaw->absolute_angle_set = 0.001f;
    gimbal_yaw_smc_angle_control(yaw);
    CHECK(fabsf(yaw_smc_controller.dref - 28.6478898f) < 0.001f,
          "gimbal forwards actual 2 ms period to SMC");
    gimbal_control_dt_s = 0.0f;
    gimbal_yaw_smc_angle_control(yaw);
    CHECK(yaw->given_current == 0 && !yaw_smc_controller.initialized,
          "invalid measured period clears motor output");
    printf("%s: gimbal SMC integration, waveform %u\n",
           failures ? "FAILED" : "PASS", (unsigned)GIMBAL_YAW_SMC_FOLLOW_WAVEFORM);
    return failures ? 1 : 0;
}
'''


def compile_and_run(source, name, defines=()):
    exe = BUILD / (name + ".exe")
    subprocess.run([
        os.environ.get("CC", "gcc"), "-std=c99", "-Wall", "-Wextra", "-Werror",
        "-Wno-unused-function", "-Wno-unused-variable", "-I" + str(ROOT / "USER/task"),
        *defines, str(source), str(ROOT / "USER/task/smc_controller.c"),
        str(ROOT / "USER/task/yaw_smc_follow.c"), "-lm", "-o", str(exe),
    ], check=True)
    subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    BUILD.mkdir(parents=True, exist_ok=True)
    compile_and_run(ROOT / "tests/test_smc_follow.c", "unit")
    support = r'''
#define YAW_GIMBAL_MOTOR_TOE 1
static yaw_smc_follow_t yaw_smc_follow;
static smc_controller_t yaw_smc_controller;
'''
    functions = "\n".join(host.function(host.task, name) for name in (
        "gimbal_PID_clear", "gimbal_angle_increment_limit", "gimbal_yaw_target_update",
        "gimbal_absolute_angle_limit", "gimbal_yaw_smc_follow_control",
        "gimbal_yaw_smc_angle_control"))
    source = BUILD / "integration.c"
    source.write_text(
        host.preamble + '#include "smc_controller.h"\n#include "yaw_smc_follow.h"\n'
        + host.headers + host.environment + support + functions + integration,
        encoding="utf-8")
    compile_and_run(source, "square", [
        "-DGIMBAL_YAW_SMC_FOLLOW_ENABLE=1",
        "-DGIMBAL_YAW_SMC_FOLLOW_WAVEFORM=YAW_SMC_FOLLOW_WAVEFORM_SQUARE"])
    compile_and_run(source, "sine", [
        "-DGIMBAL_YAW_SMC_FOLLOW_ENABLE=1",
        "-DGIMBAL_YAW_SMC_FOLLOW_WAVEFORM=YAW_SMC_FOLLOW_WAVEFORM_SINE"])
