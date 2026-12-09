"""Host regression for right-up auto aim/no-follow and disabled follow testing.

Run: python tests/test_switch_modes.py (CC may name a host GCC executable).
Uses real mode selectors, Jetson control, UI update and follow-test gate.
"""
import os
from pathlib import Path
import re
import subprocess

import test_jetson_gimbal as host

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "work" / "switch-modes-test"

support = r'''
static smc_controller_t yaw_smc_controller;
static yaw_smc_follow_t yaw_smc_follow;
static gimbal_control_t gimbal_control;
static chassis_behaviour_e chassis_behaviour_mode = CHASSIS_ZERO_FORCE;
#define __HAL_TIM_SetCompare(timer, channel, value) ((void)0)
'''

cases = r'''
int main(void)
{
    RC_ctrl_t rc = {0};
    chassis_move_t chassis = {0};
    const uint8_t positions[] = {RC_SW_UP, RC_SW_MID, RC_SW_DOWN};
    gimbal_control_t *c = &gimbal_control;
    c->gimbal_rc_ctrl = &rc;
    c->gimbal_pitch_motor.max_relative_angle = 0.4f;
    c->gimbal_pitch_motor.min_relative_angle = -0.2f;
    chassis.chassis_RC = &rc;
    smc_controller_init(&yaw_smc_controller);
    yaw_smc_follow_init(&yaw_smc_follow, 1.5f, 0.2f, YAW_SMC_FOLLOW_WAVEFORM_SQUARE);
    usb_jetson_init();

    for (unsigned int right = 0; right < 3; ++right)
    {
        for (unsigned int left = 0; left < 3; ++left)
        {
            rc.rc.s[0] = positions[right];
            rc.rc.s[1] = positions[left];
            /* Let the real startup state machine settle before checking modes. */
            for (int tick = 0; tick < 6100; ++tick) gimbal_behaviour_mode_set(c);
            spin_flag = 2;
            chassis_behaviour_mode_set(&chassis);
            Key_Bit_Content();
            CHECK(!spin_flag, "switch selection clears stale spin state");
            CHECK(key_content.aiming_mode == (right == 0), "UI aim enable depends only on right up");
            if (right == 0)
            {
                CHECK(chassis_behaviour_mode == CHASSIS_NO_FOLLOW_YAW &&
                      chassis.chassis_mode == CHASSIS_VECTOR_NO_FOLLOW_YAW,
                      "right up selects chassis no-follow");
                CHECK(c->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_GYRO &&
                      c->gimbal_pitch_motor.gimbal_motor_mode == GIMBAL_MOTOR_GYRO,
                      "right up selects absolute aiming for both axes");
            }
            else if (right == 1)
            {
                CHECK(chassis_behaviour_mode == CHASSIS_INFANTRY_FOLLOW_GIMBAL_YAW,
                      "right middle retains chassis following");
            }
            else
            {
                CHECK(chassis_behaviour_mode == CHASSIS_NO_MOVE &&
                      c->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_RAW,
                      "right down stops chassis and gimbal");
            }
            frame(0.1f, 0.05f, 1);
            CHECK(gimbal_jetson_control(c) == (right == 0), "only right up accepts vision target");
            CHECK(!gimbal_yaw_smc_follow_control(c) && !gimbal_yaw_debug.test_active,
                  "all switch combinations leave follow test disabled");
        }
    }

    rc.rc.s[0] = RC_SW_UP;
    rc.rc.s[1] = RC_SW_MID;
    gimbal_behaviour_mode_set(c);
    CHECK(gimbal_behaviour == GIMBAL_INIT, "startup has priority over right-up aiming");
    chassis_behaviour_mode_set(&chassis);
    CHECK(chassis_behaviour_mode == CHASSIS_NO_MOVE, "chassis stops during gimbal initialization");
    for (int tick = 0; tick < 6100; ++tick) gimbal_behaviour_mode_set(c);
    c->gimbal_yaw_motor.absolute_angle_set = 0.0f;
    c->gimbal_pitch_motor.absolute_angle_set = 0.0f;
    frame(0.1f, 0.05f, 1);
    gimbal_set_control(c);
    CHECK(NEAR(c->gimbal_yaw_motor.absolute_angle_set, -0.00003f) &&
          NEAR(c->gimbal_pitch_motor.absolute_angle_set, -0.00001f),
          "left middle no longer intercepts right-up vision control");

    /* A large vision correction must be rate and acceleration limited before
     * reaching the SMC target. The old direct assignment jumps by 0.1 rad. */
    c->gimbal_yaw_motor.absolute_angle_set = 0.0f;
    c->gimbal_pitch_motor.absolute_angle_set = 0.0f;
    rc.rc.s[0] = RC_SW_DOWN;
    CHECK(!gimbal_jetson_control(c), "leaving auto-aim resets target limiter");
    rc.rc.s[0] = RC_SW_UP;
    now += 1U;
    frame(1.0f, 0.0f, 1);
    gimbal_set_control(c);
    CHECK(NEAR(c->gimbal_yaw_motor.absolute_angle_set, -0.00003f),
          "auto-aim yaw target is acceleration limited on first frame");
    now += 1U;
    gimbal_set_control(c);
    CHECK(NEAR(c->gimbal_yaw_motor.absolute_angle_set, -0.00009f),
          "auto-aim yaw target accelerates at the configured limit");
    frame(0.1f, 0.05f, 0);
    CHECK(!gimbal_jetson_control(c), "missing target returns manual control");
    frame(0.1f, 0.05f, 1);
    now += USB_JETSON_RX_TIMEOUT_MS;
    CHECK(!gimbal_jetson_control(c), "stale target returns manual control");

    offline = 1;
    gimbal_behaviour_mode_set(c);
    chassis_behaviour_mode_set(&chassis);
    Key_Bit_Content();
    CHECK(!key_content.aiming_mode && !gimbal_jetson_control(c), "remote loss disables aiming");
    CHECK(chassis_behaviour_mode == CHASSIS_NO_MOVE, "remote loss stops chassis via gimbal stop");
    offline = 0;
    c->gimbal_cali.step = GIMBAL_CALI_START_STEP;
    gimbal_behaviour_mode_set(c);
    chassis_behaviour_mode_set(&chassis);
    CHECK(gimbal_behaviour == GIMBAL_CALI && chassis_behaviour_mode == CHASSIS_NO_MOVE,
          "calibration retains priority over auto aim and no-follow");
    printf("%s: right switch auto aim and chassis modes\n", failures ? "FAILED" : "PASS");
    return failures ? 1 : 0;
}
'''

if __name__ == "__main__":
    BUILD.mkdir(parents=True, exist_ok=True)
    extra_headers = "\n".join(re.sub(r'^#include.*$', '', host.read(p), flags=re.M) for p in (
        "USER/algorithm/user_lib.h", "USER/task/chassis_task.h", "USER/task/chassis_behaviour.h"))
    # The harness provides rad_format using the host C math library.
    extra_headers = re.sub(r'^#define rad_format.*$', '', extra_headers, flags=re.M)
    follow = host.function(host.task, "gimbal_yaw_smc_follow_control")
    functions = host.function(host.task, "gimbal_auto_aim_target_update") + "\n" + host.functions.replace(host.function(host.task, "gimbal_set_control"),
                                       follow + host.function(host.task, "gimbal_set_control"))
    functions += host.function(host.behaviour, "gimbal_cmd_to_chassis_stop")
    functions += host.function(host.read("USER/task/chassis_behaviour.c"), "chassis_behaviour_mode_set")
    functions += host.function(host.task, "Key_Bit_Content")
    source = BUILD / "switch_modes.c"
    source.write_text(host.preamble + '#include "smc_controller.h"\n#include "yaw_smc_follow.h"\n'
                      + host.headers + extra_headers
                      + host.environment.replace("static uint8_t spin_flag;", "uint8_t spin_flag;")
                      + support + host.deadband + "\n" + functions
                      + host.cases[:host.cases.index("int main(void)")] + cases,
                      encoding="utf-8")
    exe = BUILD / "switch_modes.exe"
    subprocess.run([os.environ.get("CC", "gcc"), "-std=c99", "-Wall", "-Wextra", "-Werror",
                    "-Wno-unused-function", "-Wno-unused-variable", "-I" + str(ROOT / "USER/task"),
                    str(source), *[str(ROOT / "USER/task" / p) for p in (
                        "usb_jetson.c", "smc_controller.c", "yaw_smc_follow.c")],
                    "-lm", "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
