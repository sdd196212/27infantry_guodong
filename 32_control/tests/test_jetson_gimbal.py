"""Host regression: compile real control function bodies, without STM32 drivers.

Run: python tests/test_jetson_gimbal.py
Hardware time/offline status and unused PID reset calls are stubbed. The real
receiver, mode selector, manual input and angle-limit functions are exercised.
"""
from pathlib import Path
import re
import subprocess
import os

ROOT = Path(__file__).resolve().parents[1]


def read(path):
    return (ROOT / path).read_text(encoding="utf-8-sig")


def function(source, name):
    match = re.search(r"^(?:static )?(?:void|bool_t|fp32) " + name +
                      r"\([^;]*?\)\s*\{", source, re.M)
    if not match:
        return ""
    start = match.start()
    pos = match.end()
    depth = 1
    while depth:
        depth += (source[pos] == "{") - (source[pos] == "}")
        pos += 1
    return source[start:pos] + "\n"


task = read("USER/task/gimbal_task.c")
behaviour = read("USER/task/gimbal_behaviour.c")
headers = "\n".join(re.sub(r'^#include.*$', '', read(p), flags=re.M) for p in (
    "USER/remote.h", "USER/algorithm/pid.h", "USER/task/gimbal_task.h",
    "USER/task/gimbal_behaviour.h", "USER/task/gimbal_yaw_debug.h"))
preamble = r'''
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "usb_jetson.h"
#define __packed
typedef float fp32;
typedef unsigned char bool_t;
typedef struct { uint16_t ecd; } motor_measure_t;
'''
environment = r'''
#define PI 3.14159265358979323846f
#define User_yaw 1
#define User_pitch 2
#define PITCH_LIMIT_DEADZONE 0.05f
#define DBUS_TOE 0
static uint32_t now = 100;
static int offline;
static uint8_t spin_flag;
static gimbal_behaviour_e gimbal_behaviour = GIMBAL_ZERO_FORCE;
static fp32 gimbal_control_dt_s = 0.001f;
gimbal_Aiming_Mode key_content;
volatile gimbal_yaw_debug_t gimbal_yaw_debug;
static struct { int tracking; float yaw_radion, pitch_radion; } USB_RxDataNode;
static uint32_t HAL_GetTick(void) { return now; }
static int toe_is_error(int id) { (void)id; return offline; }
static fp32 rad_format(fp32 x) { return remainderf(x, 2.0f * PI); }
static void gimbal_PID_clear(gimbal_PID_t *p) { memset(p, 0, sizeof(*p)); }
'''
pid_source = read("USER/algorithm/pid.c")
pid_macro = pid_source[pid_source.index("#define LimitMax"):].split("\n\n", 1)[0]
environment += pid_macro + "\n" + "\n".join(function(pid_source, n) for n in ("PID_init", "PID_calc", "PID_clear"))
deadband = behaviour[behaviour.index("#define rc_deadband_limit"):].split("\n\n", 1)[0]
functions = "\n".join(function(behaviour, n) for n in (
    "gimbal_behavour_set", "gimbal_behaviour_mode_set",
    "gimbal_absolute_angle_control", "gimbal_relative_angle_control"))
functions += r'''
void gimbal_behaviour_control_set(fp32 *yaw, fp32 *pitch, gimbal_control_t *c) {
    *yaw = *pitch = 0;
    if (c->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_GYRO)
        gimbal_absolute_angle_control(yaw, pitch, c);
    else if (c->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
        gimbal_relative_angle_control(yaw, pitch, c);
}
'''
functions += "\n".join(function(task, n) for n in (
    "gimbal_angle_increment_limit", "gimbal_yaw_target_update",
    "gimbal_absolute_angle_limit", "gimbal_relative_angle_limit",
    "gimbal_yaw_sine_test_control", "gimbal_jetson_control", "gimbal_set_control"))
cases = r'''
static int failures;
#define CHECK(condition, description) do { if (!(condition)) { \
    printf("FAIL: %s (line %d)\n", description, __LINE__); ++failures; } } while (0)
#define NEAR(a,b) (fabsf((a)-(b)) < 0.00001f)
static void frame(float yaw, float pitch, uint8_t tracking) {
    uint8_t data[14] = {0xa5, tracking, 0,0,0,0,0,0,0,0,0x0d,0x0a,0,0};
    uint16_t crc = 0xffff;
    memcpy(data+2, &yaw, 4); memcpy(data+6, &pitch, 4);
    for (int i=0; i<12; ++i) {
        crc ^= data[i];
        for (int b=0; b<8; ++b) crc = (crc & 1) ? (crc>>1)^0xa001 : crc>>1;
    }
    crc ^= 0xffff; data[12] = crc>>8; data[13] = crc;
    usb_jetson_receive(data, sizeof(data), now);
}
int main(void) {
    RC_ctrl_t rc = {0}; gimbal_control_t c = {0};
    c.gimbal_rc_ctrl = &rc;
    c.gimbal_pitch_motor.max_relative_angle = 0.4f;
    c.gimbal_pitch_motor.min_relative_angle = -0.2f;
    c.gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
    c.gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
    rc.rc.s[0] = RC_SW_MID; rc.rc.s[1] = RC_SW_MID;
    usb_jetson_init();
    frame(1.2f, 0.1f, 1); gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 1.2f), "positive yaw error corrects the current yaw positively");
    CHECK(NEAR(c.gimbal_pitch_motor.absolute_angle_set, -0.1f), "Jetson pitch is negated and remains in radians");
    rc.rc.ch[0] = 400; rc.rc.ch[1] = 400;
    gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 1.2f), "manual input cannot overwrite a tracked target");
    frame(0, 0, 1); gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 0) && NEAR(c.gimbal_pitch_motor.absolute_angle_set, 0), "zero errors produce no correction");
    frame(-0.6f, -0.1f, 1); gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, -0.6f) && NEAR(c.gimbal_pitch_motor.absolute_angle_set, 0.1f), "negative host yaw stays negative while pitch is negated");
    frame(1.0f, 1.0f, 1); gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_pitch_motor.absolute_angle_set, -0.15f), "positive host pitch clamps at the lower limit after negation");
    frame(-1.0f, -1.0f, 1); gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_pitch_motor.absolute_angle_set, 0.35f), "negative host pitch clamps at the upper limit after negation");
    c.gimbal_yaw_motor.absolute_angle = 0.8f;
    c.gimbal_pitch_motor.absolute_angle = 0.1f;
    c.gimbal_pitch_motor.relative_angle = 0.1f;
    frame(0.2f, 0.05f, 1); gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 1.0f) && NEAR(c.gimbal_pitch_motor.absolute_angle_set, 0.05f), "relative errors correct nonzero current angles");
    c.gimbal_yaw_motor.absolute_angle = 0.9f;
    c.gimbal_pitch_motor.absolute_angle = 0.08f;
    c.gimbal_pitch_motor.relative_angle = 0.08f;
    for (int i=0; i<20; ++i) gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 1.0f) && NEAR(c.gimbal_pitch_motor.absolute_angle_set, 0.05f), "same frame holds target despite changing feedback");
    frame(0.2f, 0.05f, 1); gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 1.1f) && NEAR(c.gimbal_pitch_motor.absolute_angle_set, 0.03f), "new frame at same millisecond uses updated feedback");
    frame(0, 0, 1); gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 0.9f) && NEAR(c.gimbal_pitch_motor.absolute_angle_set, 0.08f), "zero error holds current attitude instead of aiming at absolute zero");
    c.gimbal_yaw_motor.absolute_angle = 3.0f;
    frame(0.3f, 0, 1); gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, -2.9831853f), "relative yaw correction wraps at pi");
    c.gimbal_yaw_motor.absolute_angle = 0;
    c.gimbal_pitch_motor.absolute_angle = 0;
    c.gimbal_pitch_motor.relative_angle = 0;
    frame(10.0f, 0, 1); gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 2.0f), "vision PID bounds yaw correction");
    frame(1.2f, 0.1f, 0); c.gimbal_yaw_motor.absolute_angle_set = 0; gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, -0.002f), "tracking false falls back to manual");
    frame(1.2f, 0.1f, 1); now += 149; gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 1.2f), "149 ms old target is valid");
    now += 1; c.gimbal_yaw_motor.absolute_angle_set = 0; gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, -0.002f), "150 ms timeout works without USB task polling");
    frame(1.2f, 0.1f, 1); usb_jetson_reset_stream(); c.gimbal_yaw_motor.absolute_angle_set=0; gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, -0.002f), "USB reset invalidates target");
    frame(1.2f, 0.1f, 1); rc.rc.s[1]=RC_SW_UP; c.gimbal_yaw_motor.absolute_angle_set=0; gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, -0.002f), "left switch up disables aiming");
    rc.rc.s[1]=RC_SW_DOWN; c.gimbal_yaw_motor.absolute_angle_set=0; gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, -0.002f), "left switch down disables aiming");
    rc.rc.s[1]=RC_SW_MID; offline=1; c.gimbal_yaw_motor.absolute_angle_set=0; gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, -0.002f), "offline remote cannot activate aiming");
    offline=0; rc.rc.s[0]=RC_SW_DOWN; c.gimbal_yaw_motor.absolute_angle_set=0; gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, -0.002f), "right switch down vetoes aiming");
    rc.rc.s[0]=RC_SW_UP; c.gimbal_yaw_motor.gimbal_motor_mode=GIMBAL_MOTOR_ENCONDE;
    c.gimbal_pitch_motor.gimbal_motor_mode=GIMBAL_MOTOR_ENCONDE;
    c.gimbal_yaw_motor.absolute_angle_set=0; gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 0), "initialization encoder mode is not overwritten");
    c.gimbal_yaw_motor.gimbal_motor_mode=GIMBAL_MOTOR_RAW;
    c.gimbal_pitch_motor.gimbal_motor_mode=GIMBAL_MOTOR_RAW;
    gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 0), "RAW calibration/stop is not overwritten");
    now=0xfffffff0U; frame(0.7f, 0.1f, 1); now=0x20U;
    c.gimbal_yaw_motor.gimbal_motor_mode=GIMBAL_MOTOR_GYRO;
    c.gimbal_pitch_motor.gimbal_motor_mode=GIMBAL_MOTOR_GYRO;
    gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 0.7f), "tick wraparound preserves fresh target");
    rc.rc.s[0]=RC_SW_DOWN; gimbal_behaviour_mode_set(&c);
    CHECK(c.gimbal_yaw_motor.gimbal_motor_mode==GIMBAL_MOTOR_RAW, "right down stops gimbal");
    rc.rc.s[0]=RC_SW_UP; gimbal_behaviour_mode_set(&c);
    CHECK(c.gimbal_yaw_motor.gimbal_motor_mode==GIMBAL_MOTOR_ENCONDE, "startup still initializes");
    for (int i=0;i<6100;++i) gimbal_behaviour_mode_set(&c);
    CHECK(c.gimbal_yaw_motor.gimbal_motor_mode==GIMBAL_MOTOR_GYRO && c.gimbal_pitch_motor.gimbal_motor_mode==GIMBAL_MOTOR_GYRO, "left mid selects absolute mode even with right up");
    rc.rc.s[1]=RC_SW_UP; gimbal_behaviour_mode_set(&c);
    CHECK(c.gimbal_yaw_motor.gimbal_motor_mode==GIMBAL_MOTOR_ENCONDE, "leaving aiming restores right-up encoder mode");
    rc.rc.s[1]=RC_SW_MID; c.gimbal_cali.step=GIMBAL_CALI_START_STEP; gimbal_behaviour_mode_set(&c);
    CHECK(c.gimbal_yaw_motor.gimbal_motor_mode==GIMBAL_MOTOR_RAW, "calibration has priority");
    printf("%s: Jetson gimbal regression\n", failures ? "FAILED" : "PASS");
    return failures ? 1 : 0;
}
'''
pid_cases = cases[:cases.index("int main(void)")] + r'''
int main(void) {
    RC_ctrl_t rc = {0}; gimbal_control_t c = {0};
    c.gimbal_rc_ctrl = &rc;
    c.gimbal_pitch_motor.max_relative_angle = 0.4f;
    c.gimbal_pitch_motor.min_relative_angle = -0.2f;
    c.gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
    c.gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
    rc.rc.s[0] = RC_SW_MID; rc.rc.s[1] = RC_SW_MID;
    usb_jetson_init();
    // Test gains Kp=.5, Ki=.1, Kd=.2. Hand-calculated per-frame outputs.
    frame(0.1f, -0.1f, 1); gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 0.08f) && NEAR(c.gimbal_pitch_motor.absolute_angle_set, 0.08f), "both axes run independent P/I/D calculations");
    for (int i=0; i<20; ++i) gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 0.08f), "one frame cannot repeatedly integrate");
    frame(0.2f, 0, 1); gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 0.15f) && NEAR(c.gimbal_pitch_motor.absolute_angle_set, -0.01f), "next frame updates integral and derivative once per axis");
    now += 150; gimbal_set_control(&c);
    frame(0.1f, -0.1f, 1); gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 0.08f), "timeout clears PID history before reacquisition");
    frame(0.2f, 0, 1); gimbal_set_control(&c);
    rc.rc.s[1] = RC_SW_UP; gimbal_set_control(&c);
    rc.rc.s[1] = RC_SW_MID; frame(0.1f, 0, 1); gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 0.08f), "switch exit clears PID history");
    frame(0.2f, 0, 1); gimbal_set_control(&c);
    frame(0, 0, 0); gimbal_set_control(&c);
    frame(0.1f, 0, 1); gimbal_set_control(&c);
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 0.08f), "tracking loss clears PID history");
    for (int i=0; i<50; ++i) { frame(1.0f, 0, 1); gimbal_set_control(&c); }
    CHECK(NEAR(c.gimbal_yaw_motor.absolute_angle_set, 0.7f), "vision integral is bounded at 0.2 rad");
    printf("%s: vision PID state regression\n", failures ? "FAILED" : "PASS");
    return failures ? 1 : 0;
}
'''

if __name__ == "__main__":
    temp = ROOT / "work" / "jetson-gimbal-test"
    temp.mkdir(parents=True, exist_ok=True)
    source = Path(temp) / "test.c"
    exe = Path(temp) / "test.exe"
    for label, test_headers, test_cases in (
        ("default", headers, cases),
        ("pid-state", re.sub(r"(#define AUTO_AIM_(?:YAW|PITCH)_PID_K)([PID]) [^\n]+",
                             lambda m: m[1] + m[2] + " " + {"P": "0.5f", "I": "0.1f", "D": "0.2f"}[m[2]], headers), pid_cases),
    ):
        source.write_text(preamble + test_headers + environment + deadband + "\n" + functions + test_cases, encoding="utf-8")
        subprocess.run([os.environ.get("CC", "gcc"), "-std=c99", "-O0", "-I" + str(ROOT / "USER/task"),
                        str(source), str(ROOT / "USER/task/usb_jetson.c"), "-lm", "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
