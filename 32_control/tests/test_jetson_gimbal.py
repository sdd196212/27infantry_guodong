"""Host regression: compile real control function bodies, without STM32 drivers.

Run: python tests/test_jetson_gimbal.py
Hardware clock/offline inputs and behaviour dispatch are stubbed. The real
receiver, mode selectors, PID math, wrap, limits and controller calls run.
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
#include "smc_controller.h"
#include "yaw_smc_follow.h"
#define __packed
typedef float fp32;
typedef unsigned char bool_t;
typedef struct { uint16_t ecd; } motor_measure_t;
'''
environment = r'''
#define PI 3.14159265358979323846f
#define User_yaw 1
#define User_pitch 2
#define PITCH_LIMIT_DEADZONE 0.001f
#define YAW_GIMBAL_MOTOR_TOE 1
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
#define rad_format(x) loop_fp32_constrain((x), -PI, PI)


'''
pid_source = read("USER/algorithm/pid.c")
pid_macro = pid_source[pid_source.index("#define LimitMax"):].split("\n\n", 1)[0]
environment += pid_macro + "\n" + "\n".join(function(pid_source, n) for n in ("PID_init", "PID_calc", "PID_clear"))
deadband = behaviour[behaviour.index("#define rc_deadband_limit"):].split("\n\n", 1)[0]
environment = environment.replace("#define rad_format(x)", function(read("USER/algorithm/user_lib.c"), "loop_fp32_constrain") + "\n#define rad_format(x)")
environment += "\n" + function(read("USER/algorithm/user_lib.c"), "abs_limit")
functions = "\n".join(function(task, n) for n in ("gimbal_PID_init", "gimbal_PID_clear", "gimbal_PID_calc"))
functions += "\n".join(function(behaviour, n) for n in (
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
    "gimbal_auto_aim_target_update", "gimbal_auto_aim_feedforward_update", "gimbal_yaw_smc_follow_control",
    "gimbal_jetson_control", "gimbal_set_control",
    "gimbal_motor_absolute_angle_control", "gimbal_yaw_smc_angle_control"))
cases = r'''
static int failures;
#define CHECK(x,s) do { if(!(x)) { printf("FAIL: %s (%d)\n",s,__LINE__); ++failures; } } while(0)
#define NEAR(a,b) (fabsf((a)-(b)) < 0.00001f)
static void frame_rate(float yaw,float pitch,float yv,float pv,uint8_t tracking) {
    uint8_t data[22]={0xa5,tracking}; uint16_t crc=0xffff;
    memcpy(data+2,&yaw,4); memcpy(data+6,&yv,4);
    memcpy(data+10,&pitch,4); memcpy(data+14,&pv,4);
    data[18]=0x0d; data[19]=0x0a;
    for(int i=0;i<20;++i) { crc^=data[i]; for(int b=0;b<8;++b) crc=(crc&1)?(crc>>1)^0xa001:crc>>1; }
    crc^=0xffff; data[20]=crc>>8; data[21]=crc;
    usb_jetson_receive(data,sizeof data,now);
}
static void frame(float yaw,float pitch,uint8_t tracking) { frame_rate(yaw,pitch,0,0,tracking); }
int main(void) {
    RC_ctrl_t rc={0}; gimbal_control_t c={0};
    gimbal_motor_t *y=&c.gimbal_yaw_motor,*p=&c.gimbal_pitch_motor;
    c.gimbal_rc_ctrl=&rc; rc.rc.s[0]=RC_SW_UP; rc.rc.s[1]=RC_SW_MID;
    y->gimbal_motor_mode=p->gimbal_motor_mode=GIMBAL_MOTOR_GYRO;
    p->max_relative_angle=.4f; p->min_relative_angle=-.2f;
    smc_controller_init(&yaw_smc_controller);
    yaw_smc_follow_init(&yaw_smc_follow,1.5f,.2f,YAW_SMC_FOLLOW_WAVEFORM_SQUARE);
    gimbal_PID_init(&p->gimbal_motor_absolute_angle_pid,10,0,1,0,0);
    const fp32 gains[]={1,0,0}; PID_init(&p->gimbal_motor_gyro_pid,PID_POSITION,gains,30000,0);
    usb_jetson_init();
    y->absolute_angle=y->absolute_angle_set=.8f;
    p->absolute_angle=p->absolute_angle_set=p->relative_angle=.1f;
    frame(0,0,1); gimbal_set_control(&c);
    CHECK(NEAR(y->absolute_angle_set,.8f) && NEAR(p->absolute_angle_set,.1f),"zero visual errors at nonzero IMU attitude must hold both axes");
    frame(.1f,.1f,1); gimbal_set_control(&c);
    CHECK(NEAR(y->absolute_angle_set,.79997f) && NEAR(p->absolute_angle_set,.09999f),"positive wire errors produce negative controller corrections with acceleration limits");
    for(int i=0;i<1000;++i) gimbal_set_control(&c);
    CHECK(fabsf(y->absolute_angle_set-.7f)<.01f && fabsf(p->absolute_angle_set)<.01f,"one relative-error frame sets one measured-angle correction without repeated integration");
    frame(0,0,0); gimbal_set_control(&c);
    y->absolute_angle=y->absolute_angle_set=.8f;
    p->absolute_angle=p->relative_angle=p->absolute_angle_set=.1f;
    frame(-.1f,-.05f,1); gimbal_set_control(&c);
    for(int i=0;i<1000;++i) gimbal_set_control(&c);
    CHECK(fabsf(y->absolute_angle_set-.9f)<.001f && fabsf(p->absolute_angle_set-.15f)<.001f,"negative wire errors produce positive corrections on both axes");
    frame(.9f,.2f,0); gimbal_set_control(&c);
    y->absolute_angle=y->absolute_angle_set=0;
    p->absolute_angle=p->absolute_angle_set=p->relative_angle=0;
    frame_rate(0,0,.8f,.3f,1); gimbal_set_control(&c);
    CHECK(NEAR(usb_jetson_rx.yaw_vel,.8f) && NEAR(usb_jetson_rx.pitch_vel,.3f),"coordinate conversion preserves raw received velocity values");
    gimbal_motor_absolute_angle_control(p);
    CHECK(NEAR(p->motor_gyro_set,-.01f),"pitch velocity feedforward ramps at 10 rad/s2 before speed PID");
    CHECK(NEAR(p->current_set,-.01f),"real speed PID receives pitch feedforward");
    gimbal_yaw_smc_angle_control(y);
    CHECK(fabsf(yaw_smc_controller.dref+1.7188734f)<.001f,"SMC receives explicit limited yaw velocity in degrees per second");
    CHECK(y->current_set<0,"SMC acts on velocity error even at zero angle error");
    for(int i=0;i<40;++i) { gimbal_set_control(&c); gimbal_motor_absolute_angle_control(p); }
    CHECK(NEAR(p->motor_gyro_set,-.3f),"pitch feedforward reaches received rad/s value between frames");
    // The total speed target is bounded even when angle feedback adds to FF.
    p->gimbal_motor_absolute_angle_pid.kp=10000;
    p->absolute_angle_set=-.2f; gimbal_motor_absolute_angle_control(p);
    CHECK(NEAR(p->motor_gyro_set,-10),"sum of position correction and feedforward respects speed bound");
    p->gimbal_motor_absolute_angle_pid.kp=1;
    frame_rate(0,0,100,-100,1);
    for(int i=0;i<140;++i) gimbal_set_control(&c);
    p->absolute_angle_set=0; gimbal_motor_absolute_angle_control(p);
    CHECK(NEAR(p->motor_gyro_set,1),"oversized pitch FF is limited to 1 rad/s");
    gimbal_yaw_smc_angle_control(y);
    CHECK(fabsf(yaw_smc_controller.dref+171.88734f)<.01f,"oversized yaw FF is limited to 3 rad/s");
    // Lost tracking clears FF immediately; it must not ramp down in manual.
    frame(0,0,0); gimbal_set_control(&c);
    p->absolute_angle_set=p->absolute_angle; gimbal_motor_absolute_angle_control(p);
    CHECK(NEAR(p->motor_gyro_set,0),"tracking loss clears feedforward immediately");
    frame_rate(0,0,1,.5f,1); gimbal_set_control(&c);
    now+=150; gimbal_set_control(&c); p->absolute_angle_set=p->absolute_angle;
    gimbal_motor_absolute_angle_control(p); CHECK(NEAR(p->motor_gyro_set,0),"150ms stale frame clears feedforward without USB polling");
    frame_rate(0,0,1,.5f,1); gimbal_set_control(&c); usb_jetson_reset_stream();
    gimbal_set_control(&c); p->absolute_angle_set=p->absolute_angle; gimbal_motor_absolute_angle_control(p);
    CHECK(NEAR(p->motor_gyro_set,0),"stream reset clears feedforward");
    frame_rate(0,0,1,.5f,1); gimbal_set_control(&c); rc.rc.s[0]=RC_SW_MID;
    gimbal_set_control(&c); p->absolute_angle_set=p->absolute_angle; gimbal_motor_absolute_angle_control(p);
    CHECK(NEAR(p->motor_gyro_set,0),"switch exit clears feedforward"); rc.rc.s[0]=RC_SW_UP;
    frame_rate(0,0,1,.5f,1); offline=1; CHECK(!gimbal_jetson_control(&c),"remote offline cannot activate vision"); offline=0;
    y->gimbal_motor_mode=GIMBAL_MOTOR_RAW; CHECK(!gimbal_jetson_control(&c),"RAW/calibration has priority");
    y->gimbal_motor_mode=GIMBAL_MOTOR_ENCONDE; CHECK(!gimbal_jetson_control(&c),"encoder/init has priority"); y->gimbal_motor_mode=GIMBAL_MOTOR_GYRO;
    frame(0,0,0); gimbal_set_control(&c);
    y->absolute_angle=y->absolute_angle_set=0;
    p->absolute_angle=p->relative_angle=p->absolute_angle_set=0;
    frame_rate(0,0,1,.5f,1); gimbal_set_control(&c);
    gimbal_PID_init(&y->gimbal_motor_absolute_angle_pid,10,0,1,0,0);
    PID_init(&y->gimbal_motor_gyro_pid,PID_POSITION,gains,30000,0);
    gimbal_motor_absolute_angle_control(y);
    CHECK(NEAR(y->motor_gyro_set,-.03f),"optional yaw PID consumes the same limited velocity feedforward");
    frame(0,0,0); gimbal_set_control(&c);
    y->absolute_angle=0; y->absolute_angle_set=2.0f;
    frame_rate(2.5f,0,1,0,1); gimbal_set_control(&c);
    for(int i=0;i<1000;++i) gimbal_set_control(&c);
    gimbal_yaw_smc_angle_control(y);
    CHECK(NEAR(yaw_smc_controller.dref,0),"yaw lead limit suppresses outward reference velocity");
    // Positive pitch is nose-up and outward FF is inhibited at either mechanical limit.
    p->absolute_angle=p->relative_angle=p->absolute_angle_set=.399f;
    frame_rate(0,-.5f,0,-.5f,1); gimbal_set_control(&c); gimbal_motor_absolute_angle_control(p);
    CHECK(p->absolute_angle_set<=.399001f && NEAR(p->motor_gyro_set,0),"upper mechanical limit blocks outward pitch FF");
    frame(0,0,0); gimbal_set_control(&c);
    p->absolute_angle=p->relative_angle=p->absolute_angle_set=-.199f;
    frame_rate(0,.5f,0,.5f,1); gimbal_set_control(&c); gimbal_motor_absolute_angle_control(p);
    CHECK(p->absolute_angle_set>=-.199001f && NEAR(p->motor_gyro_set,0),"lower mechanical limit blocks outward pitch FF");
    frame(0,0,0); gimbal_set_control(&c);
    y->absolute_angle=y->absolute_angle_set=3.13f; p->absolute_angle=p->relative_angle=p->absolute_angle_set=0;
    frame(-.03f,0,1); gimbal_set_control(&c);
    CHECK(y->absolute_angle_set>3.13f,"relative yaw correction crosses wrap by shortest path");
    now=0xfffffff0U; frame(3.13f,0,1); now=0x20U;
    CHECK(gimbal_jetson_control(&c),"fresh frame remains valid across tick wrap");
    frame(0,0,0); gimbal_set_control(&c);
    y->absolute_angle=y->absolute_angle_set=0;
    p->absolute_angle=p->relative_angle=p->absolute_angle_set=0;
    frame(3.0e38f,0,1); gimbal_set_control(&c);
    CHECK(isfinite(y->absolute_angle_set),"out-of-range yaw cannot block control");
    // Regression for the reported ~45 degree offset: zero error must never
    // drive an arbitrary IMU heading toward zero, even with repeated packets.
    frame(0,0,0); gimbal_set_control(&c);
    y->absolute_angle=y->absolute_angle_set=-.78539816f;
    p->absolute_angle=p->relative_angle=p->absolute_angle_set=.12f;
    for(int i=0;i<100;++i) { frame(0,0,1); gimbal_set_control(&c); }
    CHECK(NEAR(y->absolute_angle_set,-.78539816f) && NEAR(p->absolute_angle_set,.12f),"zero error preserves a 45-degree IMU offset across new frames");
    frame(.1f,.05f,1); gimbal_set_control(&c);
    for(int i=0;i<1000;++i) gimbal_set_control(&c);
    CHECK(fabsf(y->absolute_angle_set+.88539816f)<.001f && fabsf(p->absolute_angle_set-.07f)<.001f,"one error frame is added to captured feedback once");
    y->absolute_angle=-.5f; p->absolute_angle=p->relative_angle=.15f;
    frame(.1f,.05f,1); gimbal_set_control(&c);
    for(int i=0;i<1000;++i) gimbal_set_control(&c);
    CHECK(fabsf(y->absolute_angle_set+.6f)<.001f && fabsf(p->absolute_angle_set-.1f)<.001f,"new frame rebases error on new feedback instead of stale target");
    // Planner remains bounded through reversal and stationary-target braking.
    { fp32 target=0, rate=0, previous_rate=0;
      for(int tick=0;tick<2000;++tick) {
        fp32 requested=tick<500?.4f:-.2f;
        target=gimbal_auto_aim_target_update(target,requested,&rate,3,30,.001f,User_yaw);
        CHECK(fabsf(rate)<=3.00001f && fabsf(rate-previous_rate)<=.03001f,"target trajectory bounds velocity and acceleration during reversal");
        previous_rate=rate;
      }
      CHECK(fabsf(target+.2f)<.001f,"target trajectory brakes and settles at final angle");
    }
    printf("%s: relative visual error and feedforward integration\n",failures?"FAILED":"PASS");
    return failures?1:0;
}
'''

support = r'''
static smc_controller_t yaw_smc_controller;
static yaw_smc_follow_t yaw_smc_follow;
'''

disabled_cases = cases[:cases.index("int main(void)")] + r'''
int main(void) {
    RC_ctrl_t rc={0}; gimbal_control_t c={0};
    c.gimbal_rc_ctrl=&rc; rc.rc.s[0]=RC_SW_UP;
    c.gimbal_yaw_motor.gimbal_motor_mode=c.gimbal_pitch_motor.gimbal_motor_mode=GIMBAL_MOTOR_GYRO;
    c.gimbal_pitch_motor.max_relative_angle=.4f; c.gimbal_pitch_motor.min_relative_angle=-.2f;
    const fp32 gains[]={1,0,0};
    smc_controller_init(&yaw_smc_controller); usb_jetson_init();
    gimbal_PID_init(&c.gimbal_pitch_motor.gimbal_motor_absolute_angle_pid,10,0,1,0,0);
    PID_init(&c.gimbal_pitch_motor.gimbal_motor_gyro_pid,PID_POSITION,gains,30000,0);
    frame_rate(0,0,1,1,1);
    for(int i=0;i<100;++i) gimbal_set_control(&c);
    gimbal_motor_absolute_angle_control(&c.gimbal_pitch_motor);
    gimbal_yaw_smc_angle_control(&c.gimbal_yaw_motor);
    CHECK(NEAR(c.gimbal_pitch_motor.motor_gyro_set,0) && NEAR(yaw_smc_controller.dref,0),"gain0 disables both velocity feedforwards");
    frame(.1f,.1f,1); gimbal_set_control(&c);
    CHECK(c.gimbal_yaw_motor.absolute_angle_set<0 && c.gimbal_pitch_motor.absolute_angle_set<0,"gain0 preserves relative-error angle control");
    printf("%s: disabled velocity feedforward\n",failures?"FAILED":"PASS");
    return failures?1:0;
}
'''

if __name__ == "__main__":
    temp=ROOT/"work/jetson-gimbal-test"
    temp.mkdir(parents=True,exist_ok=True)
    source=temp/"test.c"; exe=temp/"test.exe"
    for label,test_cases,defines in (("enabled",cases,()),("disabled",disabled_cases,("-DAUTO_AIM_YAW_FF_GAIN=0.0f","-DAUTO_AIM_PITCH_FF_GAIN=0.0f"))):
        source.write_text(preamble+headers+environment+support+deadband+"\n"+functions+test_cases,encoding="utf-8")
        subprocess.run([os.environ.get("CC","gcc"),"-std=c99","-Wall","-Wextra","-Werror",
                        "-Wno-unused-function","-Wno-unused-variable",*defines,"-I"+str(ROOT/"USER/task"),str(source),
                        *[str(ROOT/"USER/task"/p) for p in ("usb_jetson.c","smc_controller.c","yaw_smc_follow.c")],
                        "-lm","-o",str(exe)],check=True)
        subprocess.run([str(exe)],check=True,timeout=10)
