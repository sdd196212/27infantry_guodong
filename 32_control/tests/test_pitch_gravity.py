"""Real gravity LUT and gimbal torque producer, no STM32 transport required."""
from pathlib import Path
import os
import subprocess
import test_jetson_gimbal as host

ROOT=Path(__file__).resolve().parents[1]
BUILD=ROOT/"work/pitch-gravity-test"

def compile_and_run(source,name,extra=()):
    exe=BUILD/(name+".exe")
    subprocess.run([os.environ.get("CC","gcc"),"-std=c99","-Wall","-Wextra","-Werror",
                    "-Wno-unused-function","-Wno-unused-variable","-I"+str(ROOT/"USER/task"),
                    str(source),str(ROOT/"USER/task/pitch_gravity_ff.c"),*extra,"-lm","-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True,timeout=10)

INTEGRATION = r'''
static int failures;
#define CHECK(x,s) do {if(!(x)){printf("FAIL: %s (%d)\n",s,__LINE__);++failures;}}while(0)
#define NEAR(x,y) (fabsf((x)-(y)) < 0.00002f)
#if PITCH_TURN
#define MOTOR_SIGN (-1.0f)
#else
#define MOTOR_SIGN (1.0f)
#endif
int main(void) {
    gimbal_control_t c={0};
    gimbal_motor_t *p=&c.gimbal_pitch_motor;
    unsigned i;
    for(i=0;i<PITCH_GRAVITY_POINT_COUNT;++i) pitch_gravity_torque_table_nm[i]=0;
    pitch_gravity_enabled=1;pitch_gravity_gain=1;
    p->gimbal_motor_mode=GIMBAL_MOTOR_GYRO;
    p->absolute_angle=5.0f*0.017453292519943295f;
    p->relative_angle=-.12f; // Deliberately different from measured absolute pitch.
    p->absolute_angle_set=.3f;
    p->current_set=7500; // Existing conversion 4/30000 => 1 Nm.
    CHECK(NEAR(gimbal_pitch_torque_command(&c),MOTOR_SIGN),"zero shipping table preserves original closed-loop torque");
    pitch_gravity_torque_table_nm[18]=1; // 0deg, synthetic fixture only.
    pitch_gravity_torque_table_nm[19]=3; // 10deg.
    CHECK(NEAR(gimbal_pitch_torque_command(&c),3*MOTOR_SIGN),"PID torque + interpolated gravity torque applied once before motor direction mapping");
    CHECK(NEAR(pitch_gravity_debug.angle_deg,5) && NEAR(pitch_gravity_debug.pid_torque_nm,1) &&
          NEAR(pitch_gravity_debug.gravity_torque_nm,2) && NEAR(pitch_gravity_debug.motor_torque_nm,3*MOTOR_SIGN),
          "calibration diagnostics expose measured angle and actual torque contributions");
    CHECK(pitch_gravity_debug.active && !pitch_gravity_debug.saturated,"closed-loop gravity diagnostics active");
    CHECK(NEAR(p->current_set,7500),"gravity compensation does not change PID state or scaling");
    p->relative_angle=.35f;p->absolute_angle_set=-.2f;
    CHECK(NEAR(gimbal_pitch_torque_command(&c),3*MOTOR_SIGN),"gravity lookup ignores encoder-relative and target angles");
    p->gimbal_motor_mode=GIMBAL_MOTOR_ENCONDE;
    CHECK(NEAR(gimbal_pitch_torque_command(&c),3*MOTOR_SIGN),"encoder closed loop also receives gravity feedforward");
    pitch_gravity_enabled=0;
    CHECK(NEAR(gimbal_pitch_torque_command(&c),MOTOR_SIGN) && !pitch_gravity_debug.active,"disable switch removes only gravity torque");
    pitch_gravity_enabled=1;pitch_gravity_gain=.5f;
    CHECK(NEAR(gimbal_pitch_torque_command(&c),2*MOTOR_SIGN),"runtime gain scales gravity rather than PID output");
    pitch_gravity_gain=1;
    p->gimbal_motor_mode=GIMBAL_MOTOR_RAW;p->raw_cmd_current=2;
    CHECK(NEAR(gimbal_pitch_torque_command(&c),0) && !pitch_gravity_debug.active &&
          NEAR(pitch_gravity_debug.gravity_torque_nm,0),"RAW zero force never acquires gravity torque or stale diagnostics");
    c.gimbal_cali.step=GIMBAL_CALI_PITCH_MAX_STEP;p->raw_cmd_current=.8f;
    CHECK(NEAR(gimbal_pitch_torque_command(&c),.8f*MOTOR_SIGN) && !pitch_gravity_debug.active,"pitch maximum calibration keeps raw Nm without LUT");
    c.gimbal_cali.step=GIMBAL_CALI_PITCH_MIN_STEP;p->raw_cmd_current=-.8f;
    CHECK(NEAR(gimbal_pitch_torque_command(&c),-.8f*MOTOR_SIGN),"pitch minimum calibration keeps raw Nm without LUT");
    c.gimbal_cali.step=GIMBAL_CALI_YAW_MAX_STEP;
    CHECK(NEAR(gimbal_pitch_torque_command(&c),0),"yaw calibration leaves pitch force disabled");
    c.gimbal_cali.step=0;p->gimbal_motor_mode=GIMBAL_MOTOR_GYRO;
    p->current_set=30000;
    CHECK(NEAR(gimbal_pitch_torque_command(&c),4*MOTOR_SIGN) && pitch_gravity_debug.saturated,"sum of positive gravity and PID torque obeys existing total limit");
    pitch_gravity_torque_table_nm[18]=-1;pitch_gravity_torque_table_nm[19]=-3;p->current_set=-30000;
    CHECK(NEAR(gimbal_pitch_torque_command(&c),-4*MOTOR_SIGN) && pitch_gravity_debug.saturated,"negative combined torque obeys existing total limit");
    p->current_set=7500;
    CHECK(NEAR(gimbal_pitch_torque_command(&c),-MOTOR_SIGN),"signed gravity samples may oppose the PID correction");
    pitch_gravity_torque_table_nm[18]=NAN;
    CHECK(NEAR(gimbal_pitch_torque_command(&c),MOTOR_SIGN),"invalid gravity sample contributes zero without corrupting finite PID torque");
    p->current_set=NAN;
    CHECK(NEAR(gimbal_pitch_torque_command(&c),0),"nonfinite final command cannot reach motor transport");
    CHECK(NEAR(gimbal_pitch_torque_command(NULL),0) && !pitch_gravity_debug.active,"null input clears diagnostic output");
    printf("%s: gravity integration, PITCH_TURN=%d\n",failures?"FAILED":"PASS",PITCH_TURN);
    return failures?1:0;
}
'''

if __name__=="__main__":
    import re
    BUILD.mkdir(parents=True,exist_ok=True)
    compile_and_run(ROOT/"tests/test_pitch_gravity.c","lookup")
    functions="\n".join(host.function(host.task,name) for name in (
        "gimbal_pitch_cali_torque_step","gimbal_pitch_torque_command"))
    source=BUILD/"integration.c"
    for direction in (0,1):
        headers=re.sub(r"(#define PITCH_TURN) [^\n]+",r"\g<1> "+str(direction),host.headers)
        source.write_text(host.preamble+'#include <float.h>\n#include "pitch_gravity_ff.h"\n'+headers+functions+INTEGRATION,encoding="utf-8")
        compile_and_run(source,"integration-"+str(direction))
