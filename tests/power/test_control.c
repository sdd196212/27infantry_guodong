#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "chassis_power_control.h"
#include "referee.h"
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x); exit(1); } } while (0)
#define NEAR(a,b) CHECK(fabsf((a)-(b))<0.02f)
static referee_telemetry_t telemetry;
static uint8_t offline;
void referee_get_telemetry(referee_telemetry_t *out) { *out=telemetry; }
bool_t toe_is_error(uint8_t toe) { return toe==offline; }
static motor_measure_t feedback[4];
static chassis_move_t chassis;
static void setup(void)
{
    unsigned i;
    memset(&telemetry,0,sizeof(telemetry));
    memset(&chassis,0,sizeof(chassis));
    offline=255;
    telemetry.status_valid=telemetry.heat_valid=1;
    telemetry.chassis_power_limit_w=80;
    telemetry.buffer_energy_j=50;
    for(i=0;i<4;i++) {
        feedback[i].speed_rpm=3000;
        chassis.motor_chassis[i].chassis_motor_measure=&feedback[i];
        chassis.motor_chassis[i].speed_set=6000*CHASSIS_MOTOR_RPM_TO_VECTOR_SEN;
        chassis.motor_speed_pid[i].out=12000;
        chassis.motor_speed_pid[i].max_out=15000;
        chassis.motor_speed_pid[i].Iout=123;
    }
}
int main(void)
{
    unsigned i;
    float ui_power;
    chassis_power_control_init(); setup();
    CHECK(!chassis_power_get_estimate(0, &ui_power));
    telemetry.now_ms=1000;
    chassis_power_control(&chassis);
    CHECK(chassis_power_get_estimate(1000, &ui_power));
    NEAR(ui_power,chassis_power_debug.power_after_w);
    CHECK(chassis_power_get_estimate(1100, &ui_power));
    CHECK(!chassis_power_get_estimate(1101, &ui_power));
    CHECK(!chassis_power_get_estimate(1000, NULL));
    chassis_power_invalidate_estimate();
    CHECK(!chassis_power_get_estimate(1000, &ui_power));
    NEAR(chassis_power_debug.budget_w,72);
    /* 输出轴 omega=3000*2*pi/60*(187/3591)，单位换算不能漏掉减速比。 */
    NEAR(chassis_power_debug.omega_rad_s[0],16.359f);
    NEAR(chassis_power_debug.target_rad_s[0],32.719f);
    CHECK(chassis_power_debug.power_after_w<=72.02f);
    for(i=0;i<4;i++) {
        CHECK(chassis.motor_speed_pid[i].out>=0 && chassis.motor_speed_pid[i].out<12000);
        CHECK(chassis.motor_speed_pid[i].Iout==123);
    }
    setup(); telemetry.buffer_energy_j=40; chassis_power_control(&chassis);
    NEAR(chassis_power_debug.budget_w,57.6f);
    setup(); telemetry.buffer_energy_j=60; chassis_power_control(&chassis);
    NEAR(chassis_power_debug.budget_w,72);
    setup(); telemetry.chassis_power_limit_w=120; telemetry.buffer_energy_j=0; chassis_power_control(&chassis);
    NEAR(chassis_power_debug.budget_w,86.4f);
    for(i=0;i<4;i++) CHECK(chassis.motor_speed_pid[i].out>0);
    setup(); telemetry.heat_valid=0; chassis_power_control(&chassis);
    NEAR(chassis_power_debug.budget_w,35);
    CHECK(chassis_power_debug.flags&CHASSIS_POWER_BUFFER_STALE);
    setup(); telemetry.status_valid=0; chassis_power_control(&chassis);
    NEAR(chassis_power_debug.budget_w,35);
    CHECK(chassis_power_debug.flags&CHASSIS_POWER_REFEREE_STALE);
    setup(); telemetry.chassis_power_limit_w=20; chassis_power_control(&chassis);
    NEAR(chassis_power_debug.budget_w,18);
    setup(); telemetry.chassis_power_limit_w=20; telemetry.buffer_energy_j=0; chassis_power_control(&chassis);
    NEAR(chassis_power_debug.budget_w,14.4f);
    telemetry.status_valid=0; chassis_power_control(&chassis);
    NEAR(chassis_power_debug.budget_w,18);
    setup(); telemetry.chassis_power_limit_w=0; chassis_power_control(&chassis);
    NEAR(chassis_power_debug.budget_w,0);
    for(i=0;i<4;i++) CHECK(chassis.motor_speed_pid[i].out==0);
    setup(); offline=CHASSIS_MOTOR2_TOE; chassis_power_control(&chassis);
    CHECK(chassis_power_debug.flags&CHASSIS_POWER_MOTOR_OFFLINE);
    CHECK(!chassis_power_get_estimate(0, &ui_power));
    for(i=0;i<4;i++) CHECK(chassis.motor_speed_pid[i].out==0);
    setup(); chassis.motor_chassis[2].chassis_motor_measure=NULL; chassis_power_control(&chassis);
    CHECK(chassis_power_debug.flags&CHASSIS_POWER_INVALID);
    CHECK(!chassis_power_get_estimate(0, &ui_power));
    for(i=0;i<4;i++) CHECK(chassis.motor_speed_pid[i].out==0);
    setup(); chassis.motor_speed_pid[2].out=NAN; chassis_power_control(&chassis);
    CHECK(chassis_power_debug.flags&CHASSIS_POWER_INVALID);
    for(i=0;i<4;i++) CHECK(chassis.motor_speed_pid[i].out==0);
    chassis_power_control(NULL);
    CHECK(chassis_power_debug.flags&CHASSIS_POWER_INVALID);
    CHECK(!chassis_power_get_estimate(0, &ui_power));
    setup(); telemetry.now_ms=UINT32_MAX-49U; chassis_power_control(&chassis);
    CHECK(chassis_power_get_estimate(50, &ui_power));
    CHECK(!chassis_power_get_estimate(51, &ui_power));
    puts("Power adapter: shaft units, buffer budget, stale/zero limits, motor loss, finite current and PID state PASS");
    return 0;
}
