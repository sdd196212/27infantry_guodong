#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "chassis_power_model.h"
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x); exit(1); } } while (0)
#define NEAR(a,b,t) CHECK(fabsf((a)-(b)) <= (t))

/* 独立用 double 核算模型，不调用生产预测函数产生预期值。 */
static double power(const chassis_power_model_config_t *c, double current, double omega)
{
    double torque=current*c->torque_per_can;
    double p=torque*omega+c->k1*fabs(omega)+c->k2*torque*torque+c->k3/4;
    return p>0 ? p : 0;
}
static uint32_t seed=12345;
static float random_float(float lo,float hi)
{
    seed=seed*1664525u+1013904223u;
    return lo+(hi-lo)*(float)(seed>>8)/16777215.0f;
}
int main(void)
{
    chassis_power_model_config_t c={0.001f,0.2f,1.0f,4.0f,15.0f,20.0f};
    chassis_power_motor_t m[4];
    chassis_power_model_result_t r;
    unsigned i,j;
    for(i=0;i<4;i++) m[i]=(chassis_power_motor_t){1000,10,20,2000};
    chassis_power_model_limit(&c,m,100,&r);
    NEAR(r.power_before_w,56,0.001f);
    for(i=0;i<4;i++) NEAR(r.current[i],1000,0.001f);
    chassis_power_model_limit(&c,m,32,&r);
    /* 每轮 8W：tau^2+10*tau+3=8 -> tau=0.477225575Nm。 */
    for(i=0;i<4;i++) NEAR(r.current[i],477.225575f,0.1f);
    NEAR(r.power_after_w,32,0.005f);
    CHECK(r.flags&CHASSIS_POWER_LIMITED);

    /* 原参考实现的 sumError=0 分支也必须产生有限且正确的限流。 */
    for(i=0;i<4;i++) m[i].target_rad_s=10;
    chassis_power_model_limit(&c,m,32,&r);
    for(i=0;i<4;i++) NEAR(r.current[i],477.225575f,0.1f);
    m[0].target_rad_s=40;
    chassis_power_model_limit(&c,m,32,&r);
    CHECK(r.current[0]>r.current[1]);
    CHECK(r.power_after_w<=32.005f);

    /* 正负方向镜像；不可行低预算不生成反向驱动。 */
    for(i=0;i<4;i++) m[i]=(chassis_power_motor_t){-1000,-10,-20,2000};
    chassis_power_model_limit(&c,m,32,&r);
    for(i=0;i<4;i++) NEAR(r.current[i],-477.225575f,0.1f);
    chassis_power_model_limit(&c,m,0,&r);
    CHECK(r.flags&CHASSIS_POWER_INFEASIBLE);
    for(i=0;i<4;i++) CHECK(r.current[i]==0);
    NEAR(r.power_after_w,12,0.001f);

    /* 再生功率不作为其他轮可使用的功率额度。 */
    m[0]=(chassis_power_motor_t){-1000,10,10,2000};
    for(i=1;i<4;i++) m[i]=(chassis_power_motor_t){1000,10,20,2000};
    chassis_power_model_limit(&c,m,24,&r);
    NEAR(r.current[0],-1000,0.001f);
    for(i=1;i<4;i++) NEAR(r.current[i],477.225575f,0.1f);
    CHECK(r.power_after_w<=24.005f);

    /* 非有限输入和非法配置统一清零。 */
    m[0].current=NAN;
    chassis_power_model_limit(&c,m,50,&r);
    CHECK(r.flags&CHASSIS_POWER_INVALID);
    for(i=0;i<4;i++) CHECK(r.current[i]==0);
    m[0].current=1000;
    chassis_power_model_limit(&c,m,NAN,&r);
    CHECK(r.flags&CHASSIS_POWER_INVALID);
    c.k2=0;
    chassis_power_model_limit(&c,m,50,&r);
    CHECK(r.flags&CHASSIS_POWER_INVALID);
    c.k2=1;

    /* 重负载、反向制动、静止、大误差的确定性随机覆盖。 */
    for(j=0;j<6000;j++) {
        float budget=random_float(0,160);
        double total=0;
        for(i=0;i<4;i++) {
            m[i].current=random_float(-2500,2500);
            m[i].current_limit=2000;
            m[i].omega_rad_s=random_float(-80,80);
            m[i].target_rad_s=(j%3==0)?m[i].omega_rad_s:random_float(-80,80);
        }
        chassis_power_model_limit(&c,m,budget,&r);
        CHECK(!(r.flags&CHASSIS_POWER_INVALID));
        for(i=0;i<4;i++) {
            CHECK(isfinite(r.current[i]));
            CHECK(fabsf(r.current[i])<=fminf(fabsf(m[i].current),2000)+0.001f);
            CHECK(r.current[i]*m[i].current>=0);
            total+=power(&c,r.current[i],m[i].omega_rad_s);
        }
        NEAR(r.power_after_w,(float)total,0.01f);
        if(!(r.flags&CHASSIS_POWER_INFEASIBLE)) CHECK(total<=budget+0.015);
    }
    puts("Power model: allocation, zero error, braking, infeasible budget, invalid input, 6000 boundary samples PASS");
    return 0;
}
