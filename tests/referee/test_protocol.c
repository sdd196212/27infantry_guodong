#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "referee.h"
#include "ui_app.h"
#include "CRC8_CRC16.h"

#define CHECK(expr) do { if (!(expr)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#expr); exit(1); } } while (0)
static uint32_t now;
uint32_t HAL_GetTick(void) { return now; }
static void put_u16(uint8_t *p, uint16_t value) { p[0]=(uint8_t)value; p[1]=(uint8_t)(value>>8); }
static void put_float(uint8_t *p, float value) { memcpy(p,&value,4); }
static uint16_t make_frame(uint8_t *frame, uint16_t command, const uint8_t *payload, uint16_t length) {
    memset(frame,0,128); frame[0]=0xa5;
    put_u16(frame+1,length); frame[3]=42;
    append_CRC8_check_sum(frame,5); put_u16(frame+5,command);
    memcpy(frame+7,payload,length); append_CRC16_check_sum(frame,length+9);
    return (uint16_t)(length+9);
}
static void receive(uint16_t command,const uint8_t *payload,uint16_t length) {
    uint8_t frame[128]; uint16_t size=make_frame(frame,command,payload,length);
    referee_receive_bytes(frame,size);
}
int main(void) {
    /* 独立按协议字节偏移组包，不能用被测结构体组包掩盖双方一致的错位。 */
    uint8_t status[17]={3,2}, heat[14]={0}, shot[7]={1,1,8};
    uint8_t frame[128], joined[256], old_heat[16]={0}, large[119]={0};
    uint16_t heat_limit, measured_heat, power_limit, size, second_size, i;
    float power, buffer;
    referee_telemetry_t t;
    ui_status_t ui;
    put_u16(status+2,200); put_u16(status+4,300);
    put_u16(status+6,40); put_u16(status+8,240); put_u16(status+10,80);
    put_float(status+12,30.0f); status[16]=7;
    /* 保留字节故意填入看似有效的旧功率值，不能将其作为实时功率使用。 */
    put_u16(heat,24000); put_u16(heat+2,5000); put_float(heat+4,120.0f);
    put_u16(heat+8,55); put_u16(heat+10,123); put_u16(heat+12,456);
    put_float(shot+3,27.5f);
    init_referee_struct_data(); now=100;
    referee_get_telemetry(&t);
    CHECK(!t.status_valid && !t.heat_valid && !t.shot_available && !t.power_valid);
    CHECK(t.shot_age_ms==UINT32_MAX && isnan(t.chassis_power_w));

    /* 每个可能的切分点都必须正确拼接；未收齐 CRC16 不允许更新。 */
    size=make_frame(frame,0x0201,status,sizeof status);
    for(i=1;i<size;i++) {
        init_referee_struct_data(); referee_receive_bytes(frame,i);
        CHECK(get_robot_id()==0);
        referee_receive_bytes(frame+i,(uint16_t)(size-i)); CHECK(get_robot_id()==3);
    }
    receive(0x0202,heat,sizeof heat); receive(0x0207,shot,sizeof shot);
    get_chassis_power_max(&power_limit); CHECK(power_limit==80);
    get_shoot_heat0_limit_and_heat0(&heat_limit,&measured_heat);
    CHECK(heat_limit==240 && measured_heat==123);
    CHECK(robot_state.power_management_gimbal_output==1);
    CHECK(robot_state.power_management_chassis_output==1);
    CHECK(robot_state.power_management_shooter_output==1);
    get_chassis_power_and_buffer(&power,&buffer); CHECK(isnan(power) && buffer==55);
    referee_get_telemetry(&t);
    CHECK(t.status_valid && t.heat_valid && t.shot_available);
    CHECK(t.heat_17mm==123 && t.heat_42mm==456 && t.buffer_energy_j==55);
    CHECK(t.cooling_per_second==40 && t.speed_limit_mps==30.0f && t.initial_speed_mps==27.5f);
    CHECK(t.bullet_type==1 && t.shooter_number==1 && t.launching_frequency_hz==8);
    CHECK(t.shot_age_ms==0 && !t.power_valid && isnan(t.chassis_power_w));
    referee_get_ui_status(&ui); CHECK(ui.telemetry_valid && !ui.power_valid && isnan(ui.power));

    /* 旧包长度即使 CRC 正确也必须拒绝，不能覆盖新包值或刷新时间。 */
    now=200;
    receive(0x0201,status,13); receive(0x0202,old_heat,16); receive(0x0207,shot,6);
    referee_get_telemetry(&t); CHECK(t.status_age_ms==100 && t.heat_age_ms==100 && t.shot_age_ms==100);
    CHECK(t.heat_17mm==123 && t.initial_speed_mps==27.5f);
    now=601; referee_get_telemetry(&t); CHECK(!t.heat_valid && t.status_valid);
    now=1101; referee_get_telemetry(&t); CHECK(!t.status_valid && t.shot_available && t.initial_speed_mps==27.5f);
    CHECK(t.shot_age_ms==1001);

    /* 异常测量不覆盖上一次有效事件；42mm 按协议机构编号 3 解读。 */
    put_float(shot+3,NAN); receive(0x0207,shot,7);
    put_float(shot+3,INFINITY); receive(0x0207,shot,7);
    put_float(shot+3,-1); receive(0x0207,shot,7);
    put_float(shot+3,28); shot[1]=2; receive(0x0207,shot,7);
    referee_get_telemetry(&t); CHECK(t.initial_speed_mps==27.5f && t.shot_age_ms==1001);
    shot[0]=2; shot[1]=3; receive(0x0207,shot,7);
    referee_get_telemetry(&t); CHECK(t.initial_speed_mps==28 && t.shooter_number==3 && t.shot_age_ms==0);

    /* 噪声、CRC8/CRC16 错误之后可恢复；错误数据不能触发在线。 */
    init_referee_struct_data(); size=make_frame(frame,0x0201,status,17);
    frame[4]^=1; referee_receive_bytes(frame,size); CHECK(get_robot_id()==0);
    size=make_frame(frame,0x0201,status,17); frame[size-1]^=1;
    referee_receive_bytes(frame,size); CHECK(get_robot_id()==0);
    { uint8_t noise[]={0,0xff,0xa5,0xff,0xff,0xff,0}; referee_receive_bytes(noise,sizeof noise); }
    receive(0x0201,status,17); CHECK(get_robot_id()==3);

    /* 连包、128 字节边界及超长声明均不能破坏后续目标帧。 */
    size=make_frame(joined,0x0202,heat,14);
    second_size=make_frame(frame,0x0207,shot,7); memcpy(joined+size,frame,second_size);
    referee_receive_bytes(joined,(uint16_t)(size+second_size));
    referee_get_telemetry(&t); CHECK(t.heat_valid && t.shot_available);
    receive(0x7fff,large,119);
    frame[0]=0xa5; put_u16(frame+1,0xffff); frame[3]=0; append_CRC8_check_sum(frame,5);
    referee_receive_bytes(frame,5);
    status[0]=103; receive(0x0201,status,17); referee_get_telemetry(&t);
    CHECK(t.robot_id==103 && t.status_valid && !t.heat_valid && !t.shot_available);
    CHECK(t.heat_17mm==0 && t.initial_speed_mps==0 && t.shot_age_ms==UINT32_MAX);

    /* unsigned 时间差正确跨越 HAL tick 的 32 位回绕。 */
    now=0xfffffff0U; receive(0x0201,status,17); receive(0x0202,heat,14); receive(0x0207,shot,7);
    now=20; referee_get_telemetry(&t);
    CHECK(t.status_valid && t.heat_valid && t.shot_age_ms==36);
    init_referee_struct_data(); referee_get_telemetry(&t);
    CHECK(!t.status_valid && !t.heat_valid && !t.shot_available);
    puts("2026 referee: wire offsets, CRC, fragmentation, lengths, validity, shot retention PASS");
    return 0;
}
