#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "referee.h"
#include "ui.h"
#include "ui_app.h"
UART_HandleTypeDef huart6;
static uint32_t now, previous_send;
static unsigned calls;
static int uart_result, disconnect_on_delay;
uint32_t HAL_GetTick(void) { return now; }
void osDelay(uint32_t ms) { now += ms; if(disconnect_on_delay) now += 2000; }
int HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len, uint32_t timeout) {
    assert(uart==&huart6 && len==30 && data[0]==0xa5 && timeout==50);
    if(calls)assert((uint32_t)(now-previous_send)>=100);
    previous_send=now; calls++; return uart_result;
}
static void receive(unsigned cmd, const void *data, unsigned size) {
    uint8_t frame[128]={0xa5};
    frame[1]=(uint8_t)size; frame[2]=(uint8_t)(size>>8);
    frame[5]=(uint8_t)cmd; frame[6]=(uint8_t)(cmd>>8);
    memcpy(frame+7,data,size); referee_data_solve(frame);
}
int main(void) {
    ui_status_t s;
    ext_game_robot_state_t robot={0};
    ext_power_heat_data_t heat={0};
    ui_1_frame_t packet={0};
    assert(sizeof(robot)==17 && sizeof(heat)==14);
    init_referee_struct_data(); referee_get_ui_status(&s); assert(!s.status_valid);
    robot.robot_id=3; robot.shooter_barrel_heat_limit=200; robot.chassis_power_limit=80;
    now=10; receive(0x0201,&robot,sizeof robot-1);
    referee_get_ui_status(&s); assert(!s.status_valid && get_robot_id()==0);
    receive(0x0201,&robot,sizeof robot); referee_get_ui_status(&s);
    assert(s.status_valid && s.robot_id==3 && !s.telemetry_valid);
    memset(heat.reserved,0xff,sizeof heat.reserved); heat.shooter_17mm_barrel_heat=100;
    receive(0x0202,&heat,sizeof heat); referee_get_ui_status(&s);
    assert(s.telemetry_valid && s.heat==100 && !s.power_valid && isnan(s.power) && s.heat_limit==200);
    now=511; referee_get_ui_status(&s); assert(!s.telemetry_valid && s.status_valid);
    now=1011; referee_get_ui_status(&s); assert(!s.status_valid);
    receive(0x0201,&robot,sizeof robot); receive(0x0202,&heat,sizeof heat);
    robot.robot_id=103; receive(0x0201,&robot,sizeof robot); referee_get_ui_status(&s);
    assert(s.status_valid && s.robot_id==103 && !s.telemetry_valid);
    ui_self_id=103; ui_proc_1_frame(&packet);
    assert(ui_port_send((uint8_t*)&packet,sizeof packet));
    assert(ui_port_send((uint8_t*)&packet,sizeof packet));
    uart_result=HAL_BUSY; assert(!ui_port_send((uint8_t*)&packet,sizeof packet));
    uart_result=HAL_OK; disconnect_on_delay=1;
    assert(!ui_port_send((uint8_t*)&packet,sizeof packet)); assert(calls==3);
    disconnect_on_delay=0; receive(0x0201,&robot,sizeof robot);
    ui_self_id=3; ui_proc_1_frame(&packet);
    assert(!ui_port_send((uint8_t*)&packet,sizeof packet)); assert(calls==3);
    now=0xfffffff0U; receive(0x0201,&robot,sizeof robot); now=20;
    referee_get_ui_status(&s); assert(s.status_valid);
    puts("Referee validity and USART6 pacing/failure tests: PASS"); return 0;
}
