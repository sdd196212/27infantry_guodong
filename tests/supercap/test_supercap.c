#include <stdio.h>
#include <string.h>
#include <math.h>
#include "supercap.h"
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x); return 1; } } while (0)
static uint8_t sent[8], send_ok = 1;
static unsigned sends;
uint8_t CAN_cmd_supercap(const uint8_t data[8])
{
    memcpy(sent, data, 8); sends++; return send_ok;
}
int main(void)
{
    uint8_t rx[8] = {1, 0, 75, 200, 222, 80, 0, 0};
    const uint8_t expected[8] = {1, 0, 120, 0, 0, 0, 0, 0};
    supercap_feedback_t f;
    supercap_init();
    supercap_get_feedback(0, &f); CHECK(!f.online);
    supercap_service(0, 1, 120, 1);
    CHECK(sends == 1 && memcmp(sent, expected, 8) == 0);
    CHECK(supercap_boost_w(0,1,1,120) == 0);
    supercap_receive(rx, 8, 1);
    supercap_get_feedback(1, &f);
    CHECK(f.online && f.available && f.energy_percent == 75);
    CHECK(f.motor_power_w == 400 && f.chassis_power_w == 80);
    CHECK(fabsf(f.battery_voltage_v - 22.2f) < 0.01f);
    supercap_service(9,1,120,1); CHECK(sends == 1);
    supercap_service(10,1,120,1); CHECK(sends == 2);
    supercap_receive(rx,8,30); supercap_service(30,1,120,1);
    CHECK(supercap_boost_w(30,1,1,120) == 50);
    CHECK(supercap_boost_w(30,0,1,120) == 0);
    CHECK(supercap_boost_w(30,1,0,120) == 0);
    CHECK(supercap_boost_w(30,1,1,0) == 0);
    supercap_service(31,1,120,0); CHECK(supercap_boost_w(31,1,1,120) == 0);
    CHECK(sent[0] == 1); /* 松开 Shift 仍允许设备自动充电。 */
    supercap_service(40,1,120,1); send_ok = 0;
    supercap_service(50,1,120,1); CHECK(supercap_boost_w(50,1,1,120) == 0);
    send_ok = 1; supercap_service(60,1,120,1);
    rx[0]=0; supercap_receive(rx,8,60);
    CHECK(supercap_boost_w(60,1,1,120) == 0);
    rx[0]=1; supercap_receive(rx,8,70);
    supercap_receive(rx,7,150); /* 短帧不刷新有效期。 */
    supercap_service(170,1,120,1);
    CHECK(supercap_boost_w(170,1,1,120) == 50);
    supercap_service(171,1,120,1);
    CHECK(supercap_boost_w(171,1,1,120) == 0);
    rx[2]=101; supercap_receive(rx,8,180);
    supercap_get_feedback(180,&f); CHECK(!f.online);
    supercap_service(190,1,0,1); CHECK(sent[0] == 0 && sent[2] == 0);
    supercap_service(200,0,120,1); CHECK(sent[0] == 0 && sent[2] == 0);
    supercap_service(210,1,300,1); CHECK(sent[0] == 0 && sent[2] == 255);
    CHECK(supercap_boost_w(210,1,1,300) == 0);
    supercap_init(); rx[2]=75;
    supercap_service(UINT32_MAX-49U,1,120,1);
    supercap_receive(rx,8,UINT32_MAX-19U);
    supercap_service(20,1,120,1);
    CHECK(supercap_boost_w(20,1,1,120) == 50);
    CHECK(supercap_boost_w(121,1,1,120) == 0);
    puts("Supercap protocol, scheduling, fault fallback and tick wrap PASS");
    return 0;
}
