#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "ui.h"
#include "ui_app.h"

static unsigned count, attempts, fail_at;
static uint8_t frames[64][120];
static unsigned lengths[64];
int ui_port_send(const uint8_t *data, uint16_t length) {
    if (++attempts == fail_at) return 0;
    assert(count < 64 && length <= 120);
    memcpy(frames[count], data, length); lengths[count++] = length;
    return 1;
}
static void clear_capture(void) { count = attempts = fail_at = 0; }
static unsigned u16(const uint8_t *p) { return p[0] | ((unsigned)p[1] << 8); }
static unsigned crc(const uint8_t *p, unsigned n, unsigned c, unsigned poly) {
    unsigned i;
    while (n--) { c ^= *p++; for(i=0;i<8;i++) c=(c>>1)^((c&1)?poly:0); }
    return c;
}
static void check_frame(unsigned i) {
    assert(frames[i][0] == 0xa5 && u16(frames[i]+5) == 0x0301);
    assert(u16(frames[i]+1) + 9 == lengths[i]);
    assert(crc(frames[i],4,0xff,0x8c) == frames[i][4]);
    assert(crc(frames[i],lengths[i]-2,0xffff,0x8408) == u16(frames[i]+lengths[i]-2));
    assert(u16(frames[i]+9) == (unsigned)ui_self_id);
    assert(u16(frames[i]+11) == (unsigned)ui_self_id+256);
}
static void test_packing_and_retry(void) {
    ui_interface_figure_t figures[15];
    uint8_t dirty[15];
    unsigned n,i,j,seen;
    ui_self_id=103;
    for(n=1;n<=15;n++) {
        memset(figures,0,sizeof figures); memset(dirty,0,sizeof dirty);
        for(i=0;i<n;i++) { figures[i].figure_name[2]=(uint8_t)i; figures[i].operate_type=2; dirty[i]=1; }
        clear_capture();
        assert(ui_scan_and_send(figures,dirty,NULL,NULL,(int)n,0));
        seen=0;
        for(i=0;i<count;i++) {
            unsigned slots=(lengths[i]-15)/15;
            check_frame(i);
            for(j=0;j<slots;j++) {
                const uint8_t *item=frames[i]+13+15*j;
                if(seen<n) { assert((item[3]&7)==2 && item[2]==seen); seen++; }
                else assert((item[3]&7)==0);
            }
        }
        assert(seen==n);
        for(i=0;i<n;i++)assert(dirty[i]==0);
    }
    memset(dirty,1,sizeof dirty); clear_capture(); fail_at=2;
    assert(!ui_scan_and_send(figures,dirty,NULL,NULL,15,0));
    for(i=0;i<15;i++)assert(dirty[i]==(i<7?0:1));
    clear_capture(); assert(ui_scan_and_send(figures,dirty,NULL,NULL,15,0));
    assert(count==2 && frames[0][15]==7 && frames[1][15]==14);
}
static void test_scene_creation(void) {
    clear_capture(); fail_at=2;
    assert(!ui_init_g());
    assert(ui_g_now_strings[0].operate_type==1);
    clear_capture(); assert(ui_init_g()); assert(count==6);
    for(unsigned i=0;i<count;i++)check_frame(i);
    assert(lengths[0]==120 && lengths[1]==60 && lengths[2]==60 && lengths[3]==60);
    assert(strcmp((char*)frames[1]+28,"HEAT:")==0);
    assert(strcmp((char*)frames[2]+28,"AIM:")==0);
    assert(strcmp((char*)frames[3]+28,"PWR:")==0);
    assert(strcmp((char*)frames[4]+28,"--")==0);
    clear_capture(); assert(ui_update_g()); assert(count==0);
}
static void test_power_percentage(void) {
    ui_status_t s={0};
    s.status_valid=1; s.robot_id=3; s.power_valid=1; s.power_estimated=1;
    s.power_limit=80; s.power=40;
    ui_app_init(); clear_capture(); ui_app_step(&s);
    assert(strcmp(ui_g_Ungroup_text_power_value->string,"EST 50% (40/80W)")==0);
    assert(ui_g_Ungroup_power->end_x==160);
    clear_capture(); fail_at=2; s.power=100; s.now_ms=20; ui_app_step(&s);
    assert(strcmp(ui_g_Ungroup_text_power_value->string,"EST 125% (100/80W)")==0);
    assert(ui_g_Ungroup_power->end_x==220 && ui_g_Ungroup_power->color==4);
    assert(ui_g_dirty_string[3]==3); /* 文字包失败，不能清除重发计数。 */
    clear_capture(); ui_app_step(&s);
    assert(count==2 && ui_g_dirty_string[3]==2);
    assert(strcmp((char*)frames[1]+28,"EST 125% (100/80W)")==0);
    check_frame(1);
    assert(ui_g_Ungroup_text_power_value->str_length==strlen(ui_g_Ungroup_text_power_value->string));
    clear_capture(); s.power=0; ui_app_step(&s);
    assert(strcmp(ui_g_Ungroup_text_power_value->string,"EST 0% (0/80W)")==0);
    clear_capture(); s.power_limit=0; ui_app_step(&s);
    assert(strcmp(ui_g_Ungroup_text_power_value->string,"EST -- (0/0W)")==0);
    assert(ui_g_Ungroup_power->color==8);
    clear_capture(); s.power_limit=80; s.power_valid=0; ui_app_step(&s);
    assert(strcmp(ui_g_Ungroup_text_power_value->string,"EST -- (--/80W)")==0);
    clear_capture(); s.power_valid=1; s.power=NAN; ui_app_step(&s);
    assert(strcmp(ui_g_Ungroup_text_power_value->string,"EST -- (--/80W)")==0);
    clear_capture(); s.power=INFINITY; ui_app_step(&s);
    assert(ui_g_Ungroup_power->color==8);
    clear_capture(); s.power=-1; ui_app_step(&s);
    assert(strcmp(ui_g_Ungroup_text_power_value->string,"EST -- (--/80W)")==0);
    clear_capture(); s.power=40; s.power_estimated=0; ui_app_step(&s);
    assert(strcmp(ui_g_Ungroup_text_power_value->string,"50% (40/80W)")==0);
}
static void test_lifecycle_and_values(void) {
    ui_status_t s={0};
    ui_app_init(); clear_capture(); ui_app_step(&s); assert(count==0);
    s.status_valid=1; s.robot_id=1; ui_app_step(&s); assert(count==0);
    s.robot_id=3; s.telemetry_valid=1; s.heat_limit=100; s.heat=50;
    s.power_valid=1; s.power_limit=80; s.power=40; s.aim_enabled=1;
    ui_app_step(&s); assert(count==6 && ui_self_id==3);
    assert(strcmp(ui_g_Ungroup_text_heat_value->string,"50% (50/100)")==0);
    clear_capture(); s.now_ms=50; ui_app_step(&s);
    assert(ui_g_Ungroup_shoot_hot->end_x==160 && ui_g_Ungroup_power->end_x==160);
    assert(ui_g_Ungroup_auto_shoot->number==1);
    s.power_valid=0; s.now_ms=75; ui_app_step(&s);
    assert(ui_g_Ungroup_shoot_hot->end_x==160 && ui_g_Ungroup_shoot_hot->color==2);
    assert(ui_g_Ungroup_power->end_x==100 && ui_g_Ungroup_power->color==8);
    s.power_valid=1;
    s.heat=200; s.power=-1; s.now_ms=100; ui_app_step(&s);
    assert(ui_g_Ungroup_shoot_hot->end_x==220 && ui_g_Ungroup_power->end_x==100);
    s.power=NAN; s.heat_limit=0; s.now_ms=150; ui_app_step(&s);
    assert(ui_g_Ungroup_shoot_hot->color==8 && ui_g_Ungroup_power->color==8);
    clear_capture(); s.status_valid=0; ui_app_step(&s); assert(count==0);
    s.status_valid=1; s.robot_id=105; s.now_ms=200; ui_app_step(&s);
    assert(count==6 && ui_self_id==105); check_frame(0);
    clear_capture(); s.redraw=1; ui_app_step(&s); assert(count==6);
    s.redraw=0; clear_capture(); s.now_ms=1300; ui_app_step(&s); assert(count==6);
    clear_capture(); s.now_ms=2400; ui_app_step(&s); assert(count==6);
    clear_capture(); s.now_ms=3500; ui_app_step(&s);
    for(unsigned i=0;i<count;i++)assert((frames[i][16]&7)==2);
    s.status_valid=0; ui_app_step(&s); s.status_valid=1;
    clear_capture(); fail_at=1; s.now_ms=4000; ui_app_step(&s); assert(count==0);
    clear_capture(); s.now_ms=4050; ui_app_step(&s); assert(count==0);
    s.now_ms=5100; ui_app_step(&s); assert(count==6);
}
int main(void) {
    assert(sizeof(ui_interface_figure_t)==15 && sizeof(ui_7_frame_t)==120);
    test_packing_and_retry(); test_scene_creation(); test_lifecycle_and_values(); test_power_percentage();
    puts("UI packet, retry, lifecycle and mapping tests: PASS"); return 0;
}
