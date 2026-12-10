"""Compare actual Downloads/driver implementation with firmware (hardware stubs only).

Run: python tests/test_working_driver.py
DRIVER_REFERENCE selects the folder containing vision_protocol.c and rm_crc16.c.
"""
from pathlib import Path
import os
import subprocess

ROOT = Path(__file__).resolve().parents[1]
REFERENCE = Path(os.environ.get("DRIVER_REFERENCE", str(Path.home()/"Downloads/driver/driver")))
BUILD = ROOT / "work/working-driver-test"

STUBS = r'''
#ifndef REFERENCE_HAL_H
#define REFERENCE_HAL_H
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#define VISION_BRIDGE_EN 1
#define VISION_DETECT_COLOR 1
#define VISION_REF_BLUE_ID_BASE 101
#define VISION_BULLET_SPEED_MPS 25.0f
#define GIMBAL_IMU_YAW_SIGN 1.0f
#define DEG_TO_RAD(x) ((x)*0.017453292519943295f)
#define HAL_UART_STATE_READY 0
#define __HAL_UART_CLEAR_OREFLAG(x) ((void)(x))
#define __HAL_UART_CLEAR_NEFLAG(x) ((void)(x))
#define __HAL_UART_CLEAR_FEFLAG(x) ((void)(x))
#define __HAL_UART_CLEAR_PEFLAG(x) ((void)(x))
typedef struct { int gState; } UART_HandleTypeDef;
typedef struct { float yaw_total_angle; } INS_t;
static UART_HandleTypeDef huart1;
static struct { struct { float current_angle; } pitch; } gimbal_behaviour;
static uint32_t now=100;
static float captured[4];
static unsigned calls, tx_count;
static uint8_t tx_wire[16];
static uint32_t HAL_GetTick(void) { return now; }
static int HAL_UART_Receive_IT(UART_HandleTypeDef *p,uint8_t *b,int n) { (void)p;(void)b;(void)n;return 0; }
static int HAL_UART_AbortReceive_IT(UART_HandleTypeDef *p) { (void)p;return 0; }
static int usart_register_irq_hook(UART_HandleTypeDef *p,void (*a)(void),void (*b)(void)) { (void)p;(void)a;(void)b;return 0; }
static int HAL_UART_Transmit_DMA(UART_HandleTypeDef *p,uint8_t *b,int n) { (void)p; if(n==16) { memcpy(tx_wire,b,16);++tx_count; }return 0; }
static uint8_t Referee_GetRobotId(void) { return 3; }
static float Referee_GetBulletSpeed(void) { return 25; }
static bool ImuControl_GetINS(INS_t *p) { p->yaw_total_angle=-45; return true; }
static void GimbalVision_SetTarget(float yaw,float yv,float pitch,float pv,bool tracking,uint32_t ms) {
    (void)tracking;(void)ms;captured[0]=yaw;captured[1]=yv;captured[2]=pitch;captured[3]=pv;++calls;
}
#endif
'''

SOURCE = r'''
#include <stdio.h>
#include <math.h>
#include "reference_hal.h"
#include "vision_protocol.c"
#include "usb_jetson.h"
static int failures;
#define CHECK(x,s) do { if(!(x)) { printf("FAIL: %s (%d)\n",s,__LINE__); ++failures; } } while(0)
static void build(uint8_t data[22], float yaw, float yv, float pitch, float pv, int low) {
    memset(data,0,22);data[0]=0xa5;data[1]=0x47;data[18]=13;data[19]=10;
    memcpy(data+2,&yaw,4);memcpy(data+6,&yv,4);memcpy(data+10,&pitch,4);memcpy(data+14,&pv,4);
    uint16_t crc=RmCrc16_Calc(data,20);
    data[20]=low?(uint8_t)crc:(uint8_t)(crc>>8);
    data[21]=low?(uint8_t)(crc>>8):(uint8_t)crc;
}
static void feed_both(const uint8_t data[22]) {
    VisionProtocol_Init();usb_jetson_init();
    for(unsigned i=0;i<22;++i) vision_feed_byte(data[i]);
    usb_jetson_receive(data,22,now);
}
int main(void) {
    uint8_t data[22], feedback[16];
    for(int low=0;low<2;++low) {
        build(data,.4f,.8f,-.2f,.3f,low); feed_both(data);
        CHECK(g_vision_rx_debug.frame_count==1 && usb_jetson_debug.valid_frames==1,"both implementations accept high/low CRC byte order");
        CHECK(captured[0]==usb_jetson_rx.yaw && captured[1]==usb_jetson_rx.yaw_vel &&
              captured[2]==usb_jetson_rx.pitch && captured[3]==usb_jetson_rx.pitch_vel,"decoded values exactly match working driver");
        CHECK(usb_jetson_debug.rx_crc_order==(low?2:1) && usb_jetson_debug.rx_last_ok,"CRC byte order is observable");
        CHECK(usb_jetson_debug.rx_crc_low_first_frames==(unsigned)low,"little-endian compatibility counter");
        CHECK(!memcmp((const void*)usb_jetson_debug.rx_last_frame,data,22),"last received bytes retained for diagnosis");
    }
    for(unsigned bit=0;bit<22*8;++bit) {
        build(data,.4f,.8f,-.2f,.3f,0);data[bit/8]^=(uint8_t)(1u<<(bit%8));feed_both(data);
        CHECK(!g_vision_rx_debug.frame_count && !usb_jetson_debug.valid_frames,"corruption rejected by both real implementations");
    }
    for(int field=0;field<4;++field) {
        const float invalid[]={NAN,INFINITY,-INFINITY,1.0e6f,-1.0e6f,3.0e38f};
        for(unsigned k=0;k<sizeof invalid/sizeof *invalid;++k) {
            float fields[]={.4f,.8f,-.2f,.3f};fields[field]=invalid[k];
            build(data,fields[0],fields[1],fields[2],fields[3],0);feed_both(data);
            CHECK(g_vision_rx_debug.float_error_count==1 && usb_jetson_debug.nonfinite_errors==1,"all invalid float fields rejected like working driver");
        }
    }
    build(data,.4f,.8f,-.2f,.3f,0);feed_both(data);
    // Real reference feedback serializer, transport replaced by a byte recorder.
    gimbal_behaviour.pitch.current_angle=.1f;VisionProtocol_Task();
    float ref_yaw;memcpy(&ref_yaw,tx_wire+6,4);
    usb_jetson_encode_feedback(feedback,1,25,ref_yaw,.1f);
    CHECK(tx_count==1 && !memcmp(feedback,tx_wire,16),"firmware feedback is byte-identical to real working driver");
    CHECK(RmCrc16_Calc(feedback,14)==(uint16_t)((feedback[14]<<8)|feedback[15]),"working CRC implementation verifies firmware feedback");
    CHECK(!memcmp((const void*)usb_jetson_debug.tx_last_frame,feedback,16),"encoded TX bytes retained for diagnosis");
    printf("%s: working driver receive/CRC/feedback comparison\n",failures?"FAILED":"PASS");
    return failures?1:0;
}
'''

if __name__ == "__main__":
    BUILD.mkdir(parents=True, exist_ok=True)
    (BUILD/"reference_hal.h").write_text(STUBS,encoding="utf-8")
    for name in ("board_config.h","bsp_uart.h","usart.h","main.h","gimbal_control.h",
                 "imu_control.h","gimbal_config.h","math_utils.h","referee_control.h"):
        (BUILD/name).write_text('#include "reference_hal.h"\n',encoding="utf-8")
    source=BUILD/"compare.c";source.write_text(SOURCE,encoding="utf-8")
    exe=BUILD/"compare.exe"
    subprocess.run([os.environ.get("CC","gcc"),"-std=c99","-Wall","-Wextra","-Werror",
                    "-I"+str(BUILD),"-I"+str(REFERENCE),"-I"+str(ROOT/"USER/task"),
                    str(source),str(REFERENCE/"rm_crc16.c"),str(ROOT/"USER/task/usb_jetson.c"),
                    "-lm","-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True,timeout=10)
