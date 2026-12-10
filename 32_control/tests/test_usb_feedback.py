"""Exercise real feedback producer, CRC and CDC copy with simulated USB completion."""
from pathlib import Path
import os
import subprocess
import test_jetson_gimbal as host
ROOT=Path(__file__).resolve().parents[1]
BUILD=ROOT/"work/usb-feedback-test"

ENV=r'''
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "usb_jetson.h"
#define APP_TX_DATA_SIZE 256
#define USBD_OK 0U
#define USBD_BUSY 1U
#define USBD_FAIL 2U
#define USBD_STATE_CONFIGURED 3U
#define USBD_MAX_SUPPORTED_CLASS 1U
typedef struct { uint32_t TxState; uint8_t *TxBuffer; uint16_t TxLength; } USBD_CDC_HandleTypeDef;
typedef struct { uint8_t dev_state,classId; void *pClassDataCmsit[1]; } USBD_HandleTypeDef;
static USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef cdc;
static uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];
static uint32_t irq_mask, sent_count;
static uint32_t __get_PRIMASK(void) { return irq_mask; }
static void __disable_irq(void) { irq_mask=1; }
static void __set_PRIMASK(uint32_t x) { irq_mask=x; }
static void USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *dev,uint8_t *buf,uint16_t len) {
    (void)dev; cdc.TxBuffer=buf;cdc.TxLength=len;
}
static uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *dev) {
    (void)dev;cdc.TxState=1;++sent_count;return USBD_OK;
}
static struct { struct { float absolute_angle; } gimbal_yaw_motor,gimbal_pitch_motor; } gimbal_control;
static struct { uint8_t robot_id; } robot_state;
static struct { uint8_t header,detect_color,reset_tracker,reserved; float bullet_speed,gimbal_yaw,gimbal_pitch; uint16_t checksum; } OutputAUTOData;
'''

CASES=r'''
static int failures;
#define CHECK(x,s) do { if(!(x)) { printf("FAIL: %s (%d)\n",s,__LINE__);++failures; } } while(0)
static uint16_t crc_reference(const uint8_t *data,unsigned n) {
    uint16_t crc=0xffff;
    for(unsigned i=0;i<n;++i) {crc^=data[i]; for(int bit=0;bit<8;++bit) crc=(crc&1)?(crc>>1)^0xa001:crc>>1;}
    return crc^0xffff;
}
int main(void) {
    uint8_t first[16];
    hUsbDeviceFS.dev_state=USBD_STATE_CONFIGURED;hUsbDeviceFS.pClassDataCmsit[0]=&cdc;
    robot_state.robot_id=3;gimbal_control.gimbal_yaw_motor.absolute_angle=-.78539816f;
    gimbal_control.gimbal_pitch_motor.absolute_angle=.1f;usb_jetson_init();usb_send_auto();
    CHECK(cdc.TxLength==16 && cdc.TxBuffer==UserTxBufferFS,"feedback copied to permanent USB buffer, not caller stack");
    memcpy(first,cdc.TxBuffer,16);
    CHECK(((first[14]<<8)|first[15])==crc_reference(first,14),"real feedback producer sends correct CRC over all 14 payload bytes");
    CHECK(usb_jetson_debug.tx_frames==1 && irq_mask==0,"accepted send and interrupt mask accounting");
    gimbal_control.gimbal_yaw_motor.absolute_angle=.5f;
    for(int i=0;i<10;++i) usb_send_auto();
    CHECK(!memcmp(cdc.TxBuffer,first,16),"busy sends cannot overwrite in-flight feedback or its CRC");
    CHECK(sent_count==1 && usb_jetson_debug.tx_busy==10,"busy frames are counted without queue corruption");
    cdc.TxState=0;usb_send_auto();
    CHECK(memcmp(cdc.TxBuffer,first,16) && ((cdc.TxBuffer[14]<<8)|cdc.TxBuffer[15])==crc_reference(cdc.TxBuffer,14),"next completed transfer uses fresh payload and matching CRC");
    hUsbDeviceFS.dev_state=0;cdc.TxState=0;usb_send_auto();
    CHECK(usb_jetson_debug.tx_unavailable==1 && sent_count==2,"disconnected USB cannot transmit stale bytes");
    printf("%s: feedback producer and asynchronous USB buffer integrity\n",failures?"FAILED":"PASS");
    return failures?1:0;
}
'''

if __name__=="__main__":
    BUILD.mkdir(parents=True,exist_ok=True)
    cdc_source=host.read("Src/usbd_cdc_if.c")
    # Extract by braces, keeping the real uint8_t-returning transmitter intact.
    start=cdc_source.index("uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len)\n{")
    end=cdc_source.index("\n/**",start)
    production=cdc_source[start:end]+host.function(host.read("USER/task/usb_task.c"),"usb_send_auto")
    source=BUILD/"feedback.c";source.write_text(ENV+production+CASES,encoding="utf-8")
    exe=BUILD/"feedback.exe"
    subprocess.run([os.environ.get("CC","gcc"),"-std=c99","-Wall","-Wextra","-Werror",
                    "-I"+str(ROOT/"USER/task"),str(source),str(ROOT/"USER/task/usb_jetson.c"),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True,timeout=10)
