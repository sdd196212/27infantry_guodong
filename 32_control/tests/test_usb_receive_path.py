"""Run the real CDC receive callback, ring, USB task consumer and Jetson parser.
Hardware USB endpoint and interrupt mask are simulated; no gimbal is driven.
"""
from pathlib import Path
import os
import subprocess
import test_jetson_gimbal as host
ROOT=Path(__file__).resolve().parents[1]
BUILD=ROOT/"work/usb-receive-path-test"

HEADER=r'''
#ifndef HOST_USBD_CDC_H
#define HOST_USBD_CDC_H
#include <stdint.h>
#include <stddef.h>
#define USBD_OK 0U
#define USBD_BUSY 1U
#define USBD_FAIL 2U
#define USBD_STATE_CONFIGURED 3U
#define USBD_MAX_SUPPORTED_CLASS 1U
#define CDC_SEND_ENCAPSULATED_COMMAND 0
#define CDC_GET_ENCAPSULATED_RESPONSE 1
#define CDC_SET_COMM_FEATURE 2
#define CDC_GET_COMM_FEATURE 3
#define CDC_CLEAR_COMM_FEATURE 4
#define CDC_SET_LINE_CODING 5
#define CDC_GET_LINE_CODING 6
#define CDC_SET_CONTROL_LINE_STATE 7
#define CDC_SEND_BREAK 8
#define UNUSED(x) ((void)(x))
typedef struct { uint32_t TxState; } USBD_CDC_HandleTypeDef;
typedef struct { uint8_t dev_state,classId; void *pClassDataCmsit[1]; } USBD_HandleTypeDef;
typedef struct { int8_t(*Init)(void);int8_t(*DeInit)(void);int8_t(*Control)(uint8_t,uint8_t*,uint16_t);int8_t(*Receive)(uint8_t*,uint32_t*);int8_t(*TransmitCplt)(uint8_t*,uint32_t*,uint8_t); } USBD_CDC_ItfTypeDef;
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t value);
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef*,uint8_t*,uint16_t);
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef*,uint8_t*);
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef*);
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef*);
#endif
'''

ENV=r'''
#include <stdio.h>
#include <string.h>
#include "usbd_cdc_if.h"
#include "usb_jetson.h"
USBD_HandleTypeDef hUsbDeviceFS;
static uint32_t irq_mask, now=100, armed;
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask=1; }
void __set_PRIMASK(uint32_t value) { irq_mask=value; }
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *d,uint8_t *b,uint16_t n) {(void)d;(void)b;(void)n;return USBD_OK;}
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *d,uint8_t *b) {(void)d;(void)b;return USBD_OK;}
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *d) {(void)d;++armed;return USBD_OK;}
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *d) {(void)d;return USBD_OK;}
static uint32_t HAL_GetTick(void) {return now;}
'''

CASES=r'''
static int failures;
#define CHECK(x,s) do { if(!(x)) { printf("FAIL: %s (%d)\n",s,__LINE__);++failures; } } while(0)
static void deliver(uint8_t *data,uint32_t n) { USBD_Interface_fops_FS.Receive(data,&n); }
static void reset(void) {hUsbDeviceFS.dev_state=USBD_STATE_CONFIGURED;usb_jetson_init();USBD_Interface_fops_FS.Init();}
int main(void) {
    uint8_t data[]={0xA5,0x47,0xCD,0xCC,0xCC,0x3E,0xCD,0xCC,0x4C,0x3F,0xCD,0xCC,0x4C,0xBE,0x9A,0x99,0x99,0x3E,0x0D,0x0A,0x2D,0xFC};
    reset();deliver(data,sizeof data);
    CHECK(cdc_link_debug.rx_bytes==22 && usb_jetson_debug.input_bytes==0,"callback receives bytes before task consumes them");
    usb_rxdata_printf();
    CHECK(usb_jetson_debug.input_bytes==22 && usb_jetson_debug.valid_frames==1 && usb_jetson_rx.online,"actual CDC ring to USB task to protocol path publishes valid frame");
    CHECK(irq_mask==0 && armed==1,"endpoint rearmed and interrupt mask restored");
    for(unsigned split=0;split<=22;++split) {
        reset();deliver(data,split);usb_rxdata_printf();
        deliver(data+split,22-split);usb_rxdata_printf();
        CHECK(usb_jetson_debug.valid_frames==1,"all endpoint packet split boundaries preserve command");
    }
    reset();for(unsigned i=0;i<10;++i) deliver(data,sizeof data);
    usb_rxdata_printf();CHECK(usb_jetson_debug.valid_frames==10,"task drains multiple USB packets in one iteration");
    reset();deliver(data,10);usb_rxdata_printf();
    USBD_Interface_fops_FS.DeInit();USBD_Interface_fops_FS.Init();
    deliver(data,sizeof data);usb_rxdata_printf();
    CHECK(usb_jetson_debug.valid_frames==1,"reconnect epoch resets partial parser before next command");
    reset();for(unsigned i=0;i<24;++i) deliver(data,sizeof data);
    CHECK(cdc_link_debug.rx_overflows>0,"overflow counted independently of protocol CRC");
    usb_rxdata_printf();deliver(data,sizeof data);usb_rxdata_printf();
    CHECK(usb_jetson_debug.valid_frames==1,"overflow reset recovers on a complete frame");
    reset();deliver(data,sizeof data);hUsbDeviceFS.dev_state=0;usb_rxdata_printf();
    CHECK(!usb_jetson_rx.online && usb_jetson_debug.input_bytes==0,"unconfigured USB cannot publish queued frame");
    printf("%s: CDC callback -> ring -> USB task -> Jetson parser\n",failures?"FAILED":"PASS");
    return failures?1:0;
}
'''

if __name__=="__main__":
    BUILD.mkdir(parents=True,exist_ok=True)
    (BUILD/"usbd_cdc.h").write_text(HEADER,encoding="utf-8")
    source=BUILD/"path.c"
    source.write_text(ENV+host.function(host.read("USER/task/usb_task.c"),"usb_rxdata_printf")+CASES,encoding="utf-8")
    exe=BUILD/"path.exe"
    subprocess.run([os.environ.get("CC","gcc"),"-std=c99","-Wall","-Wextra","-Werror",
                    "-I"+str(BUILD),"-I"+str(ROOT/"Inc"),"-I"+str(ROOT/"USER/task"),
                    str(source),str(ROOT/"Src/usbd_cdc_if.c"),str(ROOT/"USER/task/usb_jetson.c"),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True,timeout=10)
