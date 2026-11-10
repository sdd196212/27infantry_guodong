#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "usb_task.h"
#include "usbd_cdc_if.h"
#include "fixtures.h"

USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef cdc;
uint32_t test_primask;
static uint32_t now;
gimbal_control_t gimbal_control;
ext_game_robot_state_t robot_state;
OutputAUTOData_s OutputAUTOData;
SendPacket USB_RxDataNode;
SendAoto USB_RxAutoNode;
float linear_x_auto, linear_y_auto, linear_z_auto;
static LastSendTime_t LAST_SEND_TIME;
uint32_t HAL_GetTick(void) { return now; }
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *dev, uint8_t *p, uint32_t n)
{
    (void)dev; cdc.TxBuffer = p; cdc.TxLength = n; return USBD_OK;
}
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *dev, uint8_t *p)
{
    (void)dev; cdc.RxBuffer = p; return USBD_OK;
}
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *dev)
{
    (void)dev; cdc.TxState = 1; return USBD_OK;
}
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *dev)
{
    (void)dev; return USBD_OK;
}

/* Real task functions extracted by the runner; only hardware dependencies stubbed. */
#include "task_under_test.h"

static void receive(const uint8_t *bytes, uint32_t length)
{
    memcpy(cdc.RxBuffer, bytes, length);
    USBD_Interface_fops_FS.Receive(cdc.RxBuffer, &length);
}

int main(void)
{
    SendPacket legacy;
    usb_jetson_init();
    hUsbDeviceFS.pClassData = &cdc;
    hUsbDeviceFS.pClassDataCmsit[0] = &cdc;
    hUsbDeviceFS.dev_state = USBD_STATE_CONFIGURED;
    USBD_Interface_fops_FS.Init();
    memset(&USB_RxDataNode, 0x35, sizeof(USB_RxDataNode));
    memcpy(&legacy, &USB_RxDataNode, sizeof(legacy));
    receive(host_rx, 14);
    now = 1;
    usb_rxdata_printf();
    assert(usb_jetson_rx.online && usb_jetson_rx.yaw == 1.0f);
    assert(memcmp(&legacy, &USB_RxDataNode, sizeof(legacy)) == 0);

    robot_state.robot_id = 3;
    gimbal_control.gimbal_yaw_motor.absolute_angle = 1.0f;
    gimbal_control.gimbal_pitch_motor.absolute_angle = -0.25f;
    now = USB_JETSON_TX_PERIOD_MS - 1; cmd();
    assert(usb_jetson_debug.tx_frames == 0);
    now = USB_JETSON_TX_PERIOD_MS; cmd();
    assert(usb_jetson_debug.tx_frames == 1);
    assert(cdc.TxLength == sizeof(host_tx));
    assert(memcmp(cdc.TxBuffer, host_tx, sizeof(host_tx)) == 0);
    usb_printf("a text packet: %d", 123);
    assert(usb_jetson_debug.text_suppressed == 1);
    assert(memcmp(cdc.TxBuffer, host_tx, sizeof(host_tx)) == 0);
    now += USB_JETSON_TX_PERIOD_MS; cmd();
    assert(usb_jetson_debug.tx_busy == 1 && usb_jetson_debug.tx_frames == 1);

    receive(host_rx, 7); usb_rxdata_printf();
    USBD_Interface_fops_FS.DeInit();
    USBD_Interface_fops_FS.Init();
    receive(host_rx + 7, 7); usb_rxdata_printf();
    assert(!usb_jetson_rx.online && usb_jetson_debug.valid_frames == 1);
    receive(host_rx, 14); usb_rxdata_printf();
    assert(usb_jetson_rx.online && usb_jetson_debug.valid_frames == 2);
    now += USB_JETSON_RX_TIMEOUT_MS; usb_rxdata_printf();
    assert(!usb_jetson_rx.online);
    assert(memcmp(&legacy, &USB_RxDataNode, sizeof(legacy)) == 0);
    puts("PASS: USB task observation isolation, periodic feedback, text suppression, reconnect");
    return 0;
}
