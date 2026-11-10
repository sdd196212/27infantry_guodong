#include <assert.h>
#include <stdio.h>
#include "usbd_cdc_if.h"

USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef cdc;
uint32_t test_primask;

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

int main(void)
{
    uint8_t first[] = {0x5a, 1, 2, 3};
    uint8_t second[] = {0x5a, 4, 5, 6};
    uint8_t block[APP_RX_DATA_SIZE], out[APP_RX_DATA_SIZE];
    uint8_t coding[7] = {0}, new_coding[7] = {0, 0x84, 3, 0, 0, 0, 8};
    uint32_t n, epoch, old_epoch, pass;
    unsigned i;
    hUsbDeviceFS.pClassData = &cdc;
    hUsbDeviceFS.pClassDataCmsit[0] = &cdc;
    hUsbDeviceFS.dev_state = USBD_STATE_CONFIGURED;
    assert(USBD_Interface_fops_FS.Init() == USBD_OK);
    assert(CDC_Transmit_FS(first, sizeof(first)) == USBD_OK);
    first[1] = 99;
    assert(cdc.TxBuffer[1] == 1); /* Caller storage may be reused immediately. */
    assert(CDC_Transmit_FS(second, sizeof(second)) == USBD_BUSY);
    assert(cdc.TxBuffer[1] == 1);
    cdc.TxState = 0;
    assert(CDC_Transmit_FS(second, sizeof(second)) == USBD_OK);
    assert(cdc.TxBuffer[1] == 4);
    assert(CDC_Transmit_FS(NULL, 4) == USBD_FAIL);
    assert(CDC_Transmit_FS(second, 0) == USBD_FAIL);
    assert(CDC_Transmit_FS(second, APP_TX_DATA_SIZE + 1) == USBD_FAIL);
    hUsbDeviceFS.dev_state = 0;
    assert(CDC_Transmit_FS(second, sizeof(second)) == USBD_FAIL);
    hUsbDeviceFS.dev_state = USBD_STATE_CONFIGURED;
    hUsbDeviceFS.pClassDataCmsit[0] = NULL;
    assert(CDC_Transmit_FS(second, sizeof(second)) == USBD_FAIL);
    hUsbDeviceFS.pClassDataCmsit[0] = &cdc;
    cdc.TxState = 0;
    test_primask = 1;
    assert(CDC_Transmit_FS(second, sizeof(second)) == USBD_OK);
    assert(test_primask == 1);
    test_primask = 0;

    assert(USBD_Interface_fops_FS.Control(CDC_GET_LINE_CODING, coding, 7) == USBD_OK);
    assert(coding[0] == 0 && coding[1] == 0xc2 && coding[2] == 1 && coding[6] == 8);
    assert(USBD_Interface_fops_FS.Control(CDC_SET_LINE_CODING, new_coding, 7) == USBD_OK);
    assert(USBD_Interface_fops_FS.Control(CDC_GET_LINE_CODING, coding, 7) == USBD_OK);
    assert(memcmp(coding, new_coding, 7) == 0);
    assert(USBD_Interface_fops_FS.Control(CDC_GET_LINE_CODING, coding, 6) == USBD_FAIL);

    for (pass = 0; pass < 40; ++pass) {
        for (i = 0; i < sizeof(block); ++i) block[i] = (uint8_t)(pass + i);
        n = sizeof(block);
        assert(USBD_Interface_fops_FS.Receive(block, &n) == USBD_OK);
        memset(block, 0, sizeof(block)); /* Endpoint storage can be reused. */
        assert(CDC_Read_FS(out, 1, &epoch) == 1);
        assert(out[0] == (uint8_t)pass);
        assert(CDC_Read_FS(out, sizeof(out), &epoch) == sizeof(out) - 1);
        for (i = 0; i < sizeof(out) - 1; ++i) assert(out[i] == (uint8_t)(pass + i + 1));
        assert(CDC_Read_FS(out, sizeof(out), &epoch) == 0);
    }
    old_epoch = epoch;
    /* Fill exactly to capacity; the next packet must invalidate the whole stream. */
    for (i = 0; i < CDC_RX_QUEUE_SIZE / sizeof(block); ++i) {
        n = sizeof(block); USBD_Interface_fops_FS.Receive(block, &n);
    }
    n = 1; USBD_Interface_fops_FS.Receive(block, &n);
    assert(cdc_link_debug.rx_overflows == 1);
    assert(cdc_link_debug.rx_dropped_bytes == CDC_RX_QUEUE_SIZE + 1);
    assert(CDC_Read_FS(out, sizeof(out), &epoch) == 0 && epoch != old_epoch);
    n = APP_RX_DATA_SIZE + 1;
    USBD_Interface_fops_FS.Receive(block, &n); /* Reject without reading past block. */
    assert(cdc_link_debug.rx_overflows == 2);
    n = 1; block[0] = 0xa5; USBD_Interface_fops_FS.Receive(block, &n);
    assert(CDC_Read_FS(out, sizeof(out), &epoch) == 1 && out[0] == 0xa5);
    old_epoch = epoch;
    USBD_Interface_fops_FS.Receive(block, &n);
    USBD_Interface_fops_FS.DeInit();
    assert(CDC_Read_FS(out, sizeof(out), &epoch) == 0 && epoch != old_epoch);
    old_epoch = epoch;
    USBD_Interface_fops_FS.Init();
    assert(CDC_Read_FS(out, sizeof(out), &epoch) == 0 && epoch != old_epoch);
    assert(test_primask == 0);
    puts("PASS: CDC TX ownership/busy/disconnect, line coding, RX wrap/overflow/reconnect");
    return 0;
}
