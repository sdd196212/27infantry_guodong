#ifndef UI_PORT_H
#define UI_PORT_H
#include <stdint.h>

/* 每个完整协议包的启动间隔；不是整个场景的刷新间隔。 */
#define UI_PACKET_INTERVAL_MS 100U
#define UI_UART_TIMEOUT_MS 50U
int ui_port_send(const uint8_t *data, uint16_t length);
#endif
