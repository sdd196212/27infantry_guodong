#include "ui_port.h"
#include "ui_app.h"
#include "referee.h"
#include "usart.h"
#include "cmsis_os.h"

static uint32_t last_send_ms;
static uint8_t has_sent;

int ui_port_send(const uint8_t *data, uint16_t length)
{
    ui_status_t status;
    uint32_t elapsed;
    uint16_t sender, receiver;
    if (data == 0 || length < 17U || length > 120U) return 0;
    sender = (uint16_t)(data[9] | ((uint16_t)data[10] << 8));
    receiver = (uint16_t)(data[11] | ((uint16_t)data[12] << 8));
    elapsed = HAL_GetTick() - last_send_ms;
    if (has_sent && elapsed < UI_PACKET_INTERVAL_MS)
        osDelay(UI_PACKET_INTERVAL_MS - elapsed);

    /* 延时期间裁判可能断线/换ID：每包发送前重新核对，禁止使用过期身份。 */
    referee_get_ui_status(&status);
    if (!status.status_valid || !ui_robot_id_valid(status.robot_id) ||
        sender != status.robot_id || receiver != sender + 0x0100U) return 0;
    last_send_ms = HAL_GetTick();
    has_sent = 1;
    /* 仅UI任务使用此TX。返回之前缓冲区发送结束，不会被下一包覆盖。 */
    return HAL_UART_Transmit(&huart6, (uint8_t *)data, length, UI_UART_TIMEOUT_MS) == HAL_OK;
}
