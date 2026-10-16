/*
 * 协议来源：桂林理工大学群星战队 RM2025 Plus 使用手册及示例库。
 * https://bbs.robomaster.com/article/715177?source=4 (文章 CC BY 4.0)
 * 本文件独立实现；Plus 预留字节全置零，不使用 Lite 的 Charge/ChargePower。
 */
#include "supercap.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static volatile supercap_feedback_t feedback;
static volatile uint8_t feedback_seen;
static uint32_t last_attempt_ms, last_success_ms, enabled_since_ms, request_ms;
static uint8_t attempted, tx_ok, sent_enable, sent_limit, boost_request;
volatile supercap_debug_t supercap_debug;

void supercap_init(void)
{
    taskENTER_CRITICAL();
    memset((void *)&feedback, 0, sizeof(feedback));
    feedback_seen = 0;
    taskEXIT_CRITICAL();
    attempted = tx_ok = sent_enable = sent_limit = boost_request = 0;
    last_attempt_ms = last_success_ms = enabled_since_ms = request_ms = 0;
    memset((void *)&supercap_debug, 0, sizeof(supercap_debug));
}

void supercap_receive(const uint8_t *data, uint8_t length, uint32_t now_ms)
{
    supercap_feedback_t sample = {0};
    if (data == 0 || length != 8 || data[0] > 1 || data[2] > 100) return;
    sample.received_ms = now_ms;
    sample.available = data[0];
    sample.state = data[1];
    sample.energy_percent = data[2];
    sample.motor_power_w = (uint16_t)data[3] * 2U;
    sample.battery_voltage_v = data[4] * 0.1f;
    sample.chassis_power_w = data[5];
    feedback = sample;
    feedback_seen = 1;
}

void supercap_get_feedback(uint32_t now_ms, supercap_feedback_t *out)
{
    uint8_t seen;
    if (out == 0) return;
    taskENTER_CRITICAL();
    *out = feedback;
    seen = feedback_seen;
    taskEXIT_CRITICAL();
    out->age_ms = seen ? (uint32_t)(now_ms - out->received_ms) : UINT32_MAX;
    out->online = seen && out->age_ms <= SUPERCAP_RX_TIMEOUT_MS;
    if (!out->online) out->available = 0;
}

void supercap_service(uint32_t now_ms, uint8_t referee_valid,
                      uint16_t referee_limit_w, uint8_t boost_requested)
{
    uint8_t data[8] = {0};
    supercap_feedback_t sample;
    /* 一字节上限不能截断回绕。超出协议量程则失能并阻止加功率。 */
    data[0] = SUPERCAP_ENABLE && referee_valid &&
              referee_limit_w > 0 && referee_limit_w <= 255;
    data[2] = referee_valid ? (uint8_t)(referee_limit_w > 255 ? 255 : referee_limit_w) : 0;
    boost_request = boost_requested && data[0];
    request_ms = now_ms;
    supercap_debug.boost_requested = boost_request;
    supercap_debug.command_enable = data[0];
    supercap_debug.command_limit_w = data[2];
    supercap_get_feedback(now_ms, &sample);
    supercap_debug.feedback = sample;
    supercap_debug.boost_w = 0.0f;
    /* 命令变化立即发送；周期发送与失败重试最多100Hz，不忙等邮箱。 */
    if (attempted && data[0] == sent_enable && data[2] == sent_limit &&
        (uint32_t)(now_ms-last_attempt_ms) < SUPERCAP_TX_PERIOD_MS) return;
    attempted = 1;
    last_attempt_ms = now_ms;
    if (!sent_enable && data[0]) enabled_since_ms = now_ms;
    sent_enable = data[0];
    sent_limit = data[2];
    tx_ok = CAN_cmd_supercap(data);
    if (tx_ok) {
        last_success_ms = now_ms;
        supercap_debug.tx_ok_count++;
    } else {
        supercap_debug.tx_fail_count++;
    }
}

float supercap_boost_w(uint32_t now_ms, uint8_t status_valid,
                      uint8_t buffer_valid, uint16_t referee_limit_w)
{
    supercap_feedback_t sample;
    float extra = 0.0f;
    supercap_get_feedback(now_ms, &sample);
    if (SUPERCAP_BOOST_ENABLE && SUPERCAP_ENABLE && boost_request &&
        status_valid && buffer_valid && referee_limit_w > 0 &&
        referee_limit_w <= 255 && sent_limit == referee_limit_w &&
        sent_enable && tx_ok && sample.online && sample.available &&
        (uint32_t)(now_ms-last_success_ms) <= SUPERCAP_TX_TIMEOUT_MS &&
        (uint32_t)(now_ms-request_ms) <= SUPERCAP_TX_TIMEOUT_MS &&
        (uint32_t)(now_ms-enabled_since_ms) >= SUPERCAP_ENABLE_SETTLE_MS &&
        sample.age_ms <= (uint32_t)(now_ms-enabled_since_ms))
        extra = SUPERCAP_BOOST_W > 0.0f ? SUPERCAP_BOOST_W : 0.0f;
    supercap_debug.boost_w = extra;
    return extra;
}
