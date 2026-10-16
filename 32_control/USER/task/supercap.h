#ifndef SUPERCAP_H
#define SUPERCAP_H
#include <stdint.h>

/* 群星 RM2025 Plus，CAN1，标准数据帧。不是 Lite 的充放电命令。 */
#define SUPERCAP_TX_ID 0x001U
#define SUPERCAP_RX_ID 0x100U
#define SUPERCAP_ENABLE 1U
#define SUPERCAP_BOOST_ENABLE 1U
#define SUPERCAP_BOOST_W 50.0f
#define SUPERCAP_TX_PERIOD_MS 10U
#define SUPERCAP_RX_TIMEOUT_MS 100U
#define SUPERCAP_TX_TIMEOUT_MS 100U
#define SUPERCAP_ENABLE_SETTLE_MS 20U

typedef struct {
    uint32_t received_ms;
    uint32_t age_ms;
    uint8_t online;
    uint8_t available;
    uint8_t state; /* 原始状态码，仅作诊断；以 available 判定保护状态。 */
    uint8_t energy_percent;
    uint16_t motor_power_w;
    uint16_t chassis_power_w;
    float battery_voltage_v;
} supercap_feedback_t;

typedef struct {
    supercap_feedback_t feedback;
    uint32_t tx_ok_count, tx_fail_count;
    uint8_t command_enable, command_limit_w;
    uint8_t boost_requested;
    float boost_w;
} supercap_debug_t;
extern volatile supercap_debug_t supercap_debug;

/* init/service/boost/get_feedback 仅任务调用；receive 仅 CAN1 接收中断调用。 */
void supercap_init(void);
void supercap_receive(const uint8_t *data, uint8_t length, uint32_t now_ms);
void supercap_get_feedback(uint32_t now_ms, supercap_feedback_t *out);
void supercap_service(uint32_t now_ms, uint8_t referee_valid,
                      uint16_t referee_limit_w, uint8_t boost_requested);
float supercap_boost_w(uint32_t now_ms, uint8_t status_valid,
                      uint8_t buffer_valid, uint16_t referee_limit_w);
/* HAL 适配在 CAN_receive.c；1 表示成功提交邮箱，不代表设备已确认。 */
uint8_t CAN_cmd_supercap(const uint8_t data[8]);
#endif
