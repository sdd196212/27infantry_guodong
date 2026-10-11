#ifndef UI_APP_H
#define UI_APP_H
#include <stdint.h>

#define UI_REDRAW_INTERVAL_MS 1000U
#define UI_CREATE_ATTEMPTS 3U

/* 一次读取的数据快照。图形对象只由绘图任务修改。 */
typedef struct ui_status {
    uint32_t now_ms;
    uint8_t robot_id;
    uint8_t status_valid;
    uint8_t telemetry_valid;
    uint8_t power_valid; /* 功率来源有效；与热量有效标志独立。 */
    uint8_t power_estimated; /* 1：模型估计（EST）；0：实测。 */
    uint8_t aim_enabled;
    uint8_t redraw;
    uint16_t heat;
    uint16_t heat_limit;
    uint16_t power_limit;
    float power;
} ui_status_t;

int ui_robot_id_valid(uint8_t robot_id);
void ui_app_init(void);
void ui_app_step(const ui_status_t *status);
#endif
