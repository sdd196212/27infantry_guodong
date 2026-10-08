#include "ui_app.h"
#include "ui.h"
#include <float.h>

static uint8_t current_id, initialized, creates_remaining, retry_wait;
static uint32_t last_create_ms;

int ui_robot_id_valid(uint8_t robot_id)
{
    return (robot_id >= 3U && robot_id <= 5U) ||
           (robot_id >= 103U && robot_id <= 105U);
}

void ui_app_init(void)
{
    current_id = initialized = creates_remaining = retry_wait = 0;
    last_create_ms = 0;
    ui_self_id = 0;
}

/* NaN、无穷、无效上限显示灰色空条；正常值限制在外框范围内。 */
static void set_bar(ui_interface_line_t *bar, float value, uint16_t limit, int valid)
{
    float ratio;
    if (!valid || limit == 0 || !(value <= FLT_MAX && value >= -FLT_MAX))
    {
        bar->end_x = 100;
        bar->color = 8;
        return;
    }
    ratio = value / limit;
    if (ratio < 0.0f) ratio = 0.0f;
    if (ratio > 1.0f) ratio = 1.0f;
    bar->end_x = 100U + (uint32_t)(120.0f * ratio + 0.5f);
    bar->color = ratio >= 0.9f ? 4U : 2U;
}

static void apply_values(const ui_status_t *status)
{
    set_bar(ui_g_Ungroup_shoot_hot, status->heat, status->heat_limit, status->telemetry_valid);
    set_bar(ui_g_Ungroup_power, status->power, status->power_limit, status->power_valid);
    ui_g_Ungroup_auto_shoot->number = status->aim_enabled ? 1 : 0;
}

void ui_app_step(const ui_status_t *status)
{
    if (!status->status_valid || !ui_robot_id_valid(status->robot_id))
    {
        ui_app_init();
        return;
    }
    if (current_id != status->robot_id || status->redraw)
    {
        current_id = status->robot_id;
        initialized = retry_wait = 0;
        creates_remaining = UI_CREATE_ATTEMPTS;
    }
    ui_self_id = current_id;
    /* 首次新增立即执行；重发与发送失败后的重试间隔至少1秒。 */
    if (creates_remaining && (!retry_wait ||
        (uint32_t)(status->now_ms - last_create_ms) >= UI_REDRAW_INTERVAL_MS))
    {
        last_create_ms = status->now_ms;
        retry_wait = 1;
        ui_prepare_g();
        apply_values(status);
        initialized = (uint8_t)ui_create_g();
        if (initialized)
        {
            creates_remaining--;
            ui_g_Ungroup_shoot_hot_max_send_count = 3;
            ui_g_Ungroup_power_max_send_count = 3;
            ui_g_Ungroup_auto_shoot_max_send_count = 3;
        }
        return;
    }
    if (!initialized) return;
    apply_values(status);
    /* 失败时保留dirty，下次继续；身份失效由发送层和下次快照共同拦截。 */
    (void)ui_update_g();
}
