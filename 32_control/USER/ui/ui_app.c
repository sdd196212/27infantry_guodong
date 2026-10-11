#include "ui_app.h"
#include "ui.h"
#include <float.h>
#include <stdio.h>
#include <string.h>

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

/* 文字保留超过 100% 的占比，进度条则钳制在框内。
 * 定长缓冲区每次清零，避免旧文字尾部造成无意义的 dirty 重发。 */
static void set_power_text(const ui_status_t *status, int valid)
{
    ui_interface_string_t *text = ui_g_Ungroup_text_power_value;
    const char *prefix = status->power_estimated ? "EST " : "";
    int length;
    memset(text->string, 0, sizeof(text->string));
    if (valid && status->power_limit)
        length = snprintf(text->string, sizeof(text->string), "%s%.0f%% (%.0f/%uW)",
                          prefix, 100.0 * (double)status->power / status->power_limit,
                          (double)status->power, (unsigned)status->power_limit);
    else if (valid)
        length = snprintf(text->string, sizeof(text->string), "%s-- (%.0f/0W)",
                          prefix, (double)status->power);
    else
        length = -1;
    /* 包括 NaN/Inf、反馈过期及无法用 30 字节显示的异常大数。 */
    if (length < 0 || length >= (int)sizeof(text->string))
    {
        memset(text->string, 0, sizeof(text->string));
        (void)snprintf(text->string, sizeof(text->string), "%s-- (--/%uW)",
                       prefix, (unsigned)status->power_limit);
        ui_g_Ungroup_power->end_x = 100;
        ui_g_Ungroup_power->color = 8;
    }
    text->str_length = (uint32_t)strlen(text->string);
    text->color = ui_g_Ungroup_power->color;
}

static void set_heat_text(const ui_status_t *status, int valid)
{
    ui_interface_string_t *text = ui_g_Ungroup_text_heat_value;
    int length;
    memset(text->string, 0, sizeof(text->string));
    if (valid && status->heat_limit)
        length = snprintf(text->string, sizeof(text->string), "%u%% (%u/%u)",
                          (unsigned)(100U * status->heat / status->heat_limit),
                          (unsigned)status->heat, (unsigned)status->heat_limit);
    else if (valid)
        length = snprintf(text->string, sizeof(text->string), "-- (%u/0)",
                          (unsigned)status->heat);
    else
        length = -1;
    if (length < 0 || length >= (int)sizeof(text->string)) {
        memset(text->string, 0, sizeof(text->string));
        (void)snprintf(text->string, sizeof(text->string), "-- (--/%u)",
                       (unsigned)status->heat_limit);
        ui_g_Ungroup_shoot_hot->end_x = 100;
        ui_g_Ungroup_shoot_hot->color = 8;
    }
    text->str_length = (uint32_t)strlen(text->string);
    text->color = ui_g_Ungroup_shoot_hot->color;
}

static void apply_values(const ui_status_t *status)
{
    int power_valid = status->power_valid && status->power >= 0.0f && status->power <= FLT_MAX;
    set_bar(ui_g_Ungroup_shoot_hot, status->heat, status->heat_limit, status->telemetry_valid);
    set_heat_text(status, status->telemetry_valid);
    set_bar(ui_g_Ungroup_power, status->power, status->power_limit, power_valid);
    set_power_text(status, power_valid);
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
            ui_g_Ungroup_text_power_value_max_send_count = 3;
            ui_g_Ungroup_text_heat_value_max_send_count = 3;
            ui_g_Ungroup_auto_shoot_max_send_count = 3;
        }
        return;
    }
    if (!initialized) return;
    apply_values(status);
    /* 失败时保留dirty，下次继续；身份失效由发送层和下次快照共同拦截。 */
    (void)ui_update_g();
}
