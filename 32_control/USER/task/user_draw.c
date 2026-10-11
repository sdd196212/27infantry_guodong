#include "user_c.h"
#include "ui_app.h"
#include "user_draw.h"
#include "referee.h"
#include "chassis_power_control.h"

/* B键未被当前控制逻辑占用，按下沿请求重新绘制全部元素。 */
#define UI_REDRAW_KEY KEY_PRESSED_OFFSET_B
static uint8_t redraw_pending;

void ui_request_redraw(void)
{
    taskENTER_CRITICAL();
    redraw_pending = 1;
    taskEXIT_CRITICAL();
}

void draw_UI_task(void const *argument)
{
    uint16_t last_keys = 0;
    ui_status_t status;
    (void)argument;
    ui_app_init();
    for (;;)
    {
        uint16_t keys;
        /* 接收任务是数据写入者；快照函数只在短临界区内读取状态。 */
        referee_get_ui_status(&status);
        taskENTER_CRITICAL();
        /* 2026 裁判协议没有实测功率，使用限流后的模型估计，界面标注 EST。
         * 分母继续使用裁判功率上限，不能换成缓冲能量收紧后的内部预算。 */
        if (!status.power_valid)
        {
            status.power_estimated = 1;
            /* 与读取快照处于同一临界区，防止任务抢占后时间戳落后于新样本。 */
            status.power_valid = chassis_power_get_estimate(HAL_GetTick(), &status.power);
        }
        status.aim_enabled = key_content.aiming_mode;
        keys = get_remote_control_point()->key.v;
        status.redraw = redraw_pending;
        redraw_pending = 0;
        taskEXIT_CRITICAL();
        if (!toe_is_error(DBUS_TOE) && (keys & UI_REDRAW_KEY) && !(last_keys & UI_REDRAW_KEY))
            status.redraw = 1;
        last_keys = keys;
        /* 发送与限频只能在任务中执行，不能放进临界区或运动控制循环。 */
        ui_app_step(&status);
        osDelay(20);
    }
}
