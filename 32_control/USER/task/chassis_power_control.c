/**
 * @file chassis_power_control.c
 * @brief 固定模型功率限制：现有四轮速度 PID -> 功率分配 -> CAN 电流。
 * 算法参考 RM2024-PowerModule 的模型与误差混合分配思想，独立以 C 实现；
 * 不使用其 C++ 设备框架、RLS 或2024等级表；Plus额外预算独立判断。
 */
#include "chassis_power_control.h"
#include "referee.h"
#include "detect_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "supercap.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

volatile chassis_power_debug_t chassis_power_debug;
/* 只复制 UI 需要的三个标量，避免读取正在更新的 Watch 诊断结构。 */
static float estimate_w;
static uint32_t estimate_ms;
static uint8_t estimate_valid;

void chassis_power_invalidate_estimate(void)
{
    taskENTER_CRITICAL();
    estimate_valid = 0;
    taskEXIT_CRITICAL();
}

uint8_t chassis_power_get_estimate(uint32_t now_ms, float *power_w)
{
    uint8_t valid;
    if (power_w == NULL) return 0;
    taskENTER_CRITICAL();
    valid = estimate_valid && (uint32_t)(now_ms - estimate_ms) <= CHASSIS_POWER_ESTIMATE_TIMEOUT_MS;
    *power_w = valid ? estimate_w : 0.0f;
    taskEXIT_CRITICAL();
    return valid;
}
static float last_referee_budget_w = CHASSIS_POWER_OFFLINE_W;
static const chassis_power_model_config_t model = {
    CHASSIS_POWER_CURRENT_A_PER_CAN * CHASSIS_POWER_TORQUE_NM_PER_A,
    CHASSIS_POWER_MODEL_K1, CHASSIS_POWER_MODEL_K2, CHASSIS_POWER_MODEL_K3,
    CHASSIS_POWER_ERROR_LOW_RAD_S, CHASSIS_POWER_ERROR_HIGH_RAD_S
};

void chassis_power_control_init(void)
{
    chassis_power_invalidate_estimate();
    last_referee_budget_w = CHASSIS_POWER_OFFLINE_W;
    memset((void *)&chassis_power_debug, 0, sizeof(chassis_power_debug));
}

void chassis_power_control(chassis_move_t *chassis)
{
    referee_telemetry_t telemetry;
    chassis_power_debug_t debug = {0};
    chassis_power_motor_t motors[4];
    chassis_power_model_result_t result;
    unsigned i;

    if (chassis == NULL)
    {
        chassis_power_invalidate_estimate();
        debug.flags = CHASSIS_POWER_INVALID;
        chassis_power_debug = debug;
        return;
    }

    /* 一次读取一致的协议快照，不能把任意 UART 字节到达当作裁判在线。
     * 当前协议没有实测底盘功率，因此不读 chassis_power_w，不做 RLS。 */
    referee_get_telemetry(&telemetry);
    debug.referee_limit_w = telemetry.chassis_power_limit_w;
    debug.buffer_energy_j = telemetry.buffer_energy_j;
    if (telemetry.status_valid)
        last_referee_budget_w = telemetry.chassis_power_limit_w * CHASSIS_POWER_LIMIT_MARGIN;
    else
        debug.flags |= CHASSIS_POWER_REFEREE_STALE;
    if (!telemetry.heat_valid) debug.flags |= CHASSIS_POWER_BUFFER_STALE;

    if (telemetry.status_valid && telemetry.heat_valid)
    {
        float deficit_j = fmaxf(CHASSIS_POWER_BUFFER_TARGET_J - telemetry.buffer_energy_j, 0.0f);
        float reduction_w = CHASSIS_POWER_BUFFER_KP_W_J * deficit_j;
        reduction_w = fminf(reduction_w,
                            last_referee_budget_w * CHASSIS_POWER_BUFFER_MAX_REDUCTION_RATIO);
        debug.budget_w = fmaxf(last_referee_budget_w - reduction_w, 0.0f);
    }
    else
    {
        /* 断联不能比最近有效预算更宽松；收到有效的零功率上限也不能
         * 被误判为“无数据”而回退到 35W。重新初始化才清除该历史值。 */
        debug.budget_w = fminf(CHASSIS_POWER_OFFLINE_W, last_referee_budget_w);
    }

    /* 只增加电机侧预算，发送给Plus的功率上限仍是原始裁判上限。 */
    debug.supercap_boost_w = supercap_boost_w(telemetry.now_ms,
        telemetry.status_valid, telemetry.heat_valid, telemetry.chassis_power_limit_w);
    debug.budget_w += debug.supercap_boost_w;

    for (i = 0; i < 4; ++i)
    {
        const chassis_motor_t *wheel = &chassis->motor_chassis[i];
        if (toe_is_error((uint8_t)(CHASSIS_MOTOR1_TOE + i)))
            debug.flags |= CHASSIS_POWER_MOTOR_OFFLINE;
        if (wheel->chassis_motor_measure == NULL || !isfinite(chassis->motor_speed_pid[i].max_out) ||
            chassis->motor_speed_pid[i].max_out < 0.0f)
        {
            debug.flags |= CHASSIS_POWER_INVALID;
            continue;
        }
        /* 反馈 RPM 是电机轴转速。速度 PID 的目标是轮缘 m/s，先利用
         * 现有底盘换算系数还原电机 RPM，再统一转换到输出轴 rad/s。
         * 不改电机方向，不改原速度 PID 的单位或参数。 */
        motors[i].current = chassis->motor_speed_pid[i].out;
        motors[i].current_limit = fminf(chassis->motor_speed_pid[i].max_out, MAX_MOTOR_CAN_CURRENT);
        motors[i].omega_rad_s = wheel->chassis_motor_measure->speed_rpm * CHASSIS_POWER_RPM_TO_OUTPUT_RAD_S;
        motors[i].target_rad_s = wheel->speed_set / CHASSIS_MOTOR_RPM_TO_VECTOR_SEN * CHASSIS_POWER_RPM_TO_OUTPUT_RAD_S;
        debug.requested_current[i] = motors[i].current;
        debug.omega_rad_s[i] = motors[i].omega_rad_s;
        debug.target_rad_s[i] = motors[i].target_rad_s;
    }

    if (debug.flags & (CHASSIS_POWER_INVALID | CHASSIS_POWER_MOTOR_OFFLINE))
    {
        chassis_power_invalidate_estimate();
        /* 有轮子反馈不可用时停止四轮指令，不用过期转速预测功率。 */
        for (i = 0; i < 4; ++i) chassis->motor_speed_pid[i].out = 0.0f;
        chassis_power_debug = debug;
        return;
    }
    chassis_power_model_limit(&model, motors, debug.budget_w, &result);
    debug.flags |= result.flags;
    debug.power_before_w = result.power_before_w;
    debug.power_after_w = result.power_after_w;
    for (i = 0; i < 4; ++i)
    {
        chassis->motor_speed_pid[i].out = result.current[i];
        debug.limited_current[i] = result.current[i];
    }
    chassis_power_debug = debug;
    taskENTER_CRITICAL();
    estimate_w = result.power_after_w;
    estimate_ms = telemetry.now_ms;
    estimate_valid = !(result.flags & CHASSIS_POWER_INVALID) && isfinite(estimate_w) && estimate_w >= 0.0f;
    taskEXIT_CRITICAL();
}
