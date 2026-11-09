#ifndef __CHASSIS_POWER_CONTROL_H
#define __CHASSIS_POWER_CONTROL_H

#include "chassis_task.h"
#include "chassis_power_model.h"

/* M3508/C620 初始换算，沿用本工程旧模型中的 20/16384、0.3、187/3591。
 * 转矩和角速度都定义在减速箱输出轴；更换电机/减速箱必须一起修改。 */
#define CHASSIS_POWER_CURRENT_A_PER_CAN (20.0f / 16384.0f)
#define CHASSIS_POWER_TORQUE_NM_PER_A   0.3f
#define CHASSIS_POWER_GEAR_RATIO        (3591.0f / 187.0f)
#define CHASSIS_POWER_RPM_TO_OUTPUT_RAD_S (0.10471975512f / CHASSIS_POWER_GEAR_RATIO)

/* 固定模型初值，不是本车实测标定结果。
 * k1/k2 参考 RM2024-PowerModule；静态损耗沿用旧代码每轮 4.081W。
 * 新模型用 |omega| 项，不能把旧模型 rpm^2 的系数直接复制过来。 */
#define CHASSIS_POWER_MODEL_K1 0.22f
#define CHASSIS_POWER_MODEL_K2 1.2f
#define CHASSIS_POWER_MODEL_K3 (4.0f * 4.081f)
#define CHASSIS_POWER_ERROR_LOW_RAD_S  15.0f
#define CHASSIS_POWER_ERROR_HIGH_RAD_S 20.0f

/* 基础预算由裁判缓冲收紧；Plus可用时由supercap模块提供额外预算。 */
#define CHASSIS_POWER_LIMIT_MARGIN    0.90f
#define CHASSIS_POWER_BUFFER_TARGET_J 50.0f
#define CHASSIS_POWER_BUFFER_KP_W_J   2.0f
#define CHASSIS_POWER_BUFFER_MAX_REDUCTION_RATIO 0.20f
#define CHASSIS_POWER_OFFLINE_W       200.0f

#define CHASSIS_POWER_REFEREE_STALE (1U << 3)
#define CHASSIS_POWER_BUFFER_STALE  (1U << 4)
#define CHASSIS_POWER_MOTOR_OFFLINE (1U << 5)

/* Keil Watch 观察用；仅底盘任务写入。功率为模型估计，不是裁判实测功率。
 * RAW 无力分支不运行本控制器，此时保留最后一次闭环诊断值。 */
typedef struct {
    float referee_limit_w;
    float buffer_energy_j;
    float budget_w;
    float supercap_boost_w;
    float power_before_w;
    float power_after_w;
    float requested_current[4];
    float limited_current[4];
    float omega_rad_s[4];
    float target_rad_s[4];
    uint32_t flags;
} chassis_power_debug_t;

extern volatile chassis_power_debug_t chassis_power_debug;
#define CHASSIS_POWER_ESTIMATE_TIMEOUT_MS 100U
/* UI 专用快照：限流后指令对应的模型功率，非实测功率；无效时写入 0 并返回 0。 */
uint8_t chassis_power_get_estimate(uint32_t now_ms, float *power_w);
/* RAW 分支不运行模型，必须立即撤销上次估计的有效性。 */
void chassis_power_invalidate_estimate(void);
void chassis_power_control_init(void);
/* 在四轮速度 PID 后调用：仅更新 PID.out，不修改积分状态、运动学或 CAN ID。 */
void chassis_power_control(chassis_move_t *chassis);
#endif
