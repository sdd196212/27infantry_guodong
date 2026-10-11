#ifndef CHASSIS_POWER_MODEL_H
#define CHASSIS_POWER_MODEL_H

#include <stdint.h>

/* 纯 C 四轮模型，不依赖 HAL、RTOS 或裁判协议。所有功率均为模型估计值。 */
#define CHASSIS_POWER_WHEELS 4U
#define CHASSIS_POWER_LIMITED    (1U << 0)
#define CHASSIS_POWER_INFEASIBLE (1U << 1)
#define CHASSIS_POWER_INVALID    (1U << 2)

typedef struct {
    float torque_per_can; /* 输出轴 Nm / CAN 电流单位 */
    float k1;             /* W / (rad/s)，转速损耗 */
    float k2;             /* W / Nm^2，转矩平方损耗；必须大于零 */
    float k3;             /* 四轮合计静态损耗 W */
    float error_low;      /* 总速度误差低于此值时只按功率需求分配，rad/s */
    float error_high;     /* 总速度误差高于此值时只按速度误差分配，rad/s */
} chassis_power_model_config_t;

typedef struct {
    float current;       /* 速度 PID 要求的 CAN 电流指令 */
    float omega_rad_s;   /* 减速箱输出轴实际角速度 */
    float target_rad_s;  /* 同一输出轴目标角速度 */
    float current_limit; /* 电流指令绝对上限，非负 */
} chassis_power_motor_t;

typedef struct {
    float current[CHASSIS_POWER_WHEELS];
    float power_before_w; /* 对电流做硬限幅后，四轮正功率之和 */
    float power_after_w;
    uint32_t flags;
} chassis_power_model_result_t;

/* 只减小原电流幅值，不反向，也不借用其他轮的负功率作为预算。
 * INVALID：输入不合法，输出清零。INFEASIBLE：在上述约束下无法满足预算，
 * 已取可达到的最小模型功率；不能将该状态解释为功率限制已满足。 */
void chassis_power_model_limit(const chassis_power_model_config_t *config,
                               const chassis_power_motor_t motors[CHASSIS_POWER_WHEELS],
                               float budget_w, chassis_power_model_result_t *result);
#endif
