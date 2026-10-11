#include "chassis_power_model.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static float clamp(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}

static float positive(float value) { return value > 0.0f ? value : 0.0f; }

static void invalid_result(chassis_power_model_result_t *result)
{
    memset(result, 0, sizeof(*result));
    result->flags = CHASSIS_POWER_INVALID;
}

void chassis_power_model_limit(const chassis_power_model_config_t *config,
                               const chassis_power_motor_t motors[CHASSIS_POWER_WHEELS],
                               float budget_w, chassis_power_model_result_t *result)
{
    float a[4], b[4], c[4], minimum_alpha[4], minimum_power[4];
    float demand[4], error[4], command[4];
    float minimum_total = 0.0f, demand_total = 0.0f, error_total = 0.0f;
    float confidence, available;
    unsigned i;

    if (result == NULL) return;
    invalid_result(result);
    if (config == NULL || motors == NULL || !isfinite(budget_w) || budget_w < 0.0f) return;
    if (!isfinite(config->torque_per_can) || config->torque_per_can <= 0.0f ||
        !isfinite(config->k1) || config->k1 < 0.0f ||
        !isfinite(config->k2) || config->k2 <= 0.0f ||
        !isfinite(config->k3) || config->k3 < 0.0f ||
        !isfinite(config->error_low) || config->error_low < 0.0f ||
        !isfinite(config->error_high) || config->error_high <= config->error_low) return;
    result->flags = 0;

    for (i = 0; i < CHASSIS_POWER_WHEELS; ++i)
    {
        float torque, requested_power;
        const chassis_power_motor_t *motor = &motors[i];
        if (!isfinite(motor->current) || !isfinite(motor->omega_rad_s) ||
            !isfinite(motor->target_rad_s) || !isfinite(motor->current_limit) || motor->current_limit < 0.0f)
        {
            invalid_result(result);
            return;
        }
        command[i] = clamp(motor->current, -motor->current_limit, motor->current_limit);
        result->current[i] = command[i];
        if (command[i] != motor->current) result->flags |= CHASSIS_POWER_LIMITED;
        torque = command[i] * config->torque_per_can;

        /* 用 alpha 表示原指令的缩放量，限定 0<=alpha<=1：
         * P(alpha)=A*alpha^2+B*alpha+C。约束区间保证不放大、不反向。
         * 对已有制动指令，最低功率点不一定在零电流，不能简单一律清零。 */
        a[i] = config->k2 * torque * torque;
        b[i] = torque * motor->omega_rad_s;
        c[i] = config->k1 * fabsf(motor->omega_rad_s) + config->k3 / 4.0f;
        requested_power = a[i] + b[i] + c[i];
        minimum_alpha[i] = a[i] > 0.0f ? clamp(-b[i] / (2.0f * a[i]), 0.0f, 1.0f) : 0.0f;
        minimum_power[i] = (a[i] * minimum_alpha[i] + b[i]) * minimum_alpha[i] + c[i];
        demand[i] = positive(positive(requested_power) - positive(minimum_power[i]));
        error[i] = demand[i] > 0.0f ? fabsf(motor->target_rad_s - motor->omega_rad_s) : 0.0f;
        result->power_before_w += positive(requested_power);
        minimum_total += positive(minimum_power[i]);
        demand_total += demand[i];
        error_total += error[i];
        if (!isfinite(a[i]) || !isfinite(b[i]) || !isfinite(c[i]) || !isfinite(minimum_power[i]))
        {
            invalid_result(result);
            return;
        }
    }
    if (!isfinite(result->power_before_w) || !isfinite(minimum_total) || !isfinite(demand_total) || !isfinite(error_total))
    {
        invalid_result(result);
        return;
    }
    result->power_after_w = result->power_before_w;
    if (result->power_before_w <= budget_w) return;

    result->flags |= CHASSIS_POWER_LIMITED;
    if (minimum_total > budget_w) result->flags |= CHASSIS_POWER_INFEASIBLE;
    available = positive(budget_w - minimum_total);
    confidence = clamp((error_total - config->error_low) / (config->error_high - config->error_low), 0.0f, 1.0f);
    result->power_after_w = 0.0f;

    for (i = 0; i < CHASSIS_POWER_WHEELS; ++i)
    {
        float alpha = 1.0f;
        if (demand[i] > 0.0f)
        {
            /* 先预留每轮可达到的最低功率，再分配剩余预算。
             * 零速度误差时不计算 0/0；某轮分配超过其需求时只保留原指令，
             * 剩余预算允许不用完，不以放大电流强行消耗功率。 */
            float error_weight = error_total > 0.0f ? error[i] / error_total : 0.0f;
            float weight = confidence * error_weight + (1.0f - confidence) * demand[i] / demand_total;
            float target = positive(minimum_power[i]) + fminf(demand[i], weight * available);
            float difference = positive(target - minimum_power[i]);
            float slope = positive(2.0f * a[i] * minimum_alpha[i] + b[i]);
            float denominator = slope + sqrtf(slope * slope + 4.0f * a[i] * difference);
            /* 在最低点右侧求根，使用有理化形式避免两个接近数相减损失精度。 */
            alpha = minimum_alpha[i];
            if (denominator > 0.0f) alpha += 2.0f * difference / denominator;
            alpha = clamp(alpha, minimum_alpha[i], 1.0f);
        }
        result->current[i] = command[i] * alpha;
        result->power_after_w += positive((a[i] * alpha + b[i]) * alpha + c[i]);
    }
}
