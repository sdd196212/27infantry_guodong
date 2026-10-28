/**
 * @file slew_rate_limiter.h
 * @brief 输出斜率限制（slew rate limit）：限制每个控制周期命令的最大变化量。
 *
 * 移植自 YAW_LQR_Controller 工程 yaw_auto_lqr_eso_controller.c 里的力矩斜率限制：
 *   max_delta = max_rate * dt_s;
 *   out = clamp(target, last - max_delta, last + max_delta);
 *   last = out;
 * max_rate <= 0 或 dt_s <= 0 时不做限制，直接透传目标值。
 */
#ifndef SLEW_RATE_LIMITER_H
#define SLEW_RATE_LIMITER_H

#include "struct_typedef.h"

typedef struct
{
  fp32 last;     // 上一周期输出
  fp32 max_rate; // 每秒最大变化量，<=0 表示不限制
  fp32 dt_s;     // 控制周期，单位 s
} slew_rate_limiter_t;

/**
 * @brief          初始化斜率限制器，last 清零。
 * @param[in,out]  limiter: 限制器指针
 * @param[in]      max_rate: 每秒最大变化量，<=0 表示不限制
 * @param[in]      dt_s: 控制周期，单位 s，<=0 表示不限制
 * @retval         none
 */
void slew_rate_limiter_init(slew_rate_limiter_t *limiter, fp32 max_rate, fp32 dt_s);

/**
 * @brief          把限制器输出直接置为指定值（模式切换、输出归零时用）。
 * @param[in,out]  limiter: 限制器指针
 * @param[in]      value: 新的上一周期输出
 * @retval         none
 */
void slew_rate_limiter_reset(slew_rate_limiter_t *limiter, fp32 value);

/**
 * @brief          用斜率限制把目标值过渡到本周期输出。
 * @param[in,out]  limiter: 限制器指针
 * @param[in]      target: 目标值
 * @retval         本周期输出值；limiter 为空时直接返回 target
 */
fp32 slew_rate_limiter_update(slew_rate_limiter_t *limiter, fp32 target);

#endif
