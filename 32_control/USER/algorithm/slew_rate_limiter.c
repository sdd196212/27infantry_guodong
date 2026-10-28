/**
 * @file slew_rate_limiter.c
 * @brief 输出斜率限制实现。
 */
#include "slew_rate_limiter.h"

#include <stddef.h>

void slew_rate_limiter_init(slew_rate_limiter_t *limiter, fp32 max_rate, fp32 dt_s)
{
  if (limiter == NULL)
  {
    return;
  }

  limiter->last = 0.0f;
  limiter->max_rate = (max_rate > 0.0f) ? max_rate : 0.0f;
  limiter->dt_s = (dt_s > 0.0f) ? dt_s : 0.0f;
}

void slew_rate_limiter_reset(slew_rate_limiter_t *limiter, fp32 value)
{
  if (limiter == NULL)
  {
    return;
  }

  limiter->last = value;
}

fp32 slew_rate_limiter_update(slew_rate_limiter_t *limiter, fp32 target)
{
  fp32 max_delta;
  fp32 delta;

  if (limiter == NULL)
  {
    return target;
  }

  /* 非法目标值（NaN/Inf）时保持上一周期输出，避免把输出带坏。 */
  if (!(target > -1.0e30f && target < 1.0e30f))
  {
    return limiter->last;
  }

  /* 没有配置斜率或控制周期时不做限制。 */
  if (limiter->max_rate <= 0.0f || limiter->dt_s <= 0.0f)
  {
    limiter->last = target;
    return target;
  }

  max_delta = limiter->max_rate * limiter->dt_s;
  delta = target - limiter->last;

  if (delta > max_delta)
  {
    delta = max_delta;
  }
  else if (delta < -max_delta)
  {
    delta = -max_delta;
  }

  limiter->last += delta;
  return limiter->last;
}
