/*
 * slew_rate_limiter 主机测试：验证每周期最大变化量、目标到达、
 * 反向过渡、关闭限制、reset 和非法输入。
 */
#include <math.h>
#include <stdio.h>

#include "slew_rate_limiter.h"

static int failures;

#define CHECK(condition)                                                       \
  do                                                                          \
  {                                                                           \
    if (!(condition))                                                         \
    {                                                                         \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition);             \
      failures++;                                                             \
    }                                                                         \
  } while (0)

static int near_value(fp32 actual, fp32 expected, fp32 tolerance)
{
  return fabsf(actual - expected) <= tolerance;
}

int main(void)
{
  slew_rate_limiter_t limiter;
  unsigned i;

  /* 1. 100 Nm/s、1ms 周期：每周期最多变化 0.1 */
  slew_rate_limiter_init(&limiter, 100.0f, 0.001f);
  CHECK(limiter.last == 0.0f);
  CHECK(near_value(slew_rate_limiter_update(&limiter, 1.5f), 0.1f, 1.0e-6f));

  /* 再走 13 个周期到 1.4 */
  for (i = 0U; i < 13U; ++i)
  {
    (void)slew_rate_limiter_update(&limiter, 1.5f);
  }
  CHECK(near_value(limiter.last, 1.4f, 1.0e-5f));

  /* 第 15 个周期到达目标，之后保持不变 */
  CHECK(near_value(slew_rate_limiter_update(&limiter, 1.5f), 1.5f, 1.0e-6f));
  CHECK(near_value(slew_rate_limiter_update(&limiter, 1.5f), 1.5f, 1.0e-6f));

  /* 2. 反向过渡同样按斜率下降 */
  CHECK(near_value(slew_rate_limiter_update(&limiter, -1.0f), 1.4f, 1.0e-5f));
  CHECK(near_value(slew_rate_limiter_update(&limiter, -1.0f), 1.3f, 1.0e-5f));

  /* 3. 目标变化小于一个周期上限时直接到位 */
  slew_rate_limiter_reset(&limiter, 0.5f);
  CHECK(near_value(slew_rate_limiter_update(&limiter, 0.55f), 0.55f, 1.0e-6f));

  /* 4. max_rate <= 0 或 dt_s <= 0 时不限制 */
  slew_rate_limiter_init(&limiter, 0.0f, 0.001f);
  CHECK(slew_rate_limiter_update(&limiter, 5.0f) == 5.0f);
  slew_rate_limiter_init(&limiter, 100.0f, 0.0f);
  CHECK(slew_rate_limiter_update(&limiter, -7.0f) == -7.0f);

  /* 5. reset 后从新值开始限制 */
  slew_rate_limiter_init(&limiter, 100.0f, 0.001f);
  slew_rate_limiter_reset(&limiter, 0.8f);
  CHECK(near_value(slew_rate_limiter_update(&limiter, 0.0f), 0.7f, 1.0e-6f));

  /* 6. NaN / Inf 目标保持上一周期输出，不破坏限制器状态 */
  slew_rate_limiter_reset(&limiter, 0.7f);
  CHECK(near_value(slew_rate_limiter_update(&limiter, (fp32)NAN), 0.7f, 0.0f));
  CHECK(near_value(slew_rate_limiter_update(&limiter, (fp32)INFINITY), 0.7f, 0.0f));

  /* 7. 空指针直接透传目标值 */
  CHECK(slew_rate_limiter_update(NULL, 3.25f) == 3.25f);

  if (failures != 0)
  {
    printf("%d checks failed\n", failures);
    return 1;
  }

  printf("slew_rate_limiter tests passed\n");
  return 0;
}
