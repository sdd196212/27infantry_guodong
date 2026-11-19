#include "yaw_smc_follow.h"

#include <math.h>
#include <string.h>

#define YAW_SMC_FOLLOW_PI       3.14159265358979323846f
#define YAW_SMC_FOLLOW_TWO_PI   (2.0f * YAW_SMC_FOLLOW_PI)
#define YAW_SMC_FOLLOW_DEFAULT_FREQUENCY_HZ 3.0f
#define YAW_SMC_FOLLOW_DEFAULT_AMPLITUDE_RAD 0.3490658504f

static fp32 yaw_smc_follow_wrap_rad(fp32 angle_rad)
{
  while (angle_rad > YAW_SMC_FOLLOW_PI) angle_rad -= YAW_SMC_FOLLOW_TWO_PI;
  while (angle_rad < -YAW_SMC_FOLLOW_PI) angle_rad += YAW_SMC_FOLLOW_TWO_PI;
  return angle_rad;
}

static bool_t yaw_smc_follow_finite(fp32 value)
{
  return (bool_t)((value == value) && (fabsf(value) < 1.0e20f));
}

void yaw_smc_follow_init(yaw_smc_follow_t *state,
                         fp32 frequency_hz,
                         fp32 amplitude_rad,
                         uint8_t waveform)
{
  if (state == NULL) return;
  (void)memset(state, 0, sizeof(*state));
  state->waveform = waveform;
  state->frequency_hz = yaw_smc_follow_finite(frequency_hz) && frequency_hz > 0.0f
                            ? frequency_hz : YAW_SMC_FOLLOW_DEFAULT_FREQUENCY_HZ;
  state->amplitude_rad = yaw_smc_follow_finite(amplitude_rad) && amplitude_rad >= 0.0f
                             ? amplitude_rad : YAW_SMC_FOLLOW_DEFAULT_AMPLITUDE_RAD;
}

bool_t yaw_smc_follow_update(yaw_smc_follow_t *state,
                             bool_t enabled,
                             uint32_t now_ms,
                             fp32 measured_angle_rad,
                             fp32 *target_angle_rad)
{
  fp32 elapsed_s;
  fp32 phase;
  fp32 wave;

  if (state == NULL || target_angle_rad == NULL ||
      !yaw_smc_follow_finite(measured_angle_rad))
  {
    return 0U;
  }

  if (!enabled)
  {
    state->active = 0U;
    *target_angle_rad = measured_angle_rad;
    return 0U;
  }

  if (!state->active)
  {
    state->active = 1U;
    state->center_rad = measured_angle_rad;
    state->start_ms = now_ms;
    *target_angle_rad = measured_angle_rad;
    return 1U;
  }

  elapsed_s = (fp32)(now_ms - state->start_ms) * 0.001f;
  phase = fmodf(state->frequency_hz * elapsed_s, 1.0f);
  if (state->waveform == YAW_SMC_FOLLOW_WAVEFORM_SQUARE)
  {
    wave = phase < 0.5f ? 1.0f : -1.0f;
  }
  else
  {
    wave = sinf(YAW_SMC_FOLLOW_TWO_PI * phase);
  }
  *target_angle_rad = yaw_smc_follow_wrap_rad(
      state->center_rad + state->amplitude_rad * wave);
  return 1U;
}
