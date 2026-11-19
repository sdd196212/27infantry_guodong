#ifndef YAW_SMC_FOLLOW_H
#define YAW_SMC_FOLLOW_H

#include "struct_typedef.h"

#define YAW_SMC_FOLLOW_WAVEFORM_SINE   0U
#define YAW_SMC_FOLLOW_WAVEFORM_SQUARE 1U

typedef struct
{
  fp32 frequency_hz;
  fp32 amplitude_rad;
  fp32 center_rad;
  uint32_t start_ms;
  bool_t active;
  uint8_t waveform;
} yaw_smc_follow_t;

void yaw_smc_follow_init(yaw_smc_follow_t *state,
                         fp32 frequency_hz,
                         fp32 amplitude_rad,
                         uint8_t waveform);
bool_t yaw_smc_follow_update(yaw_smc_follow_t *state,
                             bool_t enabled,
                             uint32_t now_ms,
                             fp32 measured_angle_rad,
                             fp32 *target_angle_rad);

#endif
