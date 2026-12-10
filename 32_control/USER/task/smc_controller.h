#ifndef SMC_CONTROLLER_H
#define SMC_CONTROLLER_H

#include "struct_typedef.h"

#define SMC_YAW_C             6.0f
#define SMC_YAW_K             100.0f
#define SMC_YAW_ERROR_EPS     0.001f
#define SMC_YAW_U_MAX         25000.0f
#define SMC_YAW_J             0.8f
#define SMC_YAW_EPSILON       0.5f
#define SMC_YAW_RAD_TO_DEG    57.29577951308232f

typedef struct
{
  fp32 C;
  fp32 K;
  fp32 error_eps;
  fp32 u_max;
  fp32 J;
  fp32 epsilon;
  fp32 ref;
  fp32 error;
  fp32 dref;   /* Target velocity, deg/s. */
  fp32 ddref;  /* Target acceleration, deg/s^2. */
  fp32 refl;
  fp32 s;
  fp32 u;
  uint8_t initialized;
  uint8_t explicit_rate; /* Reference mode; transitions reset derivative history. */
} smc_controller_t;

void smc_controller_init(smc_controller_t *controller);
void smc_controller_reset(smc_controller_t *controller);
/* dt_s is the measured control period in seconds; invalid periods reset output. */
fp32 smc_controller_tick_deg(smc_controller_t *controller,
                             fp32 angle_deg, fp32 speed_deg_s, fp32 target_deg, fp32 dt_s);
fp32 smc_yaw_controller_tick_rad(smc_controller_t *controller,
                                  fp32 angle_rad, fp32 speed_rad_s, fp32 target_rad, fp32 dt_s);

/* Vision rate is the complete reference velocity, rad/s (not an extra derivative).
 * Acceleration is derived from it; reference-mode transitions avoid derivative kicks. */
fp32 smc_yaw_controller_tick_rate_rad(smc_controller_t *controller,
                                     fp32 angle_rad, fp32 speed_rad_s, fp32 target_rad,
                                     fp32 target_rate_rad_s, fp32 dt_s);

#endif
