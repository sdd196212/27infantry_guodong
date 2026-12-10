#include "smc_controller.h"

#include <math.h>
#include <string.h>

static uint8_t smc_finite(fp32 value)
{
  return (uint8_t)((value == value) && (fabsf(value) < 1.0e20f));
}

static fp32 smc_sign(fp32 value)
{
  if (value > 0.0f) return 1.0f;
  if (value < 0.0f) return -1.0f;
  return 0.0f;
}

static fp32 smc_sat(fp32 value)
{
  if (fabsf(value) <= 1.0f) return value;
  return smc_sign(value);
}

static fp32 smc_wrap_angle_deg(fp32 angle_deg)
{
  while (angle_deg > 180.0f) angle_deg -= 360.0f;
  while (angle_deg < -180.0f) angle_deg += 360.0f;
  return angle_deg;
}

void smc_controller_reset(smc_controller_t *controller)
{
  if (controller == NULL) return;
  controller->ref = 0.0f;
  controller->error = 0.0f;
  controller->dref = 0.0f;
  controller->ddref = 0.0f;
  controller->refl = 0.0f;
  controller->s = 0.0f;
  controller->u = 0.0f;
  controller->initialized = 0U;
  controller->explicit_rate = 0U;
}

void smc_controller_init(smc_controller_t *controller)
{
  if (controller == NULL) return;
  (void)memset(controller, 0, sizeof(*controller));
  controller->C = SMC_YAW_C;
  controller->K = SMC_YAW_K;
  controller->error_eps = SMC_YAW_ERROR_EPS;
  controller->u_max = SMC_YAW_U_MAX;
  controller->J = SMC_YAW_J;
  controller->epsilon = SMC_YAW_EPSILON;
}

static fp32 smc_controller_tick_reference_deg(smc_controller_t *controller,
                             fp32 angle_deg, fp32 speed_deg_s, fp32 target_deg, fp32 dt_s,
                             uint8_t explicit_rate, fp32 reference_rate_deg_s)
{
  fp32 target_delta;
  fp32 target_speed;

  if (controller == NULL || !smc_finite(angle_deg) ||
      !smc_finite(speed_deg_s) || !smc_finite(target_deg) ||
      !smc_finite(dt_s) || dt_s <= 0.0f ||
      (explicit_rate && !smc_finite(reference_rate_deg_s)))
  {
    if (controller != NULL) smc_controller_reset(controller);
    return 0.0f;
  }

  if (controller->initialized && controller->explicit_rate != explicit_rate)
      smc_controller_reset(controller);
  controller->explicit_rate = explicit_rate;
  controller->ref = target_deg;
  if (!controller->initialized)
  {
    /* Do not create a derivative kick when SMC is enabled or reset. */
    controller->refl = controller->ref;
    controller->dref = explicit_rate ? reference_rate_deg_s : 0.0f;
    controller->initialized = 1U;
  }

  controller->error = smc_wrap_angle_deg(angle_deg - controller->ref);
  target_delta = smc_wrap_angle_deg(controller->ref - controller->refl);
  target_speed = explicit_rate ? reference_rate_deg_s : target_delta / dt_s;
  controller->ddref = (target_speed - controller->dref) / dt_s;
  controller->dref = target_speed;
  controller->s = controller->C * controller->error +
                  (speed_deg_s - controller->dref);

  if (fabsf(controller->error) < controller->error_eps &&
      (!explicit_rate || fabsf(speed_deg_s - controller->dref) < controller->error_eps))
  {
    controller->u = 0.0f;
    controller->refl = controller->ref;
    /* Keep target derivative history even while the output is in deadband. */
    return controller->u;
  }

  controller->u = controller->J *
                  (controller->ddref - controller->C *
                   (speed_deg_s - controller->dref) -
                   controller->epsilon * smc_sat(controller->s) -
                   controller->K * controller->s);
  if (controller->u > controller->u_max) controller->u = controller->u_max;
  if (controller->u < -controller->u_max) controller->u = -controller->u_max;
  controller->refl = controller->ref;
  return controller->u;
}

fp32 smc_controller_tick_deg(smc_controller_t *controller,
                             fp32 angle_deg, fp32 speed_deg_s, fp32 target_deg, fp32 dt_s)
{
  return smc_controller_tick_reference_deg(controller, angle_deg, speed_deg_s,
                                           target_deg, dt_s, 0U, 0.0f);
}

fp32 smc_yaw_controller_tick_rad(smc_controller_t *controller,
                                  fp32 angle_rad, fp32 speed_rad_s, fp32 target_rad, fp32 dt_s)
{
  if (!smc_finite(angle_rad) || !smc_finite(speed_rad_s) || !smc_finite(target_rad))
  {
    if (controller != NULL) smc_controller_reset(controller);
    return 0.0f;
  }
  return smc_controller_tick_deg(controller,
                                 angle_rad * SMC_YAW_RAD_TO_DEG,
                                 speed_rad_s * SMC_YAW_RAD_TO_DEG,
                                 target_rad * SMC_YAW_RAD_TO_DEG, dt_s);
}

fp32 smc_yaw_controller_tick_rate_rad(smc_controller_t *controller,
                                     fp32 angle_rad, fp32 speed_rad_s, fp32 target_rad,
                                     fp32 target_rate_rad_s, fp32 dt_s)
{
  return smc_controller_tick_reference_deg(controller,
                                           angle_rad * SMC_YAW_RAD_TO_DEG,
                                           speed_rad_s * SMC_YAW_RAD_TO_DEG,
                                           target_rad * SMC_YAW_RAD_TO_DEG, dt_s, 1U,
                                           target_rate_rad_s * SMC_YAW_RAD_TO_DEG);
}
