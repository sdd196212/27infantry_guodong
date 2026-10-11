#include "shoot_heat_control.h"
#include <math.h>
#include <string.h>

static float clampf(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}

void shoot_heat_control_init(shoot_heat_control_t *control)
{
    if (control != NULL) memset(control, 0, sizeof(*control));
}

void shoot_heat_control_reset(shoot_heat_control_t *control)
{
    if (control != NULL) control->active = 0;
}

void shoot_heat_control_update(shoot_heat_control_t *control,
                               const shoot_heat_telemetry_t *telemetry,
                               uint32_t now_ms,
                               uint8_t fire_requested,
                               shoot_heat_command_t *command)
{
    float remaining, usable, cooling, stable_speed;
    uint32_t elapsed;
    if (command == NULL) return;
    memset(command, 0, sizeof(*command));
    command->phase = SHOOT_HEAT_PHASE_IDLE;
    if (control == NULL || telemetry == NULL || !fire_requested ||
        !telemetry->status_valid || !telemetry->heat_valid || telemetry->heat_limit == 0 ||
        telemetry->heat > telemetry->heat_limit) {
        if (control != NULL) control->active = 0;
        return;
    }
    remaining = (float)telemetry->heat_limit - (float)telemetry->heat;
    command->remaining_heat = remaining;
    if (remaining <= SHOOT_HEAT_MARGIN) {
        control->active = 0;
        return;
    }
    if (!control->active) {
        control->active = 1;
        control->start_ms = now_ms;
    }
    cooling = (float)telemetry->cooling_per_second;
    usable = fmaxf(remaining - SHOOT_HEAT_MARGIN, 0.0f);
    command->high_rate_time_ms = (uint32_t)clampf((usable + 2.0f * cooling) * 10.0f,
                                                  (float)SHOOT_HEAT_TIME_MIN_MS,
                                                  (float)SHOOT_HEAT_TIME_MAX_MS);
    elapsed = now_ms - control->start_ms;
    if (elapsed < command->high_rate_time_ms) {
        command->phase = SHOOT_HEAT_PHASE_HIGH;
        command->trigger_speed_abs = SHOOT_HEAT_HIGH_SPEED_RPM;
    } else {
        stable_speed = cooling / SHOOT_HEAT_PER_BULLET * SHOOT_HEAT_SHOTS_PER_REV * 60.0f;
        command->phase = SHOOT_HEAT_PHASE_STABLE;
        command->trigger_speed_abs = clampf(stable_speed, SHOOT_HEAT_MIN_SPEED_RPM,
                                            SHOOT_HEAT_MAX_SPEED_RPM);
    }
    command->allow_fire = isfinite(command->trigger_speed_abs) && command->trigger_speed_abs > 0.0f;
}
