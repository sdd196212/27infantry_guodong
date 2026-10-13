#ifndef SHOOT_HEAT_CONTROL_H
#define SHOOT_HEAT_CONTROL_H

#include <stdint.h>

/* 提前停射余量；不能替代逐发预留及裁判反馈延迟补偿。 */
#define SHOOT_HEAT_MARGIN 10.0f
#define SHOOT_HEAT_PER_BULLET 10.0f
#define SHOOT_HEAT_SHOTS_PER_REV 7.0f
#define SHOOT_HEAT_HIGH_SPEED_RPM 3000.0f
#define SHOOT_HEAT_MIN_SPEED_RPM 300.0f
#define SHOOT_HEAT_MAX_SPEED_RPM 1400.0f
#define SHOOT_HEAT_TIME_MIN_MS 100U
#define SHOOT_HEAT_TIME_MAX_MS 2000U

typedef enum {
    SHOOT_HEAT_PHASE_IDLE = 0,
    SHOOT_HEAT_PHASE_HIGH,
    SHOOT_HEAT_PHASE_STABLE
} shoot_heat_phase_e;

typedef struct {
    uint8_t status_valid;
    uint8_t heat_valid;
    uint16_t heat;
    uint16_t heat_limit;
    uint16_t cooling_per_second;
    uint32_t now_ms;
} shoot_heat_telemetry_t;

typedef struct {
    uint8_t active;
    uint32_t start_ms;
} shoot_heat_control_t;

typedef struct {
    uint8_t allow_fire;
    shoot_heat_phase_e phase;
    float trigger_speed_abs;
    float remaining_heat;
    uint32_t high_rate_time_ms;
} shoot_heat_command_t;

void shoot_heat_control_init(shoot_heat_control_t *control);
void shoot_heat_control_reset(shoot_heat_control_t *control);
void shoot_heat_control_update(shoot_heat_control_t *control,
                               const shoot_heat_telemetry_t *telemetry,
                               uint32_t now_ms,
                               uint8_t fire_requested,
                               shoot_heat_command_t *command);

#endif
