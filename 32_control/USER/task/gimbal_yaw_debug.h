#ifndef GIMBAL_YAW_DEBUG_H
#define GIMBAL_YAW_DEBUG_H

#include <stdint.h>

/* Read-only diagnostics for the controller. CAN fields describe attempts to
 * queue a frame, not confirmation that the motor received/applied it. */
typedef struct
{
    uint32_t samples;
    uint32_t tick_ms;
    uint32_t loop_dt_ms;
    uint32_t max_loop_dt_ms;
    float angle;
    float angle_set;
    float test_target; /* Unfiltered sine target, rad; compare with angle_set. */
    uint8_t test_active;
    float relative_angle;
    float rate;
    float rate_set;
    float angle_error;
    float pid_current;
    float speed_iout;
    int16_t rc_yaw;
    uint8_t mode;
    int16_t can_current;
    uint32_t can_tx_status;
    uint32_t can_tx_tick_ms;
    uint32_t can_tx_failures;
} gimbal_yaw_debug_t;

extern volatile gimbal_yaw_debug_t gimbal_yaw_debug;

#endif
