/* Pitch gravity torque lookup. Values are intentionally uncalibrated zeros. */
#ifndef PITCH_GRAVITY_FF_H
#define PITCH_GRAVITY_FF_H

#include <stdint.h>

#define PITCH_GRAVITY_MIN_DEG    (-180)
#define PITCH_GRAVITY_MAX_DEG    180
#define PITCH_GRAVITY_STEP_DEG   10
#define PITCH_GRAVITY_POINT_COUNT \
    ((PITCH_GRAVITY_MAX_DEG - PITCH_GRAVITY_MIN_DEG) / PITCH_GRAVITY_STEP_DEG + 1)
#define PITCH_GRAVITY_RAD_TO_DEG 57.29577951308232f

/* Grid angle = -180 + index*10 deg; index18=0deg, index19=+10deg.
 * Output-shaft Nm in CONTROLLER pitch sign, before the existing PITCH_TURN.
 * Input is measured absolute pitch (INS_ROLL), not encoder-relative/target angle.
 * Edit the source table to persist measurements. Watch edits change RAM only.
 * All entries start at zero; they are NOT measured gravity compensation values. */
extern volatile float pitch_gravity_torque_table_nm[PITCH_GRAVITY_POINT_COUNT];
extern volatile uint8_t pitch_gravity_enabled;
extern volatile float pitch_gravity_gain;

/* Linear interpolation, endpoint clamp. Invalid numeric inputs yield zero.
 * Only the closed-loop torque producer applies this term and total motor limits. */
float pitch_gravity_lookup_nm(float measured_pitch_rad);

/* Last calculated torque command, not a CAN-delivery acknowledgement.
 * active means the LUT is enabled in a closed loop, even when the table is zero.
 * Motor output includes PITCH_TURN and the final total torque limit. */
typedef struct {
    float angle_deg;
    float pid_torque_nm;
    float gravity_torque_nm;
    float motor_torque_nm;
    uint8_t active;
    uint8_t saturated;
} pitch_gravity_debug_t;
extern volatile pitch_gravity_debug_t pitch_gravity_debug;

#endif
