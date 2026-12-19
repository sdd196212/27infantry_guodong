#include "pitch_gravity_ff.h"
#include <float.h>

/* Uncalibrated Nm; fill only physically reachable angles after measurement.
 * Do not sweep the gimbal across this entire reserved numerical range. */
volatile float pitch_gravity_torque_table_nm[PITCH_GRAVITY_POINT_COUNT] = {
    0.0f, /* [ 0] -180 deg */
    0.0f, /* [ 1] -170 deg */
    0.0f, /* [ 2] -160 deg */
    0.0f, /* [ 3] -150 deg */
    0.0f, /* [ 4] -140 deg */
    0.0f, /* [ 5] -130 deg */
    0.0f, /* [ 6] -120 deg */
    0.0f, /* [ 7] -110 deg */
    0.0f, /* [ 8] -100 deg */
    0.0f, /* [ 9]  -90 deg */
    0.0f, /* [10]  -80 deg */
    0.0f, /* [11]  -70 deg */
    0.0f, /* [12]  -60 deg */
    0.0f, /* [13]  -50 deg */
    0.0f, /* [14]  -40 deg */
    0.0f, /* [15]  -30 deg */
    0.0f, /* [16]  -20 deg */
    0.0f, /* [17]  -10 deg */
    0.0f, /* [18]   +0 deg */
    0.0f, /* [19]  +10 deg */
    0.0f, /* [20]  +20 deg */
    0.0f, /* [21]  +30 deg */
    0.0f, /* [22]  +40 deg */
    0.0f, /* [23]  +50 deg */
    0.0f, /* [24]  +60 deg */
    0.0f, /* [25]  +70 deg */
    0.0f, /* [26]  +80 deg */
    0.0f, /* [27]  +90 deg */
    0.0f, /* [28] +100 deg */
    0.0f, /* [29] +110 deg */
    0.0f, /* [30] +120 deg */
    0.0f, /* [31] +130 deg */
    0.0f, /* [32] +140 deg */
    0.0f, /* [33] +150 deg */
    0.0f, /* [34] +160 deg */
    0.0f, /* [35] +170 deg */
    0.0f, /* [36] +180 deg */
};
volatile uint8_t pitch_gravity_enabled = 1U;
volatile float pitch_gravity_gain = 1.0f;
volatile pitch_gravity_debug_t pitch_gravity_debug;

static uint8_t pitch_gravity_finite(float value)
{
    return (uint8_t)(value >= -FLT_MAX && value <= FLT_MAX);
}

float pitch_gravity_lookup_nm(float measured_pitch_rad)
{
    const float min_rad = (float)PITCH_GRAVITY_MIN_DEG / PITCH_GRAVITY_RAD_TO_DEG;
    const float max_rad = (float)PITCH_GRAVITY_MAX_DEG / PITCH_GRAVITY_RAD_TO_DEG;
    float gain, position, weight, lower, upper, torque;
    uint32_t index;

    gain = pitch_gravity_gain;
    if (!pitch_gravity_enabled || !pitch_gravity_finite(measured_pitch_rad) ||
        !pitch_gravity_finite(gain))
        return 0.0f;

    /* Clamp radians before multiplication/index conversion to bound execution
     * even when a finite input is much larger than any physical pitch angle. */
    if (measured_pitch_rad <= min_rad)
        torque = pitch_gravity_torque_table_nm[0];
    else if (measured_pitch_rad >= max_rad)
        torque = pitch_gravity_torque_table_nm[PITCH_GRAVITY_POINT_COUNT - 1U];
    else
    {
        position = (measured_pitch_rad * PITCH_GRAVITY_RAD_TO_DEG -
                    (float)PITCH_GRAVITY_MIN_DEG) / (float)PITCH_GRAVITY_STEP_DEG;
        index = (uint32_t)position;
        /* Rounding immediately below max_rad may produce the last knot. */
        if (index >= PITCH_GRAVITY_POINT_COUNT - 1U)
            torque = pitch_gravity_torque_table_nm[PITCH_GRAVITY_POINT_COUNT - 1U];
        else
        {
            weight = position - (float)index;
            lower = pitch_gravity_torque_table_nm[index];
            upper = pitch_gravity_torque_table_nm[index + 1U];
            if (!pitch_gravity_finite(lower) || !pitch_gravity_finite(upper))
                return 0.0f;
            torque = (1.0f - weight) * lower + weight * upper;
        }
    }
    if (!pitch_gravity_finite(torque)) return 0.0f;
    torque *= gain;
    return pitch_gravity_finite(torque) ? torque : 0.0f;
}
