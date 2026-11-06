#ifndef CHASSIS_TEST_ARM_MATH_H
#define CHASSIS_TEST_ARM_MATH_H
/* Prevent the embedded CMSIS header in user_lib.c's own directory on host. */
#define _ARM_MATH_H
#include <math.h>
#define PI 3.14159265358979323846f
static inline float arm_sin_f32(float x) { return sinf(x); }
static inline float arm_cos_f32(float x) { return cosf(x); }
#endif
