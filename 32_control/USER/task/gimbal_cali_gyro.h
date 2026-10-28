#ifndef GIMBAL_CALI_GYRO_H
#define GIMBAL_CALI_GYRO_H

#include <math.h>

static __inline int gimbal_cali_gyro_is_stopped(float gyro, float gyro_limit)
{
  return fabsf(gyro) < gyro_limit;
}

#endif
