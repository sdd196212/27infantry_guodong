#include <stdio.h>
#include "gimbal_cali_gyro.h"

static unsigned failures;

#define CHECK(condition, message) do { \
  if (!(condition)) { \
    printf("FAIL line %d: %s\n", __LINE__, (message)); \
    ++failures; \
  } \
} while (0)

static void test_stall_detection_uses_gyro_magnitude(void)
{
  CHECK(!gimbal_cali_gyro_is_stopped(0.5f, 0.1f),
        "positive angular velocity above the limit is movement");
  CHECK(!gimbal_cali_gyro_is_stopped(-0.5f, 0.1f),
        "negative angular velocity below the signed limit is still movement");
  CHECK(gimbal_cali_gyro_is_stopped(0.05f, 0.1f),
        "small positive angular velocity is stopped");
  CHECK(gimbal_cali_gyro_is_stopped(-0.05f, 0.1f),
        "small negative angular velocity is stopped");
  CHECK(!gimbal_cali_gyro_is_stopped(0.1f, 0.1f),
        "the threshold itself is not below the limit");
  CHECK(!gimbal_cali_gyro_is_stopped(-0.1f, 0.1f),
        "the negative threshold itself is not below the limit");
}

int main(void)
{
  test_stall_detection_uses_gyro_magnitude();
  printf("Gimbal calibration gyro tests: %u failure(s)\n", failures);
  return failures ? 1 : 0;
}
