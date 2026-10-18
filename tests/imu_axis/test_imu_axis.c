#include <math.h>
#include <stdio.h>

#include "imu_axis_map.h"

static unsigned failures;

#define CHECK(condition) do { \
  if (!(condition)) { \
    printf("FAIL line %d: %s\n", __LINE__, #condition); \
    ++failures; \
  } \
} while (0)

static void check_vec(const float actual[3], const float expected[3])
{
  CHECK(fabsf(actual[0] - expected[0]) < 0.000001f);
  CHECK(fabsf(actual[1] - expected[1]) < 0.000001f);
  CHECK(fabsf(actual[2] - expected[2]) < 0.000001f);
}

static void test_new_sensor_mount_is_identity(void)
{
  const float bmi_matrix[3][3] = {IMU_BOARD_INSTALL_SPIN_MATRIX};
  const float magnetometer_matrix[3][3] = {IMU_BOARD_INSTALL_SPIN_MATRIX};
  const float x[3] = {1.0f, 0.0f, 0.0f};
  const float y[3] = {0.0f, 1.0f, 0.0f};
  const float z[3] = {0.0f, 0.0f, 1.0f};
  float mapped[3];

  CHECK(bmi_matrix[0][0] == 1.0f && bmi_matrix[1][1] == 1.0f && bmi_matrix[2][2] == 1.0f);
  CHECK(magnetometer_matrix[0][0] == bmi_matrix[0][0] &&
        magnetometer_matrix[1][1] == bmi_matrix[1][1] &&
        magnetometer_matrix[2][2] == bmi_matrix[2][2]);

  imu_board_axis_map(x, mapped);
  check_vec(mapped, x);
  imu_board_axis_map(y, mapped);
  check_vec(mapped, y);
  imu_board_axis_map(z, mapped);
  check_vec(mapped, z);
}

int main(void)
{
  test_new_sensor_mount_is_identity();
  printf("IMU and magnetometer axis mapping tests: %u failure(s)\n", failures);
  return failures ? 1 : 0;
}
