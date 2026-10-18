#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned failures;

#define CHECK(condition, message) do { \
  if (!(condition)) { \
    printf("FAIL line %d: %s\n", __LINE__, (message)); \
    ++failures; \
  } \
} while (0)

static char *read_file(const char *path)
{
  FILE *file = fopen(path, "rb");
  long size;
  char *contents;

  if (file == NULL) {
    return NULL;
  }
  if (fseek(file, 0, SEEK_END) != 0) {
    fclose(file);
    return NULL;
  }
  size = ftell(file);
  if (size < 0 || fseek(file, 0, SEEK_SET) != 0) {
    fclose(file);
    return NULL;
  }
  contents = (char *)malloc((size_t)size + 1U);
  if (contents == NULL) {
    fclose(file);
    return NULL;
  }
  if (fread(contents, 1U, (size_t)size, file) != (size_t)size) {
    free(contents);
    fclose(file);
    return NULL;
  }
  contents[size] = '\0';
  fclose(file);
  return contents;
}

static const char *active_feedback_function(const char *source)
{
  /* 跳过函数前置声明和旧的注释实现，只检查当前生效的函数。 */
  const char *start = strstr(source, "\nstatic void gimbal_feedback_update(gimbal_control_t *feedback_update)\r\n{");
  return start == NULL ? NULL : start;
}

static size_t active_feedback_length(const char *function)
{
  const char *end = strstr(function + 1, "\n/**");
  return end == NULL ? 0U : (size_t)(end - function);
}

static int contains(const char *text, size_t length, const char *needle)
{
  size_t needle_length = strlen(needle);
  size_t i;

  if (needle_length > length) {
    return 0;
  }
  for (i = 0U; i + needle_length <= length; ++i) {
    if (memcmp(text + i, needle, needle_length) == 0) {
      return 1;
    }
  }
  return 0;
}

static void test_pitch_feedback_uses_physical_roll_axis(void)
{
  const char *source = read_file("32_control/USER/task/gimbal_task.c");
  const char *function;
  size_t length;

  CHECK(source != NULL, "读取 gimbal_task.c");
  if (source == NULL) {
    return;
  }

  function = active_feedback_function(source);
  CHECK(function != NULL, "找到当前生效的 gimbal_feedback_update");
  if (function == NULL) {
    free((void *)source);
    return;
  }

  length = active_feedback_length(function);
  CHECK(length > 0U, "截取当前生效的反馈更新函数");
  if (length == 0U) {
    free((void *)source);
    return;
  }

  CHECK(contains(function, length,
                "gimbal_pitch_motor.absolute_angle = -(*(feedback_update->gimbal_INT_angle_point + INS_ROLL_ADDRESS_OFFSET))"),
        "云台机械 pitch 角度必须使用 -INS_ROLL");
  CHECK(contains(function, length,
                "gimbal_pitch_motor.motor_gyro = -(*(feedback_update->gimbal_INT_gyro_point + INS_GYRO_X_ADDRESS_OFFSET))"),
        "云台机械 pitch 角速度必须使用 -INS_GYRO_X");
  CHECK(!contains(function, length, "gimbal_pitch_motor.absolute_angle = *(feedback_update->gimbal_INT_angle_point + INS_PITCH_ADDRESS_OFFSET)"),
        "当前生效函数不能继续使用 INS_PITCH 作为机械 pitch");
  CHECK(!contains(function, length, "gimbal_pitch_motor.motor_gyro = *(feedback_update->gimbal_INT_gyro_point + INS_GYRO_Y_ADDRESS_OFFSET)"),
        "当前生效函数不能继续使用 INS_GYRO_Y 作为机械 pitch 角速度");

  free((void *)source);
}

int main(void)
{
  test_pitch_feedback_uses_physical_roll_axis();
  printf("Gimbal pitch axis mapping tests: %u failure(s)\n", failures);
  return failures ? 1 : 0;
}
