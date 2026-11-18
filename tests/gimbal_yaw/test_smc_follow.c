#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "yaw_smc_follow.h"

#define PI 3.14159265358979323846f
#define AMPLITUDE_RAD (20.0f * PI / 180.0f)

static unsigned failures;

#define CHECK(condition, message) do { \
    if (!(condition)) { \
        printf("FAIL: %s\n", message); \
        ++failures; \
    } \
} while (0)

static void test_enable_starts_at_measured_angle(void)
{
    yaw_smc_follow_t state = {0};
    fp32 target = 0.0f;

    yaw_smc_follow_init(&state, 3.0f, AMPLITUDE_RAD);
    CHECK(yaw_smc_follow_update(&state, 1U, 1000U, 1.25f, &target),
          "middle switch enables the follow test");
    CHECK(fabsf(target - 1.25f) < 1.0e-6f,
          "first test target is the measured center angle");
}

static void test_three_hz_twenty_degree_waveform(void)
{
    yaw_smc_follow_t state = {0};
    fp32 target = 0.0f;

    yaw_smc_follow_init(&state, 3.0f, AMPLITUDE_RAD);
    (void)yaw_smc_follow_update(&state, 1U, 0U, 0.5f, &target);
    (void)yaw_smc_follow_update(&state, 1U, 83U, 0.5f, &target);
    CHECK(fabsf(target - (0.5f + AMPLITUDE_RAD)) < 0.002f,
          "83 ms is the positive peak of the 3 Hz waveform");
    (void)yaw_smc_follow_update(&state, 1U, 167U, 0.5f, &target);
    CHECK(fabsf(target - 0.5f) < 0.005f,
          "167 ms returns near the waveform center");
}

static void test_disable_holds_measured_angle_and_resets(void)
{
    yaw_smc_follow_t state = {0};
    fp32 target = 0.0f;

    yaw_smc_follow_init(&state, 3.0f, AMPLITUDE_RAD);
    (void)yaw_smc_follow_update(&state, 1U, 0U, 0.0f, &target);
    CHECK(!yaw_smc_follow_update(&state, 0U, 10U, -0.7f, &target),
          "leaving the middle switch exits the test");
    CHECK(fabsf(target + 0.7f) < 1.0e-6f,
          "test exit target follows the measured angle");
    CHECK(!state.active, "test state is reset after exit");
}

int main(void)
{
    test_enable_starts_at_measured_angle();
    test_three_hz_twenty_degree_waveform();
    test_disable_holds_measured_angle_and_resets();
    printf("SMC follow tests: %u failure(s)\n", failures);
    return failures ? 1 : 0;
}
