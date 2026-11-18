#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "smc_controller.h"

#define DEG10 0.1745329252f

static void test_zero_error(void)
{
    smc_controller_t smc;
    smc_controller_init(&smc);
    assert(fabsf(smc_controller_tick_deg(&smc, 10.0f, 0.0f, 10.0f)) < 1e-6f);
}

static void test_position_sign(void)
{
    smc_controller_t smc;
    float positive, negative;
    smc_controller_init(&smc);
    positive = smc_controller_tick_deg(&smc, 0.0f, 0.0f, 10.0f);
    smc_controller_reset(&smc);
    negative = smc_controller_tick_deg(&smc, 10.0f, 0.0f, 0.0f);
    assert(positive > 0.0f && negative < 0.0f);
    assert(fabsf(positive + negative) < 1e-3f);
}

static void test_velocity_damping(void)
{
    smc_controller_t smc;
    float stopped, moving;
    smc_controller_init(&smc);
    stopped = smc_controller_tick_deg(&smc, 1.0f, 0.0f, 0.0f);
    smc_controller_reset(&smc);
    moving = smc_controller_tick_deg(&smc, 1.0f, 10.0f, 0.0f);
    assert(stopped < 0.0f && moving < stopped);
}

static void test_output_saturation_and_finite_guard(void)
{
    smc_controller_t smc;
    smc_controller_init(&smc);
    assert(smc_controller_tick_deg(&smc, -10000.0f, 0.0f, 10000.0f) == SMC_YAW_U_MAX);
    assert(smc_controller_tick_deg(&smc, NAN, 0.0f, 0.0f) == 0.0f);
    assert(smc_controller_tick_deg(&smc, 0.0f, INFINITY, 0.0f) == 0.0f);
}

static void test_reset_removes_reference_difference_state(void)
{
    smc_controller_t smc;
    float after_reference_step, after_reset;
    smc_controller_init(&smc);
    (void)smc_controller_tick_deg(&smc, 0.0f, 0.0f, 0.0f);
    after_reference_step = smc_controller_tick_deg(&smc, 0.0f, 0.0f, 10.0f);
    smc_controller_reset(&smc);
    after_reset = smc_controller_tick_deg(&smc, 0.0f, 0.0f, 10.0f);
    assert(after_reference_step > after_reset);
    assert(after_reset > 0.0f);
}

static void test_radian_adapter(void)
{
    smc_controller_t smc;
    float output;
    smc_controller_init(&smc);
    output = smc_yaw_controller_tick_rad(&smc, 0.0f, 0.0f, DEG10);
    assert(output > 19000.0f && output < 19300.0f);
}

int main(void)
{
    test_zero_error();
    test_position_sign();
    test_velocity_damping();
    test_output_saturation_and_finite_guard();
    test_reset_removes_reference_difference_state();
    test_radian_adapter();
    puts("SMC tests: PASS");
    return 0;
}
