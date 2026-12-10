#include <math.h>
#include <stdio.h>
#include "smc_controller.h"
#include "yaw_smc_follow.h"

static int failures;
#define CHECK(condition, label) do { if (!(condition)) { \
    printf("FAIL: %s (line %d)\n", label, __LINE__); ++failures; } } while (0)
#define NEAR(actual, expected, tolerance) (fabsf((actual) - (expected)) <= (tolerance))

int main(void)
{
    smc_controller_t controller;
    yaw_smc_follow_t follow;
    fp32 target;

    smc_controller_init(&controller);
    smc_controller_tick_deg(&controller, -1.0f, 0.0f, 0.0f, 0.001f);
    CHECK(controller.dref == 0.0f && controller.ddref == 0.0f, "entry avoids derivative kick");
    smc_controller_tick_deg(&controller, -1.0f, 0.0f, 0.01f, 0.001f);
    CHECK(NEAR(controller.dref, 10.0f, 0.001f), "1 ms target derivative is in deg/s");
    CHECK(NEAR(controller.ddref, 10000.0f, 1.0f), "1 ms acceleration is in deg/s squared");

    smc_controller_tick_deg(&controller, -1.0f, 0.0f, 0.03f, 0.002f);
    CHECK(NEAR(controller.dref, 10.0f, 0.001f), "variable dt preserves constant target speed");
    CHECK(NEAR(controller.ddref, 0.0f, 0.01f), "constant speed has zero acceleration");
    smc_controller_tick_deg(&controller, -1.0f, 0.0f, 0.07f, 0.002f);
    CHECK(NEAR(controller.dref, 20.0f, 0.001f), "target speed changes with actual elapsed time");
    CHECK(NEAR(controller.ddref, 5000.0f, 1.0f), "acceleration uses current dt");

    smc_controller_reset(&controller);
    smc_controller_tick_deg(&controller, 178.0f, 0.0f, 179.0f, 0.001f);
    smc_controller_tick_deg(&controller, 178.0f, 0.0f, -179.0f, 0.002f);
    CHECK(NEAR(controller.dref, 1000.0f, 0.1f), "target derivative takes shortest angle path");
    CHECK(controller.u == controller.u_max, "large positive acceleration is current limited");
    smc_controller_tick_deg(&controller, 178.0f, 0.0f, 179.0f, 0.002f);
    CHECK(controller.u == -controller.u_max, "large negative acceleration is current limited");

    smc_controller_reset(&controller);
    smc_controller_tick_deg(&controller, -1.0f, 0.0f, 0.0f, 0.001f);
    CHECK(smc_controller_tick_deg(&controller, 0.01f, 10.0f, 0.01f, 0.001f) == 0.0f,
          "deadband retains zero output");
    CHECK(NEAR(controller.dref, 10.0f, 0.001f), "deadband preserves target speed history");
    smc_controller_tick_deg(&controller, -1.0f, 0.0f, 0.02f, 0.001f);
    CHECK(NEAR(controller.ddref, 0.0f, 0.01f), "leaving deadband does not create acceleration spike");

    {
        const fp32 invalid_dt[] = {0.0f, -0.001f, NAN, INFINITY};
        unsigned int i;
        for (i = 0; i < sizeof(invalid_dt) / sizeof(invalid_dt[0]); ++i)
        {
            CHECK(smc_controller_tick_deg(&controller, -1.0f, 0.0f, 1.0f, invalid_dt[i]) == 0.0f,
                  "invalid dt returns zero output");
            CHECK(!controller.initialized, "invalid dt resets derivative history");
            smc_controller_tick_deg(&controller, -1.0f, 0.0f, 1.0f, 0.001f);
            CHECK(controller.dref == 0.0f && controller.ddref == 0.0f, "restart avoids derivative kick");
        }
    }
    smc_controller_reset(&controller);
    smc_yaw_controller_tick_rad(&controller, -0.1f, 0.0f, 0.0f, 0.001f);
    smc_yaw_controller_tick_rad(&controller, -0.1f, 0.0f, 0.001f, 0.002f);
    CHECK(NEAR(controller.dref, 28.6478898f, 0.001f), "radian entry forwards measured dt");
    CHECK(NEAR(controller.ddref, 14323.9449f, 0.1f), "radian entry yields deg/s squared");

    /* Explicit vision velocity replaces, rather than adds to, angle derivative. */
    smc_controller_reset(&controller);
    smc_yaw_controller_tick_rate_rad(&controller, 0.0f, 0.0f, 0.0f, 0.2f, 0.001f);
    CHECK(NEAR(controller.dref, 11.4591559f, 0.001f), "explicit rad/s becomes deg/s");
    CHECK(controller.ddref == 0.0f, "explicit-rate entry avoids acceleration kick");
    CHECK(controller.u > 0.0f, "zero position error still tracks nonzero reference velocity");
    smc_yaw_controller_tick_rate_rad(&controller, 0.0f, 0.0f, 0.001f, 0.2f, 0.001f);
    CHECK(NEAR(controller.dref, 11.4591559f, 0.001f), "angle derivative is not added to vision velocity");
    CHECK(NEAR(controller.ddref, 0.0f, 0.01f), "constant explicit velocity has zero acceleration");
    smc_yaw_controller_tick_rate_rad(&controller, 0.0f, 0.0f, 0.002f, 0.3f, 0.002f);
    CHECK(NEAR(controller.ddref, 2864.78898f, 0.1f), "explicit velocity acceleration uses measured dt");
    CHECK(smc_yaw_controller_tick_rate_rad(&controller, 0, 0, 0, NAN, .001f) == 0 && !controller.initialized,
          "nonfinite explicit rate resets SMC output");
    smc_yaw_controller_tick_rate_rad(&controller, 0, 0, 0, .2f, .001f);
    CHECK(smc_yaw_controller_tick_rate_rad(&controller, 0, 0, 0, .2f, 0) == 0 && !controller.initialized,
          "invalid period resets explicit-rate controller");

    smc_yaw_controller_tick_rate_rad(&controller, 0, 0, 0, .2f, .001f);
    smc_yaw_controller_tick_rad(&controller, -.1f, 0, .5f, .001f);
    CHECK(controller.dref == 0 && controller.ddref == 0 && !controller.explicit_rate,
          "vision-to-manual transition clears derivative history");
    smc_yaw_controller_tick_rate_rad(&controller, -.1f, 0, -.5f, -.3f, .001f);
    CHECK(NEAR(controller.dref, -17.188734f, .001f) && controller.ddref == 0,
          "manual-to-vision transition uses explicit rate without acceleration kick");

    yaw_smc_follow_init(&follow, 1.5f, 0.3490658504f, YAW_SMC_FOLLOW_WAVEFORM_SQUARE);
    yaw_smc_follow_update(&follow, 1U, 0U, 0.0f, &target);
    yaw_smc_follow_update(&follow, 1U, 100U, 0.0f, &target);
    CHECK(NEAR(target, 0.3490658504f, 0.00001f), "square wave has a positive plateau");
    yaw_smc_follow_update(&follow, 1U, 334U, 0.0f, &target);
    CHECK(NEAR(target, -0.3490658504f, 0.00001f), "1.5 Hz square turns negative after half period");
    yaw_smc_follow_update(&follow, 1U, 667U, 0.0f, &target);
    CHECK(NEAR(target, 0.3490658504f, 0.00001f), "1.5 Hz square restarts after full period");
    CHECK(!yaw_smc_follow_update(&follow, 0U, 700U, 0.5f, &target) && target == 0.5f,
          "disable follows measured angle");
    yaw_smc_follow_update(&follow, 1U, 800U, 1.0f, &target);
    CHECK(target == 1.0f, "re-entry captures new center without jump on first sample");
    yaw_smc_follow_update(&follow, 1U, 900U, 0.0f, &target);
    CHECK(NEAR(target, 1.3490658504f, 0.00001f), "square oscillates around captured center");

    yaw_smc_follow_init(&follow, 1.0f, 0.2f, YAW_SMC_FOLLOW_WAVEFORM_SQUARE);
    yaw_smc_follow_update(&follow, 1U, 0U, 0.0f, &target);
    yaw_smc_follow_update(&follow, 1U, 500U, 0.0f, &target);
    CHECK(NEAR(target, -0.2f, 0.00001f), "exact half-cycle begins negative plateau");
    yaw_smc_follow_update(&follow, 1U, 1000U, 0.0f, &target);
    CHECK(NEAR(target, 0.2f, 0.00001f), "exact full-cycle begins positive plateau");

    yaw_smc_follow_init(&follow, 1.0f, 0.2f, YAW_SMC_FOLLOW_WAVEFORM_SINE);
    yaw_smc_follow_update(&follow, 1U, 100U, 0.5f, &target);
    yaw_smc_follow_update(&follow, 1U, 350U, 0.0f, &target);
    CHECK(NEAR(target, 0.7f, 0.00001f), "sine positive peak");
    yaw_smc_follow_update(&follow, 1U, 600U, 0.0f, &target);
    CHECK(NEAR(target, 0.5f, 0.00001f), "sine half-cycle crosses center");
    yaw_smc_follow_update(&follow, 1U, 850U, 0.0f, &target);
    CHECK(NEAR(target, 0.3f, 0.00001f), "sine negative peak");

    yaw_smc_follow_init(&follow, 1.0f, 0.2f, YAW_SMC_FOLLOW_WAVEFORM_SQUARE);
    yaw_smc_follow_update(&follow, 1U, 0xfffffff0U, 3.1f, &target);
    yaw_smc_follow_update(&follow, 1U, 84U, 0.0f, &target);
    CHECK(NEAR(target, -2.983185307f, 0.00001f), "tick rollover and angle wrapping preserve square phase");
    printf("%s: SMC sample time and follow waveform\n", failures ? "FAILED" : "PASS");
    return failures ? 1 : 0;
}
