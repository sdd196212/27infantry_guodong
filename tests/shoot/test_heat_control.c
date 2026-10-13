#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "shoot_heat_control.h"
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x); return 1; } } while (0)
#define NEAR(a,b) CHECK(fabsf((a)-(b)) < 0.01f)
int main(void) {
    shoot_heat_control_t c;
    shoot_heat_telemetry_t t = {1, 1, 20, 100, 10, 0};
    shoot_heat_command_t out;
    shoot_heat_control_init(&c);
    shoot_heat_control_update(&c, &t, 0, 1, &out);
    CHECK(out.allow_fire && out.phase == SHOOT_HEAT_PHASE_HIGH);
    NEAR(out.trigger_speed_abs, SHOOT_HEAT_HIGH_SPEED_RPM);
    CHECK(out.high_rate_time_ms == 900);
    shoot_heat_control_update(&c, &t, 951, 1, &out);
    CHECK(out.allow_fire && out.phase == SHOOT_HEAT_PHASE_STABLE);
    NEAR(out.trigger_speed_abs, 420.0f);
    t.heat = 96;
    shoot_heat_control_update(&c, &t, 902, 1, &out);
    CHECK(!out.allow_fire);
    t.status_valid = 0;
    shoot_heat_control_update(&c, &t, 903, 1, &out);
    CHECK(!out.allow_fire);
    t.status_valid = 1; t.heat_limit = 0;
    shoot_heat_control_update(&c, &t, 904, 1, &out);
    CHECK(!out.allow_fire);
    t.heat_limit = 100; t.heat = 20; t.cooling_per_second = 0;
    shoot_heat_control_reset(&c);
    shoot_heat_control_update(&c, &t, 3000, 1, &out);
    shoot_heat_control_update(&c, &t, 4000, 1, &out);
    CHECK(out.allow_fire);
    CHECK(out.trigger_speed_abs == SHOOT_HEAT_MIN_SPEED_RPM);
    /* 上限 50、冷却 20/s：安全余量 10 点，当前热量 40 时停止。 */
    t.heat_limit = 50; t.cooling_per_second = 20; t.heat = 40;
    shoot_heat_control_update(&c, &t, 4001, 1, &out);
    CHECK(!out.allow_fire && out.trigger_speed_abs == 0.0f);
    puts("Shoot heat controller tests: PASS");
    return 0;
}
