#include "test_support.h"

/* Produce a known command through the real PID from synthetic CAN RPM.
 * No assignment to give_current: this catches stale-cycle sampling too. */
static void current_level(int16_t current, unsigned cycles)
{
  const fp32 gains[3] = {1.0f, 0.0f, 0.0f};
  PID_init(&shoot_control.fric_motor_pid[0], PID_POSITION, gains, 16000.0f, 2000.0f);
  motor_feedback(0x205, (int16_t)(FRIC_SPEED_RPM - current));
  step(cycles);
  CHECK(output[0] == current);
}

static void test_current_finishes_three_rounds(void)
{
  unsigned i;
  keyboard_mode();
  current_level(500, 1);
  rc.mouse.press_r = 1;
  step(1);
  rc.mouse.press_r = 0;
  for (i = 0; i < 3; ++i)
  {
    current_level(500, 1);
    current_level(2000, 1);
    CHECK(shoot_control.burst_remaining == 2 - i);
    CHECK(shoot_control.shot_count == i + 1);
    if (i < 2) CHECK(shoot_control.trigger_active);
    else expect_trigger_idle();
  }
}

static void start_debug(void)
{
  reset_shoot();
  step(1);
  rc.rc.s[SHOOT_RC_DEBUG_CHANNEL] = RC_SW_UP;
  step(1);
  CHECK(shoot_control.shoot_state == SHOOT_STATE_DEBUG);
}

static void test_six_pulses_and_high_plateau(void)
{
  unsigned i;
  start_debug();
  current_level(5000, 20); /* Startup high current cannot count. */
  CHECK(shoot_control.shot_count == 0);
  for (i = 0; i < 6; ++i)
  {
    current_level(500, 4);
    current_level(4000, 1);
    CHECK(shoot_control.shot_count == i + 1);
    current_level(2000, 15);
    CHECK(shoot_control.shot_count == i + 1);
  }
  CHECK(shoot_control.trigger_active);
}

static void test_exact_threshold_and_signed_current(void)
{
  start_debug();
  current_level(-2000, 2);
  current_level(999, 2);
  current_level(1000, 2);
  CHECK(shoot_control.shot_count == 0);
  current_level(1001, 1);
  CHECK(shoot_control.shot_count == 1);
  current_level(1001, 20);
  CHECK(shoot_control.shot_count == 1);
  current_level(1000, 1);
  current_level(1001, 1);
  CHECK(shoot_control.shot_count == 2);
}

static void test_single_ignores_switch_and_idle_current(void)
{
  keyboard_mode();
  current_level(500, 1);
  current_level(2000, 1); /* A peak without a request is not a shot. */
  CHECK(shoot_control.shot_count == 0);
  rc.mouse.press_l = 1; step(1); rc.mouse.press_l = 0;
  CHECK(shoot_control.burst_remaining == 1);
  switch_level(0, 4); switch_level(1, 4);
  CHECK(shoot_control.burst_remaining == 1);
  current_level(500, 1);
  current_level(2000, 1);
  CHECK(shoot_control.shot_count == 1);
  expect_trigger_idle();
  current_level(500, 1); current_level(2000, 1);
  CHECK(shoot_control.shot_count == 1);
  expect_trigger_idle();
}

static void test_second_single_cannot_recount_same_peak(void)
{
  keyboard_mode(); current_level(500, 1);
  rc.mouse.press_l = 1; step(1);
  current_level(2000, 1); expect_trigger_idle();
  rc.mouse.press_l = 0; step(1);
  rc.mouse.press_l = 1; step(1); rc.mouse.press_l = 0;
  current_level(2000, 10);
  CHECK(shoot_control.shot_count == 1 && shoot_control.burst_remaining == 1);
  current_level(500, 1); current_level(2000, 1);
  CHECK(shoot_control.shot_count == 2);
  expect_trigger_idle();
}

static void test_mode_changes_preserve_count_but_disarm(void)
{
  start_debug(); current_level(500, 1); current_level(2000, 1);
  CHECK(shoot_control.shot_count == 1);
  rc.key.v = SHOOT_OFF_KEYBOARD; step(1); rc.key.v = 0;
  CHECK(shoot_control.shoot_state == SHOOT_STATE_STOP);
  CHECK(shoot_control.shot_count == 1);
  rc.key.v = SHOOT_ON_KEYBOARD; rc.mouse.press_r = 1; step(1); rc.key.v = 0;
  current_level(2000, 10);
  CHECK(shoot_control.shot_count == 1 && !shoot_control.trigger_active);
  rc.mouse.press_r = 0; step(1); rc.mouse.press_r = 1; step(1);
  current_level(2000, 10);
  CHECK(shoot_control.burst_remaining == 3);
  current_level(500, 1); current_level(2000, 1);
  CHECK(shoot_control.shot_count == 2);
  rc.rc.s[SHOOT_RC_MODE_CHANNEL] = RC_SW_DOWN; step(1);
  expect_zero(); CHECK(shoot_control.shot_count == 2);
  reset_shoot(); CHECK(shoot_control.shot_count == 0);
}

static void test_reverse_peak_is_not_replayed(void)
{
  keyboard_mode(); current_level(500, 1);
  rc.mouse.press_r = 1; step(1); rc.mouse.press_r = 0;
  step(BLOCK_TIME);
  CHECK(shoot_control.reverse_active);
  current_level(500, 1); current_level(2000, 1);
  CHECK(shoot_control.shot_count == 0 && shoot_control.burst_remaining == 3);
  step(REVERSE_TIME);
  current_level(2000, 10);
  CHECK(!shoot_control.reverse_active && shoot_control.shot_count == 0);
  /* Residual motion opposite the configured burst command is also excluded. */
  motor_feedback(0x207, TRIGGER_BURST_SPEED_RPM > 0 ? -500 : 500);
  current_level(500, 1); current_level(2000, 1);
  CHECK(shoot_control.shot_count == 0);
  motor_feedback(0x207, TRIGGER_BURST_SPEED_RPM > 0 ? 500 : -500);
  current_level(2000, 5);
  CHECK(shoot_control.shot_count == 0);
  current_level(500, 1); current_level(2000, 1);
  CHECK(shoot_control.shot_count == 1 && shoot_control.burst_remaining == 2);
}

static void test_continuous_release_finishes_on_next_peak(void)
{
  keyboard_mode(); current_level(500, 1);
  rc.mouse.press_l = 1; step(SHOOT_CONTINUOUS_DELAY + 1);
  CHECK(shoot_control.fire_mode == SHOOT_FIRE_CONTINUOUS);
  /* Follow the actual heat-controller command, whose sign can differ from
   * the configured single/burst speed. */
  motor_feedback(0x207, shoot_control.trigger_speed_set > 0 ? 500 : -500);
  current_level(2000, 1);
  CHECK(shoot_control.shot_count == 1 && shoot_control.trigger_active);
  rc.mouse.press_l = 0; step(1);
  CHECK(shoot_control.trigger_active);
  current_level(500, 1); current_level(2000, 1);
  CHECK(shoot_control.shot_count == 2 && !shoot_control.trigger_active);
  CHECK(shoot_control.trigger_speed_set == 0);
}

int main(void)
{
  test_current_finishes_three_rounds();
  test_six_pulses_and_high_plateau();
  test_exact_threshold_and_signed_current();
  test_single_ignores_switch_and_idle_current();
  test_second_single_cannot_recount_same_peak();
  test_mode_changes_preserve_count_but_disarm();
  test_reverse_peak_is_not_replayed();
  test_continuous_release_finishes_on_next_peak();
  printf("Current-count tests: %u failure(s)\n", failures);
  return failures ? 1 : 0;
}
