/* Include the actual task to exercise its internal cycle and wheel mixer.
 * Only sensor/RTOS/CAN/power boundaries are adapted; input filtering, behavior,
 * coordinate conversion, wheel limiting and PID all use production code. */
#include "../../32_control/USER/task/chassis_task.c"
#include <stdlib.h>

static RC_ctrl_t test_rc;
static gimbal_motor_t test_yaw, test_pitch;
static motor_measure_t test_motors[4];
static fp32 test_ins[3];
static bool_t stop_requested;
static unsigned failures;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __func__, __LINE__, #c); ++failures; } } while (0)
#define NEAR(a,b) CHECK(fabsf((a)-(b)) < 0.00002f)

const RC_ctrl_t *get_remote_control_point(void) { return &test_rc; }
const fp32 *get_INS_angle_point(void) { return test_ins; }
const gimbal_motor_t *get_yaw_motor_point(void) { return &test_yaw; }
const gimbal_motor_t *get_pitch_motor_point(void) { return &test_pitch; }
const motor_measure_t *get_chassis_motor_measure_point(uint8_t i) { return &test_motors[i]; }
bool_t toe_is_error(uint8_t device) { (void)device; return 0; }
bool_t gimbal_cmd_to_chassis_stop(void) { return stop_requested; }
void vTaskDelay(uint32_t ticks) { (void)ticks; }
void CAN_cmd_chassis(int16_t a, int16_t b, int16_t c, int16_t d)
{ (void)a; (void)b; (void)c; (void)d; }
void chassis_power_control_init(void) {}
void chassis_power_invalidate_estimate(void) {}
void chassis_power_control(chassis_move_t *move) { (void)move; }
void supercap_init(void) {}
void supercap_service(uint32_t now, uint8_t valid, uint16_t limit, uint8_t boost)
{ (void)now; (void)valid; (void)limit; (void)boost; }
void referee_get_telemetry(referee_telemetry_t *out) { memset(out, 0, sizeof(*out)); }

static void cycle(void)
{
  B_Chassis_Set_Mode(&chassis_move);
  B_Chassis_Mode_Change_Control_Transit(&chassis_move);
  B_Chassis_Feedback_Update(&chassis_move);
  B_Chassis_Set_Contorl(&chassis_move);
  B_Chassis_Control_Loop(&chassis_move);
}

static void reset_chassis(int instant_input)
{
  memset(&test_rc, 0, sizeof(test_rc));
  memset(&test_yaw, 0, sizeof(test_yaw));
  memset(&test_pitch, 0, sizeof(test_pitch));
  memset(&chassis_move, 0, sizeof(chassis_move));
  test_rc.rc.s[CHASSIS_MODE_CHANNEL] = RC_SW_MID;
  spin_flag = 0; stop_requested = 0;
  B_Chassis_Init(&chassis_move);
  if (instant_input)
  {
    chassis_move.chassis_cmd_slow_set_vx.num[0] = 0;
    chassis_move.chassis_cmd_slow_set_vy.num[0] = 0;
  }
  cycle(); /* Release the Ctrl edge retained between test cases. */
}

static void test_spin_keys_apply_in_same_cycle(void)
{
  reset_chassis(1);
  test_yaw.relative_angle = PI / 2;
  test_rc.key.v = CHASSIS_SPINON_L_KEY | CHASSIS_FRONT_KEY;
  cycle();
  CHECK(chassis_move.chassis_mode == CHASSIS_SPIN_chassis_mode_e);
  NEAR(chassis_move.wz_set, CHASSIS_WZ_SET_SCALE_R);
  NEAR(chassis_move.vx_set, 0); NEAR(chassis_move.vy_set, 3);
  test_rc.key.v = CHASSIS_SPINON_R_KEY | CHASSIS_FRONT_KEY;
  cycle();
  NEAR(chassis_move.wz_set, CHASSIS_WZ_SET_SCALE_L);
  test_rc.key.v = CHASSIS_SPINOFF_KEY | CHASSIS_FRONT_KEY;
  cycle();
  CHECK(chassis_move.chassis_mode == CHASSIS_VECTOR_FOLLOW_GIMBAL_YAW);
  NEAR(chassis_move.wz_set, test_yaw.relative_angle * 5);
}

static void test_ctrl_toggle_and_explicit_stop_priority(void)
{
  unsigned i;
  reset_chassis(1);
  test_rc.key.v = SWING_KEY; cycle();
  CHECK(chassis_move.chassis_mode == CHASSIS_SPIN_chassis_mode_e);
  for (i = 0; i < 10; ++i) cycle();
  CHECK(spin_flag == 1);
  test_rc.key.v = 0; cycle();
  test_rc.key.v = SWING_KEY; cycle();
  CHECK(chassis_move.chassis_mode == CHASSIS_VECTOR_FOLLOW_GIMBAL_YAW);
  test_rc.key.v = 0; cycle();
  test_rc.key.v = SWING_KEY | CHASSIS_SPINON_L_KEY | CHASSIS_SPINOFF_KEY;
  cycle();
  CHECK(spin_flag == 0 && chassis_move.chassis_mode == CHASSIS_VECTOR_FOLLOW_GIMBAL_YAW);
}

static void test_filter_once_per_cycle_and_release(void)
{
  unsigned i;
  reset_chassis(0);
  spin_flag = 1;
  test_rc.key.v = CHASSIS_FRONT_KEY;
  cycle();
  /* 3 m/s step with existing 2 ms / 1/6 s filter: first output 0.03557312. */
  NEAR(chassis_move.vx_set, 0.03557312f);
  test_rc.key.v = CHASSIS_FRONT_KEY | CHASSIS_LEFT_KEY;
  for (i = 0; i < 100; ++i) cycle();
  CHECK(chassis_move.vx_set > 0 && chassis_move.vy_set > 0);
  test_rc.key.v = 0; cycle();
  NEAR(chassis_move.vx_set, 0); NEAR(chassis_move.vy_set, 0);
  NEAR(chassis_move.wz_set, CHASSIS_WZ_SET_SCALE_R);
}

static void test_gimbal_heading_and_all_translation_inputs(void)
{
  static const struct { float yaw; uint16_t key; float x, y; } cases[] = {
    {0, CHASSIS_FRONT_KEY, 3, 0},
    {PI/2, CHASSIS_FRONT_KEY, 0, 3},
    {-PI/2, CHASSIS_FRONT_KEY, 0, -3},
    {PI, CHASSIS_FRONT_KEY, -3, 0},
    {PI/2, CHASSIS_BACK_KEY, 0, -3},
    {PI/2, CHASSIS_LEFT_KEY, -3, 0},
    {PI/2, CHASSIS_RIGHT_KEY, 3, 0},
    {PI/4, CHASSIS_FRONT_KEY | CHASSIS_LEFT_KEY, 0, 4.2426407f}
  };
  unsigned i, direction;
  for (direction = 1; direction <= 2; ++direction)
  {
    reset_chassis(1); spin_flag = direction;
    for (i = 0; i < sizeof(cases)/sizeof(cases[0]); ++i)
    {
      test_yaw.relative_angle = cases[i].yaw;
      test_rc.key.v = cases[i].key; cycle();
      NEAR(chassis_move.vx_set, cases[i].x); NEAR(chassis_move.vy_set, cases[i].y);
      NEAR(chassis_move.wz_set, direction == 1 ? CHASSIS_WZ_SET_SCALE_R : CHASSIS_WZ_SET_SCALE_L);
    }
    test_rc.key.v = 0;
    test_yaw.relative_angle = PI/2;
    test_rc.rc.ch[CHASSIS_X_CHANNEL] = -100; /* +0.6 m/s toward gimbal front. */
    test_rc.rc.ch[CHASSIS_Y_CHANNEL] = 100;  /* +0.5 m/s toward gimbal left. */
    cycle(); NEAR(chassis_move.vx_set, -0.5f); NEAR(chassis_move.vy_set, 0.6f);
    test_rc.rc.ch[CHASSIS_X_CHANNEL] = 5;
    test_rc.rc.ch[CHASSIS_Y_CHANNEL] = -5;
    cycle(); NEAR(chassis_move.vx_set, 0); NEAR(chassis_move.vy_set, 0);
  }
}

static void test_live_yaw_wrap_and_wheel_limiting(void)
{
  float before_x, before_y, wheels[4], ratio;
  unsigned i;
  reset_chassis(1); spin_flag = 1; test_rc.key.v = CHASSIS_FRONT_KEY;
  test_yaw.relative_angle = PI - 0.00001f; cycle();
  before_x = chassis_move.vx_set; before_y = chassis_move.vy_set;
  test_yaw.relative_angle = -PI + 0.00001f; cycle();
  CHECK(fabsf(chassis_move.vx_set - before_x) < 0.0001f);
  CHECK(fabsf(chassis_move.vy_set - before_y) < 0.0001f);
  test_yaw.relative_angle = PI/4;
  test_rc.key.v = CHASSIS_FRONT_KEY | CHASSIS_LEFT_KEY; cycle();
  /* At 45 degrees: body (0, 3*sqrt(2)), wz=-9. Uniform wheel scaling
   * must preserve these proportions even with simultaneous translation/spin. */
  wheels[0] = -4.2426407f + 2.34f; wheels[1] = wheels[0];
  wheels[2] = 4.2426407f + 2.34f; wheels[3] = wheels[2];
  ratio = 4.0f / wheels[2];
  for (i = 0; i < 4; ++i)
  {
    NEAR(chassis_move.motor_chassis[i].speed_set, wheels[i] * ratio);
    CHECK(fabsf(chassis_move.motor_chassis[i].speed_set) <= MAX_WHEEL_SPEED + 0.00001f);
  }
}

static void test_gimbal_stop_overrides_spin_and_no_follow_unchanged(void)
{
  reset_chassis(1); spin_flag = 1; test_rc.key.v = CHASSIS_FRONT_KEY;
  stop_requested = 1; cycle();
  NEAR(chassis_move.vx_set, 0); NEAR(chassis_move.vy_set, 0); NEAR(chassis_move.wz_set, 0);
  stop_requested = 0; spin_flag = 0;
  test_rc.rc.s[CHASSIS_MODE_CHANNEL] = RC_SW_UP;
  test_rc.rc.ch[CHASSIS_WZ_CHANNEL] = 100;
  test_yaw.relative_angle = PI/2; cycle();
  NEAR(chassis_move.vx_set, 3); NEAR(chassis_move.vy_set, 0); NEAR(chassis_move.wz_set, -1);
}

int main(void)
{
  test_spin_keys_apply_in_same_cycle();
  test_ctrl_toggle_and_explicit_stop_priority();
  test_filter_once_per_cycle_and_release();
  test_gimbal_heading_and_all_translation_inputs();
  test_live_yaw_wrap_and_wheel_limiting();
  test_gimbal_stop_overrides_spin_and_no_follow_unchanged();
  printf("Chassis spin tests: %u failure(s)\n", failures);
  return failures ? 1 : 0;
}
