#include "shoot.h"
#include "user_c.h"

#define BUTTON_TRIGGER_STATE HAL_GPIO_ReadPin(BUTTON_TRIG_GPIO_Port, BUTTON_TRIG_Pin)
#define SHOOT_PI 3.14159265358979323846f
#define SHOOT_TRIGGER_ANGLE_EPSILON 0.05f

shoot_control_t shoot_control;

static bool_t friction_enabled;
static bool_t friction_was_enabled;
static bool_t trigger_request;
static bool_t trigger_continuous;
static int8_t last_rc_switch;

static void shoot_feedback_update(void);
static void shoot_command_update(void);
static void shoot_trigger_update(void);
static void trigger_motor_turn_back(void);
static fp32 shoot_angle_error(fp32 target, fp32 actual);

void shoot_init(void)
{
  static const fp32 trigger_pid[3] = {
      TRIGGER_ANGLE_PID_KP, TRIGGER_ANGLE_PID_KI, TRIGGER_ANGLE_PID_KD};
  static const fp32 right_friction_pid[3] = {
      FRICTION_MOTOR_RIGHT_SPEED_PID_KP,
      FRICTION_MOTOR_RIGHT_SPEED_PID_KI,
      FRICTION_MOTOR_RIGHT_SPEED_PID_KD};
  static const fp32 left_friction_pid[3] = {
      FRICTION_MOTOR_LEFT_SPEED_PID_KP,
      FRICTION_MOTOR_LEFT_SPEED_PID_KI,
      FRICTION_MOTOR_LEFT_SPEED_PID_KD};

  shoot_control.shoot_mode = SHOOT_STOP;
  shoot_control.shoot_rc = get_remote_control_point();
  shoot_control.shoot_motor_measure = get_trigger_motor_measure_point();
  /* motor_fric[0] is ID 0x205/right; motor_fric[1] is ID 0x206/left. */
  shoot_control.motor_fric[0].fric_motor_measure = get_friction_rigth_motor_measure_point();
  shoot_control.motor_fric[1].fric_motor_measure = get_friction_left_motor_measure_point();

  PID_init(&shoot_control.trigger_motor_pid, PID_POSITION, trigger_pid,
           TRIGGER_READY_PID_MAX_OUT, TRIGGER_READY_PID_MAX_IOUT);
  PID_init(&shoot_control.fric_motor_pid[0], PID_POSITION, right_friction_pid,
           FRICTION_MOTOR_RIGHT_SPEED_PID_MAX_OUT,
           FRICTION_MOTOR_RIGHT_SPEED_PID_MAX_IOUT);
  PID_init(&shoot_control.fric_motor_pid[1], PID_POSITION, left_friction_pid,
           FRICTION_MOTOR_LEFT_SPEED_PID_MAX_OUT,
           FRICTION_MOTOR_LEFT_SPEED_PID_MAX_IOUT);

  shoot_control.fric_speed_max[0] = FRIC_SPEED_MAX;
  shoot_control.fric_speed_max[1] = FRIC_SPEED_MAX;
  shoot_control.fric_speed_min[0] = FRIC_SPEED_MAX;
  shoot_control.fric_speed_min[1] = FRIC_SPEED_MAX;
  shoot_control.set_angle = 0.0f;
  shoot_control.move_flag = 0;
  shoot_control.key = SWITCH_TRIGGER_OFF;

  friction_enabled = 0;
  friction_was_enabled = 0;
  trigger_request = 0;
  trigger_continuous = 0;
  last_rc_switch = RC_SW_UP;
  shoot_feedback_update();
  shoot_control.set_angle = shoot_control.angle;
}

int16_t shoot_control_loop(void)
{
  const bool_t remote_lost = toe_is_error(DBUS_TOE);

  shoot_feedback_update();
  shoot_command_update();

  if (remote_lost)
  {
    friction_enabled = 0;
    trigger_request = 0;
    trigger_continuous = 0;
  }

  if (!friction_enabled)
  {
    shoot_control.shoot_mode = SHOOT_STOP;
    shoot_control.motor_fric[0].speed_set = 0.0f;
    shoot_control.motor_fric[1].speed_set = 0.0f;
    shoot_control.trigger_speed_set = 0.0f;
    shoot_control.speed_set = 0.0f;
    shoot_control.given_current = 0;
    shoot_control.move_flag = 0;
    shoot_control.trigger_motor_pid.max_out = TRIGGER_READY_PID_MAX_OUT;
    shoot_control.trigger_motor_pid.max_iout = TRIGGER_READY_PID_MAX_IOUT;

    /* Clear accumulated torque on every stopped cycle before braking. */
    PID_clear(&shoot_control.fric_motor_pid[0]);
    PID_clear(&shoot_control.fric_motor_pid[1]);
    PID_clear(&shoot_control.trigger_motor_pid);
    friction_was_enabled = 0;

    if (remote_lost)
    {
      shoot_control.motor_fric[0].give_current = 0;
      shoot_control.motor_fric[1].give_current = 0;
      CAN_cmd_Friction(0, 0, 0, 0);
      return 0;
    }

    /* Zero-speed PID actively brakes a normal Q/E or RC stop. */
    Friction_Control_Loop(&shoot_control);
    CAN_cmd_Friction(shoot_control.motor_fric[0].give_current,
                     shoot_control.motor_fric[1].give_current, 0, 0);
    return 0;
  }

  if (!friction_was_enabled)
  {
    PID_clear(&shoot_control.fric_motor_pid[0]);
    PID_clear(&shoot_control.fric_motor_pid[1]);
    friction_was_enabled = 1;
  }

  shoot_control.shoot_mode = SHOOT_READY_FRIC;
  shoot_control.motor_fric[0].speed_set = shoot_control.fric_speed_max[0];
  shoot_control.motor_fric[1].speed_set = -shoot_control.fric_speed_max[1];

  shoot_trigger_update();
  Friction_Control_Loop(&shoot_control);
  PID_calc(&shoot_control.trigger_motor_pid, shoot_control.speed,
           shoot_control.trigger_speed_set);
  shoot_control.given_current = (int16_t)shoot_control.trigger_motor_pid.out;
  if (!shoot_control.move_flag)
  {
    shoot_control.given_current = 0;
  }

  CAN_cmd_Friction(shoot_control.motor_fric[0].give_current,
                   shoot_control.motor_fric[1].give_current,
                   shoot_control.given_current, 0);
  return shoot_control.given_current;
}

void Friction_Control_Loop(shoot_control_t *control)
{
  uint8_t i;
  fp32 max_speed = 0.0f;
  fp32 scale;

  for (i = 0; i < 2; i++)
  {
    if (fabs(control->motor_fric[i].speed_set) > max_speed)
    {
      max_speed = fabs(control->motor_fric[i].speed_set);
    }
  }
  if (max_speed > MAX_FRIC_SPEED)
  {
    scale = MAX_FRIC_SPEED / max_speed;
    control->motor_fric[0].speed_set *= scale;
    control->motor_fric[1].speed_set *= scale;
  }
  for (i = 0; i < 2; i++)
  {
    PID_calc(&control->fric_motor_pid[i], control->motor_fric[i].speed,
             control->motor_fric[i].speed_set);
    control->motor_fric[i].give_current = (int16_t)control->fric_motor_pid[i].out;
  }
}

static void shoot_command_update(void)
{
  const int8_t rc_switch = shoot_control.shoot_rc->rc.s[SHOOT_RC_MODE_CHANNEL];
  const bool_t q_pressed = (shoot_control.shoot_rc->key.v & SHOOT_ON_KEYBOARD) != 0;
  const bool_t e_pressed = (shoot_control.shoot_rc->key.v & SHOOT_OFF_KEYBOARD) != 0;
  const bool_t mouse_fire = (shoot_control.press_l && !shoot_control.last_press_l) ||
                            (shoot_control.press_r && !shoot_control.last_press_r);
  const bool_t rc_fire = switch_is_down(rc_switch) && !switch_is_down(last_rc_switch);

  if (e_pressed)
  {
    friction_enabled = 0;
  }
  else if (q_pressed)
  {
    friction_enabled = 1;
  }
  else if (switch_is_up(rc_switch) && !switch_is_up(last_rc_switch))
  {
    friction_enabled = !friction_enabled;
  }

  if (mouse_fire || rc_fire)
  {
    trigger_request = 1;
  }
  if (shoot_control.press_l || shoot_control.press_r || switch_is_down(rc_switch))
  {
    if (shoot_control.press_l_time >= 100 || shoot_control.press_r_time >= 100 ||
        shoot_control.rc_s_time >= 100)
    {
      trigger_continuous = 1;
    }
  }
  else
  {
    trigger_continuous = 0;
  }
  last_rc_switch = rc_switch;
}

static void shoot_trigger_update(void)
{
  if (!shoot_control.move_flag && (trigger_request || trigger_continuous) &&
      shoot_control.key == SWITCH_TRIGGER_OFF)
  {
    shoot_control.set_angle = shoot_angle_error(shoot_control.set_angle, 0.0f) +
                              shoot_control.angle + PI_TEN;
    shoot_control.move_flag = 1;
    shoot_control.shoot_mode = SHOOT_BULLET;
    trigger_request = 0;
  }

  if (!shoot_control.move_flag)
  {
    shoot_control.trigger_speed_set = 0.0f;
    return;
  }

  if (shoot_control.key != SWITCH_TRIGGER_OFF)
  {
    shoot_control.trigger_speed_set = 0.0f;
    return;
  }

  if (fabs(shoot_angle_error(shoot_control.set_angle, shoot_control.angle)) <=
      SHOOT_TRIGGER_ANGLE_EPSILON)
  {
    shoot_control.move_flag = 0;
    shoot_control.trigger_speed_set = 0.0f;
    shoot_control.shoot_mode = trigger_continuous ? SHOOT_CONTINUE_BULLET : SHOOT_DONE;
    return;
  }
  trigger_motor_turn_back();
}

static void trigger_motor_turn_back(void)
{
  if (fabs(shoot_control.speed) < BLOCK_TRIGGER_SPEED &&
      shoot_control.block_time < BLOCK_TIME)
  {
    shoot_control.block_time++;
    shoot_control.reverse_time = 0;
  }
  else if (shoot_control.block_time == BLOCK_TIME &&
           shoot_control.reverse_time < REVERSE_TIME)
  {
    shoot_control.reverse_time++;
  }
  else if (fabs(shoot_control.speed) >= BLOCK_TRIGGER_SPEED)
  {
    shoot_control.block_time = 0;
    shoot_control.reverse_time = 0;
  }
  else if (shoot_control.reverse_time >= REVERSE_TIME)
  {
    /* The recovery pulse is complete; resume the normal direction. */
    shoot_control.block_time = 0;
    shoot_control.reverse_time = 0;
  }

  if (shoot_control.block_time >= BLOCK_TIME)
  {
    shoot_control.trigger_speed_set = -TRIGGER_SPEED;
  }
  else
  {
    shoot_control.trigger_speed_set = TRIGGER_SPEED;
  }
}

static fp32 shoot_angle_error(fp32 target, fp32 actual)
{
  fp32 error = target - actual;
  while (error > SHOOT_PI) error -= 2.0f * SHOOT_PI;
  while (error < -SHOOT_PI) error += 2.0f * SHOOT_PI;
  return error;
}

static void shoot_feedback_update(void)
{
  const motor_measure_t *trigger = shoot_control.shoot_motor_measure;
  int32_t ecd_delta;

  shoot_control.speed = trigger->speed_rpm * MOTOR_RPM_TO_SPEED;
  shoot_control.motor_fric[0].speed = shoot_control.motor_fric[0].fric_motor_measure->speed_rpm * M3508_MOTOR_RPM_TO_VECTOR;
  shoot_control.motor_fric[1].speed = shoot_control.motor_fric[1].fric_motor_measure->speed_rpm * M3508_MOTOR_RPM_TO_VECTOR;
  ecd_delta = (int32_t)trigger->ecd - (int32_t)trigger->last_ecd;
  if (ecd_delta > HALF_ECD_RANGE)
  {
    shoot_control.ecd_count--;
  }
  else if (ecd_delta < -HALF_ECD_RANGE)
  {
    shoot_control.ecd_count++;
  }
  if (shoot_control.ecd_count == FULL_COUNT)
  {
    shoot_control.ecd_count = -(FULL_COUNT - 1);
  }
  else if (shoot_control.ecd_count == -FULL_COUNT)
  {
    shoot_control.ecd_count = FULL_COUNT - 1;
  }
  shoot_control.angle = (shoot_control.ecd_count * ECD_RANGE + trigger->ecd) * MOTOR_ECD_TO_ANGLE;
  shoot_control.key = BUTTON_TRIGGER_STATE;

  shoot_control.last_press_l = shoot_control.press_l;
  shoot_control.last_press_r = shoot_control.press_r;
  shoot_control.press_l = shoot_control.shoot_rc->mouse.press_l;
  shoot_control.press_r = shoot_control.shoot_rc->mouse.press_r;
  if (shoot_control.press_l) shoot_control.press_l_time++;
  else shoot_control.press_l_time = 0;
  if (shoot_control.press_r) shoot_control.press_r_time++;
  else shoot_control.press_r_time = 0;
  if (switch_is_down(shoot_control.shoot_rc->rc.s[SHOOT_RC_MODE_CHANNEL])) shoot_control.rc_s_time++;
  else shoot_control.rc_s_time = 0;
}
