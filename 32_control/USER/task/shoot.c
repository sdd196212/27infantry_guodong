#include "shoot.h"
#include "user_c.h"
#include <string.h>

#define BUTTON_TRIGGER_STATE HAL_GPIO_ReadPin(BUTTON_TRIG_GPIO_Port, BUTTON_TRIG_Pin)

shoot_control_t shoot_control;

static uint16_t last_keys;
static uint16_t last_trigger_ecd;
static uint8_t last_left_switch;
static bool_t left_mouse_ready;
static bool_t right_mouse_ready;

static void shoot_feedback_update(void);
static void shoot_command_update(void);
static void shoot_trigger_update(void);
static void shoot_enter_state(shoot_state_e state);
static void trigger_motor_turn_back(void);

void shoot_init(void)
{
  static const fp32 trigger_pid[3] = {
      TRIGGER_ANGLE_PID_KP, TRIGGER_ANGLE_PID_KI, TRIGGER_ANGLE_PID_KD};
  static const fp32 right_friction_pid[3] = {
      FRICTION_MOTOR_RIGHT_SPEED_PID_KP, FRICTION_MOTOR_RIGHT_SPEED_PID_KI,
      FRICTION_MOTOR_RIGHT_SPEED_PID_KD};
  static const fp32 left_friction_pid[3] = {
      FRICTION_MOTOR_LEFT_SPEED_PID_KP, FRICTION_MOTOR_LEFT_SPEED_PID_KI,
      FRICTION_MOTOR_LEFT_SPEED_PID_KD};

  memset(&shoot_control, 0, sizeof(shoot_control));
  shoot_control.shoot_state = SHOOT_STATE_POWERLESS;
  shoot_control.shoot_rc = get_remote_control_point();
  shoot_control.shoot_motor_measure = get_trigger_motor_measure_point();
  /* CAN2 0x1FF: slot 0 = 0x205/right (+), slot 1 = 0x206/left (-). */
  shoot_control.motor_fric[0].fric_motor_measure = get_friction_rigth_motor_measure_point();
  shoot_control.motor_fric[1].fric_motor_measure = get_friction_left_motor_measure_point();

  PID_init(&shoot_control.trigger_motor_pid, PID_POSITION, trigger_pid,
           TRIGGER_READY_PID_MAX_OUT, TRIGGER_READY_PID_MAX_IOUT);
  PID_init(&shoot_control.fric_motor_pid[0], PID_POSITION, right_friction_pid,
           FRICTION_MOTOR_RIGHT_SPEED_PID_MAX_OUT, FRICTION_MOTOR_RIGHT_SPEED_PID_MAX_IOUT);
  PID_init(&shoot_control.fric_motor_pid[1], PID_POSITION, left_friction_pid,
           FRICTION_MOTOR_LEFT_SPEED_PID_MAX_OUT, FRICTION_MOTOR_LEFT_SPEED_PID_MAX_IOUT);
  shoot_control.fric_speed_max[0] = shoot_control.fric_speed_max[1] = FRIC_SPEED_MAX;
  shoot_control.fric_speed_min[0] = shoot_control.fric_speed_min[1] = FRIC_SPEED_MAX;

  last_keys = shoot_control.shoot_rc->key.v;
  last_left_switch = shoot_control.shoot_rc->rc.s[0];
  last_trigger_ecd = shoot_control.shoot_motor_measure->ecd;
  left_mouse_ready = right_mouse_ready = 0;
  shoot_control.switch_raw = BUTTON_TRIGGER_STATE;
  shoot_control.switch_stable = SWITCH_TRIGGER_OFF;
  shoot_feedback_update();
  shoot_control.set_angle = shoot_control.angle;
}

int16_t shoot_control_loop(void)
{
  shoot_feedback_update();
  shoot_command_update();

  if (shoot_control.shoot_state == SHOOT_STATE_KEY_MOUSE ||
      shoot_control.shoot_state == SHOOT_STATE_DEBUG)
  {
    shoot_trigger_update();
  }

  /* Compute outputs after trigger processing: a timeout brakes this cycle. */
  if (shoot_control.shoot_state == SHOOT_STATE_POWERLESS)
  {
    shoot_control.motor_fric[0].speed_set = shoot_control.motor_fric[1].speed_set = 0.0f;
    shoot_control.trigger_speed_set = shoot_control.speed_set = 0.0f;
    shoot_control.motor_fric[0].give_current = shoot_control.motor_fric[1].give_current = 0;
    shoot_control.given_current = 0;
    PID_clear(&shoot_control.fric_motor_pid[0]);
    PID_clear(&shoot_control.fric_motor_pid[1]);
    PID_clear(&shoot_control.trigger_motor_pid);
    CAN_cmd_Friction(0, 0, 0, 0);
    return 0;
  }

  if (shoot_control.shoot_state == SHOOT_STATE_STOP)
  {
    shoot_control.motor_fric[0].speed_set = shoot_control.motor_fric[1].speed_set = 0.0f;
    shoot_control.trigger_speed_set = 0.0f;
  }
  else
  {
    shoot_control.motor_fric[0].speed_set = shoot_control.fric_speed_max[0];
    shoot_control.motor_fric[1].speed_set = -shoot_control.fric_speed_max[1];
  }
  Friction_Control_Loop(&shoot_control);

  if (!shoot_control.trigger_active)
  {
    /* Discard drive integral before zero-speed braking, including between shots. */
    PID_clear(&shoot_control.trigger_motor_pid);
  }
  shoot_control.trigger_motor_pid.max_out = shoot_control.trigger_active
      ? TRIGGER_BULLET_PID_MAX_OUT : TRIGGER_READY_PID_MAX_OUT;
  shoot_control.trigger_motor_pid.max_iout = shoot_control.trigger_active
      ? TRIGGER_BULLET_PID_MAX_IOUT : TRIGGER_READY_PID_MAX_IOUT;
  shoot_control.speed_set = shoot_control.trigger_speed_set;
  PID_calc(&shoot_control.trigger_motor_pid, shoot_control.speed, shoot_control.speed_set);
  shoot_control.given_current = (int16_t)shoot_control.trigger_motor_pid.out;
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
      max_speed = fabs(control->motor_fric[i].speed_set);
  }
  if (max_speed > MAX_FRIC_SPEED)
  {
    scale = MAX_FRIC_SPEED / max_speed;
    control->motor_fric[0].speed_set *= scale;
    control->motor_fric[1].speed_set *= scale;
  }
  for (i = 0; i < 2; i++)
  {
    if (control->motor_fric[i].speed_set == 0.0f)
      PID_clear(&control->fric_motor_pid[i]);
    PID_calc(&control->fric_motor_pid[i], control->motor_fric[i].speed,
             control->motor_fric[i].speed_set);
    control->motor_fric[i].give_current = (int16_t)control->fric_motor_pid[i].out;
  }
}

static void shoot_command_update(void)
{
  const uint8_t right_switch = shoot_control.shoot_rc->rc.s[SHOOT_RC_MODE_CHANNEL];
  const uint8_t left_switch = shoot_control.shoot_rc->rc.s[0];
  const uint16_t keys = shoot_control.shoot_rc->key.v;
  const bool_t q_edge = (keys & SHOOT_ON_KEYBOARD) && !(last_keys & SHOOT_ON_KEYBOARD);
  const bool_t left_up_edge = switch_is_up(left_switch) && !switch_is_up(last_left_switch);

  /* Consume edges even when blocked; never replay commands after recovery. */
  last_keys = keys;
  last_left_switch = left_switch;
  if (toe_is_error(DBUS_TOE) ||
      (!switch_is_up(right_switch) && !switch_is_mid(right_switch)))
  {
    shoot_enter_state(SHOOT_STATE_POWERLESS);
    return;
  }
  if (shoot_control.shoot_state == SHOOT_STATE_POWERLESS)
  {
    shoot_enter_state(SHOOT_STATE_STOP);
    return;
  }

  /* Priority 0 > 1 > 2 > 3 applies to competing transition requests. */
  if ((keys & SHOOT_OFF_KEYBOARD) ||
      (left_up_edge && shoot_control.shoot_state == SHOOT_STATE_DEBUG))
    shoot_enter_state(SHOOT_STATE_STOP);
  else if (q_edge)
    shoot_enter_state(SHOOT_STATE_KEY_MOUSE);
  else if (left_up_edge && shoot_control.shoot_state == SHOOT_STATE_STOP)
    shoot_enter_state(SHOOT_STATE_DEBUG);
}

static void shoot_trigger_update(void)
{
  bool_t was_reversing;
  const bool_t debug = shoot_control.shoot_state == SHOOT_STATE_DEBUG;

  if (debug)
    shoot_control.fire_mode = SHOOT_FIRE_CONTINUOUS;
  else
  {
    if (shoot_control.fire_mode == SHOOT_FIRE_BURST)
    {
      /* Ignore, rather than queue, left-button commands during a fixed burst. */
      if (shoot_control.press_l) left_mouse_ready = 0;
      shoot_control.press_l_time = 0;
    }
    if (shoot_control.fire_mode == SHOOT_FIRE_IDLE)
    {
      if (right_mouse_ready && shoot_control.press_r && !shoot_control.last_press_r)
      {
        shoot_control.fire_mode = SHOOT_FIRE_BURST;
        shoot_control.burst_remaining = 3;
        if (shoot_control.press_l) left_mouse_ready = 0;
        shoot_control.press_l_time = 0;
      }
      else if (left_mouse_ready && shoot_control.press_l && !shoot_control.last_press_l)
      {
        shoot_control.fire_mode = SHOOT_FIRE_SINGLE;
        shoot_control.burst_remaining = 1;
      }
    }
    if (shoot_control.fire_mode != SHOOT_FIRE_BURST && left_mouse_ready &&
        shoot_control.press_l && shoot_control.press_l_time >= SHOOT_CONTINUOUS_DELAY)
    {
      shoot_control.fire_mode = SHOOT_FIRE_CONTINUOUS;
      shoot_control.burst_remaining = 0;
    }
    if (shoot_control.fire_mode == SHOOT_FIRE_CONTINUOUS && shoot_control.press_r)
      right_mouse_ready = 0;
  }

  if (!shoot_control.trigger_active && shoot_control.fire_mode != SHOOT_FIRE_IDLE)
  {
    shoot_control.trigger_active = shoot_control.move_flag = 1;
    shoot_control.trigger_time = 0;
    shoot_control.block_time = shoot_control.reverse_time = 0;
    shoot_control.reverse_active = 0;
    shoot_control.switch_armed = 0;
    PID_clear(&shoot_control.trigger_motor_pid);
  }
  if (!shoot_control.trigger_active)
  {
    shoot_control.trigger_speed_set = 0.0f;
    return;
  }

  shoot_control.trigger_time += SHOOT_CONTROL_TIME;
  if (shoot_control.trigger_time >= SHOOT_TRIGGER_TIMEOUT)
  {
    shoot_enter_state(SHOOT_STATE_STOP);
    shoot_control.trigger_timeout = 1;
    return;
  }

  was_reversing = shoot_control.reverse_active;
  trigger_motor_turn_back();
  shoot_control.shoot_mode = shoot_control.fire_mode == SHOOT_FIRE_CONTINUOUS
      ? SHOOT_CONTINUE_BULLET : SHOOT_BULLET;
  if (was_reversing || shoot_control.reverse_active || shoot_control.speed > 0.0f)
  {
    /* A release during reverse/coasting is not a shot. Require a fresh stable
     * pressed level after normal motion resumes, even if the pin stayed low. */
    shoot_control.switch_armed = 0;
    shoot_control.switch_stable_time = 0;
    return;
  }
  if (shoot_control.switch_stable == SWITCH_TRIGGER_ON &&
      shoot_control.switch_raw == SWITCH_TRIGGER_ON &&
      shoot_control.switch_stable_time >= SHOOT_SWITCH_DEBOUNCE_TIME)
    shoot_control.switch_armed = 1;

  if (shoot_control.switch_release_event && shoot_control.switch_armed)
  {
    shoot_control.switch_armed = 0;
    shoot_control.trigger_time = 0;
    shoot_control.block_time = 0;
    if (shoot_control.burst_remaining > 0)
      shoot_control.burst_remaining--;
    if ((shoot_control.fire_mode != SHOOT_FIRE_CONTINUOUS && !shoot_control.burst_remaining) ||
        (shoot_control.fire_mode == SHOOT_FIRE_CONTINUOUS && !debug && !shoot_control.press_l))
    {
      shoot_control.fire_mode = SHOOT_FIRE_IDLE;
      shoot_control.trigger_active = shoot_control.move_flag = 0;
      shoot_control.trigger_speed_set = 0.0f;
      shoot_control.shoot_mode = SHOOT_DONE;
    }
  }
}

static void trigger_motor_turn_back(void)
{
  if (shoot_control.reverse_active)
  {
    shoot_control.reverse_time += SHOOT_CONTROL_TIME;
    if (shoot_control.reverse_time >= REVERSE_TIME)
    {
      shoot_control.reverse_active = 0;
      shoot_control.block_time = shoot_control.reverse_time = 0;
      PID_clear(&shoot_control.trigger_motor_pid);
    }
  }
  else if (fabs(shoot_control.speed) < BLOCK_TRIGGER_SPEED)
  {
    shoot_control.block_time += SHOOT_CONTROL_TIME;
    if (shoot_control.block_time >= BLOCK_TIME)
    {
      shoot_control.reverse_active = 1;
      shoot_control.reverse_time = 0;
      PID_clear(&shoot_control.trigger_motor_pid);
    }
  }
  else
    shoot_control.block_time = 0;

  /* Preserve the established normal negative direction and recovery speed. */
  shoot_control.trigger_speed_set = shoot_control.reverse_active ? -TRIGGER_SPEED : TRIGGER_SPEED;
}

static void shoot_enter_state(shoot_state_e state)
{
  if (shoot_control.shoot_state == state) return;
  shoot_control.shoot_state = state;
  shoot_control.fire_mode = SHOOT_FIRE_IDLE;
  shoot_control.burst_remaining = 0;
  shoot_control.trigger_active = shoot_control.move_flag = 0;
  shoot_control.trigger_time = shoot_control.block_time = shoot_control.reverse_time = 0;
  shoot_control.trigger_speed_set = shoot_control.speed_set = 0.0f;
  shoot_control.reverse_active = shoot_control.switch_armed = 0;
  shoot_control.press_l_time = shoot_control.press_r_time = 0;
  left_mouse_ready = !shoot_control.press_l;
  right_mouse_ready = !shoot_control.press_r;
  if (state == SHOOT_STATE_KEY_MOUSE || state == SHOOT_STATE_DEBUG)
    shoot_control.trigger_timeout = 0;
  shoot_control.shoot_mode = (state == SHOOT_STATE_POWERLESS || state == SHOOT_STATE_STOP)
      ? SHOOT_STOP : SHOOT_READY_FRIC;
  PID_clear(&shoot_control.trigger_motor_pid);
  PID_clear(&shoot_control.fric_motor_pid[0]);
  PID_clear(&shoot_control.fric_motor_pid[1]);
}

static void shoot_feedback_update(void)
{
  const motor_measure_t *trigger = shoot_control.shoot_motor_measure;
  const bool_t raw_key = BUTTON_TRIGGER_STATE;
  int32_t ecd_delta = (int32_t)trigger->ecd - last_trigger_ecd;
  last_trigger_ecd = trigger->ecd;
  shoot_control.speed = trigger->speed_rpm * MOTOR_RPM_TO_SPEED;
  shoot_control.motor_fric[0].speed = shoot_control.motor_fric[0].fric_motor_measure->speed_rpm * M3508_MOTOR_RPM_TO_VECTOR;
  shoot_control.motor_fric[1].speed = shoot_control.motor_fric[1].fric_motor_measure->speed_rpm * M3508_MOTOR_RPM_TO_VECTOR;
  if (ecd_delta > HALF_ECD_RANGE) shoot_control.ecd_count--;
  else if (ecd_delta < -HALF_ECD_RANGE) shoot_control.ecd_count++;
  if (shoot_control.ecd_count == FULL_COUNT) shoot_control.ecd_count = -(FULL_COUNT - 1);
  else if (shoot_control.ecd_count == -FULL_COUNT) shoot_control.ecd_count = FULL_COUNT - 1;
  shoot_control.angle = (shoot_control.ecd_count * ECD_RANGE + trigger->ecd) * MOTOR_ECD_TO_ANGLE;

  shoot_control.switch_press_event = shoot_control.switch_release_event = 0;
  if (raw_key != shoot_control.switch_raw)
  {
    shoot_control.switch_raw = raw_key;
    shoot_control.switch_stable_time = SHOOT_CONTROL_TIME;
  }
  else if (shoot_control.switch_stable_time < SHOOT_SWITCH_DEBOUNCE_TIME)
    shoot_control.switch_stable_time += SHOOT_CONTROL_TIME;
  if (shoot_control.switch_stable_time >= SHOOT_SWITCH_DEBOUNCE_TIME &&
      shoot_control.switch_stable != shoot_control.switch_raw)
  {
    shoot_control.switch_press_event = raw_key == SWITCH_TRIGGER_ON;
    shoot_control.switch_release_event = raw_key == SWITCH_TRIGGER_OFF;
    shoot_control.switch_stable = raw_key;
  }
  shoot_control.key = shoot_control.switch_stable;

  shoot_control.last_press_l = shoot_control.press_l;
  shoot_control.last_press_r = shoot_control.press_r;
  shoot_control.press_l = shoot_control.shoot_rc->mouse.press_l;
  shoot_control.press_r = shoot_control.shoot_rc->mouse.press_r;
  if (!shoot_control.press_l) left_mouse_ready = 1;
  if (!shoot_control.press_r) right_mouse_ready = 1;
  if (!shoot_control.press_l || !left_mouse_ready) shoot_control.press_l_time = 0;
  else if (shoot_control.press_l_time < SHOOT_CONTINUOUS_DELAY)
    shoot_control.press_l_time += SHOOT_CONTROL_TIME;
  if (!shoot_control.press_r || !right_mouse_ready) shoot_control.press_r_time = 0;
  else if (shoot_control.press_r_time < SHOOT_CONTINUOUS_DELAY)
    shoot_control.press_r_time += SHOOT_CONTROL_TIME;
}
