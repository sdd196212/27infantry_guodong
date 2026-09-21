#ifndef SHOOT_H
#define SHOOT_H

#include "struct_typedef.h"
#include "CAN_receive.h"
#include "gimbal_task.h"
#include "remote.h"
#include "user_lib.h"

#define SHOOT_RC_MODE_CHANNEL 1
#define SHOOT_CONTROL_TIME GIMBAL_CONTROL_TIME
#define SHOOT_ON_KEYBOARD KEY_PRESSED_OFFSET_Q
#define SHOOT_OFF_KEYBOARD KEY_PRESSED_OFFSET_E

#define HALF_ECD_RANGE 4096
#define ECD_RANGE 8191
#define MOTOR_RPM_TO_SPEED 0.00290888208665721596153948461415f
#define MOTOR_ECD_TO_ANGLE 0.000021305288720633905968306772076277f
#define FULL_COUNT 18

/* Keep the established motor directions. */
#define TRIGGER_SPEED (-4.0f)
#define CONTINUE_TRIGGER_SPEED (-8.0f)
#define READY_TRIGGER_SPEED (-4.0f)
#define FRIC_SPEED_MAX 2.7f
#define MAX_FRIC_SPEED 3.0f
#define SWITCH_TRIGGER_ON 0
#define SWITCH_TRIGGER_OFF 1

/* Trigger anti-stall behavior. */
#define BLOCK_TRIGGER_SPEED 1.0f
#define BLOCK_TIME 700
#define REVERSE_TIME 600
#define PI_TEN 0.314f
#define SHOOT_SWITCH_DEBOUNCE_TIME 3
#define SHOOT_TRIGGER_TIMEOUT 3000
#define SHOOT_CONTINUOUS_DELAY 100

#define TRIGGER_ANGLE_PID_KP 800.0f
#define TRIGGER_ANGLE_PID_KI 0.5f
#define TRIGGER_ANGLE_PID_KD 1.0f
#define TRIGGER_BULLET_PID_MAX_OUT 10000.0f
#define TRIGGER_BULLET_PID_MAX_IOUT 9000.0f
#define TRIGGER_READY_PID_MAX_OUT 10000.0f
#define TRIGGER_READY_PID_MAX_IOUT 7000.0f

#define FRICTION_MOTOR_LEFT_SPEED_PID_KP 15000.0f
#define FRICTION_MOTOR_LEFT_SPEED_PID_KI 10.0f
#define FRICTION_MOTOR_LEFT_SPEED_PID_KD 0.0f
#define FRICTION_MOTOR_LEFT_SPEED_PID_MAX_OUT 16000.0f
#define FRICTION_MOTOR_LEFT_SPEED_PID_MAX_IOUT 2000.0f
#define FRICTION_MOTOR_RIGHT_SPEED_PID_KP 15000.0f
#define FRICTION_MOTOR_RIGHT_SPEED_PID_KI 10.0f
#define FRICTION_MOTOR_RIGHT_SPEED_PID_KD 0.0f
#define FRICTION_MOTOR_RIGHT_SPEED_PID_MAX_OUT 16000.0f
#define FRICTION_MOTOR_RIGHT_SPEED_PID_MAX_IOUT 2000.0f

typedef enum
{
  SHOOT_STOP = 0,
  SHOOT_READY_FRIC,
  SHOOT_READY_BULLET,
  SHOOT_READY,
  SHOOT_BULLET,
  SHOOT_CONTINUE_BULLET,
  SHOOT_DONE,
} shoot_mode_e;

/* Public state values are fixed for diagnostics and other task interfaces. */
typedef enum
{
  SHOOT_STATE_POWERLESS = 0,
  SHOOT_STATE_STOP = 1,
  SHOOT_STATE_KEY_MOUSE = 2,
  SHOOT_STATE_DEBUG = 3,
} shoot_state_e;

typedef enum
{
  SHOOT_FIRE_IDLE = 0,
  SHOOT_FIRE_SINGLE,
  SHOOT_FIRE_BURST,
  SHOOT_FIRE_CONTINUOUS,
} shoot_fire_mode_e;

typedef struct
{
  const motor_measure_t *fric_motor_measure;
  fp32 speed;
  fp32 speed_set;
  int16_t give_current;
} fric_motor_t;

typedef struct
{
  shoot_mode_e shoot_mode;
  shoot_state_e shoot_state;
  shoot_fire_mode_e fire_mode;
  const RC_ctrl_t *shoot_rc;
  const motor_measure_t *shoot_motor_measure;
  fric_motor_t motor_fric[2];
  pid_type_def trigger_motor_pid;
  pid_type_def fric_motor_pid[2];
  fp32 fric_speed_max[2];
  fp32 fric_speed_min[2];
  fp32 trigger_speed_set;
  fp32 speed;
  fp32 speed_set;
  fp32 angle;
  fp32 set_angle;
  int16_t given_current;
  int8_t ecd_count;
  bool_t press_l;
  bool_t press_r;
  bool_t last_press_l;
  bool_t last_press_r;
  uint16_t press_l_time;
  uint16_t press_r_time;
  uint16_t rc_s_time;
  uint16_t block_time;
  uint16_t reverse_time;
  uint16_t trigger_time;
  uint8_t burst_remaining;
  bool_t trigger_timeout;
  bool_t trigger_active;
  bool_t switch_armed;
  bool_t reverse_active;
  bool_t switch_raw;
  bool_t switch_stable;
  uint8_t switch_stable_time;
  bool_t switch_press_event;
  bool_t switch_release_event;
  bool_t move_flag;
  bool_t key;
  uint8_t key_time;
} shoot_control_t;

extern void shoot_init(void);
extern int16_t shoot_control_loop(void);
extern void Friction_Control_Loop(shoot_control_t *fric_move_control_loop);

#endif
