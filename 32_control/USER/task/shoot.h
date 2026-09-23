#ifndef SHOOT_H
#define SHOOT_H

/*
 * 射击机构控制接口。
 * CAN2 / 0x1FF 的槽位固定为：右摩擦轮 0x205（正方向）、左摩擦轮
 * 0x206（负方向）、拨弹电机 0x207（负方向）。主状态优先级为：
 * 无力(0) > 停止(1) > 键鼠(2) > 调试(3)。
 */
#include "struct_typedef.h"
#include "CAN_receive.h"
#include "gimbal_task.h"
#include "remote.h"
#include "user_lib.h"

/* 输入与控制周期：物理右拨杆为 s[0]，物理左拨杆为 s[1]。 */
#define SHOOT_RC_MODE_CHANNEL 0
#define SHOOT_RC_DEBUG_CHANNEL 1
#define SHOOT_CONTROL_TIME GIMBAL_CONTROL_TIME
#define SHOOT_ON_KEYBOARD KEY_PRESSED_OFFSET_Q
#define SHOOT_OFF_KEYBOARD KEY_PRESSED_OFFSET_E

/* 编码器反馈换算。 */
#define HALF_ECD_RANGE 4096
#define ECD_RANGE 8191
#define FULL_COUNT 18
#define MOTOR_RPM_TO_SPEED 0.00290888208665721596153948461415f
#define MOTOR_ECD_TO_ANGLE 0.000021305288720633905968306772076277f

/* 电机方向和目标速度：这些符号方向已按当前机械安装确认。 */
#define TRIGGER_SPEED (-4.0f)
#define CONTINUE_TRIGGER_SPEED (-8.0f)
#define READY_TRIGGER_SPEED (-4.0f)
#define FRIC_SPEED_MAX 2.7f
#define MAX_FRIC_SPEED 3.0f

/* 微动开关低电平有效：按下表示上膛，释放表示完成一发。 */
#define SWITCH_TRIGGER_ON 0
#define SWITCH_TRIGGER_OFF 1
#define SHOOT_SWITCH_DEBOUNCE_TIME 3
#define SHOOT_TRIGGER_TIMEOUT 3000
#define SHOOT_CONTINUOUS_DELAY 100

/* 堵转判断和自动反转参数，单位为 1 ms 控制周期。 */
#define BLOCK_TRIGGER_SPEED 1.0f
#define BLOCK_TIME 700
#define REVERSE_TIME 600
#define PI_TEN 0.314f

/* 拨弹位置 PID。 */
#define TRIGGER_ANGLE_PID_KP 800.0f
#define TRIGGER_ANGLE_PID_KI 0.5f
#define TRIGGER_ANGLE_PID_KD 1.0f
#define TRIGGER_BULLET_PID_MAX_OUT 10000.0f
#define TRIGGER_BULLET_PID_MAX_IOUT 9000.0f
#define TRIGGER_READY_PID_MAX_OUT 10000.0f
#define TRIGGER_READY_PID_MAX_IOUT 7000.0f

/* 两个摩擦轮速度 PID。 */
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

/* 旧接口兼容状态，仅用于已有调试代码；主逻辑使用 shoot_state。 */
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

/* 四个主状态，数值不可随意调整。 */
typedef enum
{
  SHOOT_STATE_POWERLESS = 0, /* 三个电机零电流。 */
  SHOOT_STATE_STOP = 1,      /* 三个电机零速闭环制动。 */
  SHOOT_STATE_KEY_MOUSE = 2, /* Q 开启，鼠标控制发弹。 */
  SHOOT_STATE_DEBUG = 3,     /* 物理左拨杆上档，持续运行。 */
} shoot_state_e;

/* 键鼠模式的发弹子状态。 */
typedef enum
{
  SHOOT_FIRE_IDLE = 0,
  SHOOT_FIRE_SINGLE,       /* 左键点按一次。 */
  SHOOT_FIRE_BURST,        /* 右键一次三发。 */
  SHOOT_FIRE_CONTINUOUS,   /* 左键持续按住。 */
} shoot_fire_mode_e;

/* 一个摩擦轮的反馈、目标和输出电流。 */
typedef struct
{
  const motor_measure_t *fric_motor_measure;
  fp32 speed;
  fp32 speed_set;
  int16_t give_current;
} fric_motor_t;

/* 射击任务跨控制周期保存的全部状态。 */
typedef struct
{
  /* 状态、遥控器和电机反馈指针。 */
  shoot_mode_e shoot_mode;
  shoot_state_e shoot_state;
  shoot_fire_mode_e fire_mode;
  const RC_ctrl_t *shoot_rc;
  const motor_measure_t *shoot_motor_measure;

  /* 摩擦轮和拨弹电机 PID。 */
  fric_motor_t motor_fric[2];
  pid_type_def trigger_motor_pid;
  pid_type_def fric_motor_pid[2];
  fp32 fric_speed_max[2];
  fp32 fric_speed_min[2];

  /* 拨弹目标、反馈、角度和最终输出电流。 */
  fp32 trigger_speed_set;
  fp32 speed;
  fp32 speed_set;
  fp32 angle;
  fp32 set_angle;
  int16_t given_current;
  int8_t ecd_count;

  /* 鼠标、遥控器输入及按键持续时间。 */
  bool_t press_l;
  bool_t press_r;
  bool_t last_press_l;
  bool_t last_press_r;
  uint16_t press_l_time;
  uint16_t press_r_time;
  uint16_t rc_s_time;

  /* 拨弹周期、三发余量、堵转反转和超时保护。 */
  uint16_t block_time;
  uint16_t reverse_time;
  uint16_t trigger_time;
  uint8_t burst_remaining;
  bool_t trigger_timeout;
  bool_t trigger_active;
  bool_t reverse_active;
  bool_t move_flag;

  /* 微动开关消抖，以及“按下后释放”的有效计数资格。 */
  bool_t switch_armed;
  bool_t switch_raw;
  bool_t switch_stable;
  uint8_t switch_stable_time;
  bool_t switch_press_event;
  bool_t switch_release_event;
  bool_t key;

  /* 兼容旧代码保留的字段。 */
  uint8_t key_time;
} shoot_control_t;

extern void shoot_init(void);
extern int16_t shoot_control_loop(void);
extern void Friction_Control_Loop(shoot_control_t *fric_move_control_loop);

#endif
