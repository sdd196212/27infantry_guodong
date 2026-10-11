#ifndef SHOOT_H
#define SHOOT_H

/*
 * 射击机构控制接口。
 * CAN2 / 0x1FF 的槽位固定为：右摩擦轮 0x205（正方向）、左摩擦轮
 * 0x206（负方向）、拨弹电机 0x207（负方向）。无力(0)条件始终优先，
 * 停止(1)、键鼠(2)、调试(3)由新指令切换，不因发弹等待时间自动退出。
 */
#include "struct_typedef.h"
#include "CAN_receive.h"
#include "gimbal_task.h"
#include "remote.h"
#include "user_lib.h"
#include "shoot_heat_control.h"

/* 输入与控制周期：物理右拨杆为 s[0]，物理左拨杆为 s[1]。 */
#define SHOOT_RC_MODE_CHANNEL 0
#define SHOOT_RC_DEBUG_CHANNEL 1
#define SHOOT_CONTROL_TIME GIMBAL_CONTROL_TIME
#define SHOOT_ON_KEYBOARD KEY_PRESSED_OFFSET_Q
#define SHOOT_OFF_KEYBOARD KEY_PRESSED_OFFSET_E

/*
 * 控制循环禁止默认打印：shoot_control_loop() 在高优先级 gimbal_task 中每
 * 1 ms 调用一次，printf 会通过 USART1 忙等发送，可能阻塞整个任务并让裁判
 * USART6 的普通优先级接收任务无法运行。需要调试时应改为低频、独立任务输出。
 */
#ifndef SHOOT_DEBUG_PRINT
#define SHOOT_DEBUG_PRINT 0
#endif

/* 编码器反馈换算。 */
#define HALF_ECD_RANGE 4096
#define ECD_RANGE 8191
#define FULL_COUNT 18
#define MOTOR_ECD_TO_ANGLE 0.000021305288720633905968306772076277f

/*
 * 固定目标转速，单位均为电机转子 RPM，与 CAN speed_rpm 一致，
 * 不是减速器输出轴转速。摩擦轮取正值，右轮使用正号、左轮使用负号。
 * 普通拨弹与三连发分别配置负向转速；堵转反转统一取普通拨弹转速的相反数。
 */
#define FRIC_SPEED_RPM 6500.0f
#define TRIGGER_SPEED_RPM (-1400.0f)
#define TRIGGER_BURST_SPEED_RPM (-3000.0f) /* 仅三连发正常拨弹使用，反转恢复后继续使用。 */

/* 微动开关低电平有效：按下表示上膛，释放表示完成一发。 */
#define SWITCH_TRIGGER_ON 0
#define SWITCH_TRIGGER_OFF 1
#define SHOOT_SWITCH_DEBOUNCE_TIME 3
#define SHOOT_CONTINUOUS_DELAY 100

/* 旧接口兼容常量：自动超时停机已取消，控制逻辑不再使用此值。 */
#define SHOOT_TRIGGER_TIMEOUT 3000

/* 拨弹反馈绝对值低于此 RPM 阈值时累计堵转时间；时间单位为 ms。 */
#define BLOCK_TRIGGER_SPEED_RPM 343.7747f
#define BLOCK_TIME 700
#define REVERSE_TIME 600
#define PI_TEN 0.314f

/*
 * 拨弹速度 PID：误差单位已统一为 RPM。
 * 原 Kp/Ki/Kd 均乘以 0.002908882086657216，保持相同误差对应的电流。
 * MAX_OUT/MAX_IOUT 是 CAN 电流指令限幅，不是转速上下限，继续保留。
 */
#define TRIGGER_SPEED_PID_KP 2.5f
#define TRIGGER_SPEED_PID_KI 0.1f
#define TRIGGER_SPEED_PID_KD 0.0f
#define TRIGGER_BULLET_PID_MAX_OUT 10000.0f
#define TRIGGER_BULLET_PID_MAX_IOUT 9000.0f
#define TRIGGER_READY_PID_MAX_OUT 10000.0f
#define TRIGGER_READY_PID_MAX_IOUT 7000.0f

/* 摩擦轮速度 PID：原增益乘以 0.0004158097489034945，误差单位为 RPM。
 * 积分和微分仍按原控制周期计算，电流输出及积分限幅保持不变。 */
#define FRICTION_MOTOR_LEFT_SPEED_PID_KP 6.24f
#define FRICTION_MOTOR_LEFT_SPEED_PID_KI 0.004f
#define FRICTION_MOTOR_LEFT_SPEED_PID_KD 0.0f
#define FRICTION_MOTOR_LEFT_SPEED_PID_MAX_OUT 16000.0f
#define FRICTION_MOTOR_LEFT_SPEED_PID_MAX_IOUT 2000.0f
#define FRICTION_MOTOR_RIGHT_SPEED_PID_KP 6.24f
#define FRICTION_MOTOR_RIGHT_SPEED_PID_KI 0.004f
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
  fp32 speed;     /* CAN 反馈的电机转子转速，RPM。 */
  fp32 speed_set; /* 电机转子目标转速，RPM；符号表示方向。 */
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

  /* 拨弹目标与反馈均为电机转子 RPM；角度仍沿用原编码器换算。 */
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

  /* 三发余量和堵转反转状态；旧超时字段仅为接口兼容而保留。 */
  uint16_t block_time;
  uint16_t reverse_time;
  uint16_t trigger_time;   /* 已停用的超时计时器，模块内保持为0。 */
  uint8_t burst_remaining;
  bool_t trigger_timeout; /* 已停用的超时标志，模块内不再置位。 */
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
  shoot_heat_control_t heat_control;
} shoot_control_t;

extern void shoot_init(void);
extern int16_t shoot_control_loop(void);
extern void Friction_Control_Loop(shoot_control_t *fric_move_control_loop);

#endif
