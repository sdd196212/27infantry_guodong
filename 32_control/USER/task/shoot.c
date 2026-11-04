/**
 * @file shoot.c
 * @brief RoboMaster 射击机构控制：摩擦轮、拨弹电机和微动开关状态机。
 *
 * 每个控制周期按“采集反馈 -> 仲裁模式 -> 更新发弹 -> 输出 CAN 电流”的顺序运行。
 * 状态 0 直接输出零电流，状态 1 使用零速 PID 制动，状态 2/3 才允许拨弹。
 */

#include "shoot.h"
#include "user_c.h"
#include "referee.h"
#include <string.h>

#define BUTTON_TRIGGER_STATE HAL_GPIO_ReadPin(BUTTON_TRIG_GPIO_Port, BUTTON_TRIG_Pin)

shoot_control_t shoot_control;

/* 输入边沿和微动开关消抖使用的跨周期数据。 */
static uint16_t last_keys;
static uint16_t last_trigger_ecd;
static uint8_t last_right_switch;
static uint8_t last_left_switch;
/* 左拨杆每次上档沿翻转一次：0->状态3，1->状态1。 */
static bool_t debug_toggle;
/* 防止切换模式时已经按住的鼠标键被误识别为新指令。 */
static bool_t left_mouse_ready;
static bool_t right_mouse_ready;

/* 内部函数按控制流程排列，便于从主循环向下阅读。 */
static void shoot_feedback_update(void);
static void shoot_command_update(void);
static void shoot_trigger_update(void);
static void shoot_enter_state(shoot_state_e state);
static void trigger_motor_turn_back(void);

/**
 * @brief 初始化射击控制器、PID 和输入边沿状态。
 * @note 上电默认进入无力状态，必须先离开右拨杆下档，再通过新指令启动。
 */
void shoot_init(void)
{
  static const fp32 trigger_pid[3] = {
      TRIGGER_SPEED_PID_KP, TRIGGER_SPEED_PID_KI, TRIGGER_SPEED_PID_KD};
  static const fp32 right_friction_pid[3] = {
      FRICTION_MOTOR_RIGHT_SPEED_PID_KP, FRICTION_MOTOR_RIGHT_SPEED_PID_KI,
      FRICTION_MOTOR_RIGHT_SPEED_PID_KD};
  static const fp32 left_friction_pid[3] = {
      FRICTION_MOTOR_LEFT_SPEED_PID_KP, FRICTION_MOTOR_LEFT_SPEED_PID_KI,
      FRICTION_MOTOR_LEFT_SPEED_PID_KD};

  memset(&shoot_control, 0, sizeof(shoot_control));
  shoot_control.shoot_state = SHOOT_STATE_POWERLESS;
  shoot_heat_control_init(&shoot_control.heat_control);
  shoot_control.shoot_rc = get_remote_control_point();
  shoot_control.shoot_motor_measure = get_trigger_motor_measure_point();
  /* CAN2 0x1FF：槽 0 为右摩擦轮，槽 1 为左摩擦轮。 */
  shoot_control.motor_fric[0].fric_motor_measure = get_friction_rigth_motor_measure_point();
  shoot_control.motor_fric[1].fric_motor_measure = get_friction_left_motor_measure_point();

  PID_init(&shoot_control.trigger_motor_pid, PID_POSITION, trigger_pid,
           TRIGGER_READY_PID_MAX_OUT, TRIGGER_READY_PID_MAX_IOUT);
  PID_init(&shoot_control.fric_motor_pid[0], PID_POSITION, right_friction_pid,
           FRICTION_MOTOR_RIGHT_SPEED_PID_MAX_OUT, FRICTION_MOTOR_RIGHT_SPEED_PID_MAX_IOUT);
  PID_init(&shoot_control.fric_motor_pid[1], PID_POSITION, left_friction_pid,
           FRICTION_MOTOR_LEFT_SPEED_PID_MAX_OUT, FRICTION_MOTOR_LEFT_SPEED_PID_MAX_IOUT);

  last_keys = shoot_control.shoot_rc->key.v;
  last_right_switch = shoot_control.shoot_rc->rc.s[SHOOT_RC_MODE_CHANNEL];
  last_left_switch = shoot_control.shoot_rc->rc.s[SHOOT_RC_DEBUG_CHANNEL];
  last_trigger_ecd = shoot_control.shoot_motor_measure->ecd;
  debug_toggle = 0;
  /* 初始化为“未释放”，要求模式切换后先释放鼠标再接受按下沿。 */
  left_mouse_ready = right_mouse_ready = 0;
  shoot_control.switch_raw = BUTTON_TRIGGER_STATE;
  shoot_control.switch_stable = SWITCH_TRIGGER_OFF;
  shoot_feedback_update();
  shoot_control.set_angle = shoot_control.angle;
}

/**
 * @brief 射击任务主控制周期。
 * @return 当前拨弹电机输出电流，实际 CAN 发送由 CAN_cmd_Friction 完成。
 */
int16_t shoot_control_loop(void)
{
  shoot_feedback_update();
  shoot_command_update();

#if SHOOT_DEBUG_PRINT
  /* 仅在明确打开调试宏时编译；不能让 1 ms 控制循环执行阻塞 printf。 */
  printf("%f,%f,%f,%f,%f\n",
         (fp32)shoot_control.given_current,
         (fp32)shoot_control.speed_set,
         (fp32)shoot_control.shoot_motor_measure->given_current,
         (fp32)shoot_control.shoot_motor_measure->speed_rpm,
         (fp32)shoot_control.trigger_motor_pid.Iout);
#endif

  if (shoot_control.shoot_state == SHOOT_STATE_KEY_MOUSE ||
      shoot_control.shoot_state == SHOOT_STATE_DEBUG)
  {
    shoot_trigger_update();
  }

  /* 根据本周期完成仲裁和更新后的状态生成电流输出。 */
  if (shoot_control.shoot_state == SHOOT_STATE_POWERLESS)
  {
    /* 无力模式不调用速度 PID，避免电机仍得到制动电流。 */
    shoot_control.motor_fric[0].speed_set = shoot_control.motor_fric[1].speed_set = 0.0f;
    shoot_control.trigger_speed_set = shoot_control.speed_set = 0.0f;
    shoot_control.motor_fric[0].give_current = shoot_control.motor_fric[1].give_current = 0;
    shoot_control.given_current = 0;
    PID_clear(&shoot_control.fric_motor_pid[0]);
    PID_clear(&shoot_control.fric_motor_pid[1]);
    PID_clear(&shoot_control.trigger_motor_pid);
    shoot_heat_control_reset(&shoot_control.heat_control);
    CAN_cmd_Friction(0, 0, 0, 0);
    return 0;
  }

  if (shoot_control.shoot_state == SHOOT_STATE_STOP)
  {
    /* 停止模式设为零速，由 PID 消除机械惯性。 */
    shoot_control.motor_fric[0].speed_set = shoot_control.motor_fric[1].speed_set = 0.0f;
    shoot_control.trigger_speed_set = 0.0f;
  }
  else
  {
    /* 锁定摩擦轮方向：右轮正转，左轮反转。 */
    shoot_control.motor_fric[0].speed_set = FRIC_SPEED_RPM;
    shoot_control.motor_fric[1].speed_set = -FRIC_SPEED_RPM;
  }
  Friction_Control_Loop(&shoot_control);

  if (!shoot_control.trigger_active)
  {
    /* 空闲时清除拨弹积分，避免上一发的积分电流导致再次误转。 */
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

/**
 * @brief 两个摩擦轮速度闭环。
 * @param control 射击控制器。
 * @note 反馈和目标均为 RPM；目标符号表达方向，调用者负责设置固定转速或零速。
 */
void Friction_Control_Loop(shoot_control_t *control)
{
  uint8_t i;
  for (i = 0; i < 2; i++)
  {
    /* 停止模式每周期清除积分，防止残余积分产生持续电流。 */
    if (control->motor_fric[i].speed_set == 0.0f)
    {
      PID_clear(&control->fric_motor_pid[i]);
    }
    PID_calc(&control->fric_motor_pid[i], control->motor_fric[i].speed,
             control->motor_fric[i].speed_set);
    control->motor_fric[i].give_current = (int16_t)control->fric_motor_pid[i].out;
  }
}

/**
 * @brief 读取遥控器/键盘并完成主状态仲裁。
 * @note 该函数只改变模式和任务，不直接驱动电机。
 */
static void shoot_command_update(void)
{
  const uint8_t right_switch = shoot_control.shoot_rc->rc.s[SHOOT_RC_MODE_CHANNEL];
  const uint8_t left_switch = shoot_control.shoot_rc->rc.s[SHOOT_RC_DEBUG_CHANNEL];
  const uint16_t keys = shoot_control.shoot_rc->key.v;
  const bool_t right_switch_edge = right_switch != last_right_switch;
  const bool_t q_edge = (keys & SHOOT_ON_KEYBOARD) && !(last_keys & SHOOT_ON_KEYBOARD);
  const bool_t e_pressed = (keys & SHOOT_OFF_KEYBOARD) != 0;
  const bool_t left_up_edge = switch_is_up(left_switch) && !switch_is_up(last_left_switch);

  /* 先保存边沿基准，即使当前被安全状态拦截，也不能在恢复后重放旧指令。 */
  last_keys = keys;
  last_right_switch = right_switch;
  last_left_switch = left_switch;

  /* 失联、右拨杆下档或非法值始终进入最高优先级的无力模式。 */
  if (toe_is_error(DBUS_TOE) ||
      (!switch_is_up(right_switch) && !switch_is_mid(right_switch)))
  {
    shoot_enter_state(SHOOT_STATE_POWERLESS);
    return;
  }

  /* 右拨杆离开下档时产生一次新的停止指令。之后保持中/上档不会
   * 覆盖 Q 进入的状态 2，只有新的拨杆动作或键盘指令才会改变状态。 */
  if (shoot_control.shoot_state == SHOOT_STATE_POWERLESS)
  {
    shoot_enter_state(SHOOT_STATE_STOP);
  }

  /*
   * 有效指令按采样顺序更新状态，后执行的指令覆盖先执行的指令：
   *   右拨杆动作 -> E -> Q -> 左拨杆上档沿。
   * 同一控制周期无法区分真实先后，因此使用这个固定顺序作为并发时的规则。
   */
  if (right_switch_edge && shoot_control.shoot_state != SHOOT_STATE_POWERLESS)
  {
    shoot_enter_state(SHOOT_STATE_STOP);
  }
  if (e_pressed)
  {
    shoot_enter_state(SHOOT_STATE_STOP);
  }
  if (q_edge)
  {
    shoot_enter_state(SHOOT_STATE_KEY_MOUSE);
  }
  if (left_up_edge)
  {
    debug_toggle = !debug_toggle;
    shoot_enter_state(debug_toggle ? SHOOT_STATE_DEBUG : SHOOT_STATE_STOP);
  }
}

/**
 * @brief 根据当前子状态启动或完成一发拨弹。
 * @note 微动开关释放事件是唯一的有效发弹计数依据。
 */
static void shoot_trigger_update(void)
{
  /*
   * 这里只处理拨弹请求，不直接发送电流：
   *   - 左键上升沿产生单发；持续按住达到阈值后转为连发；
   *   - 右键上升沿产生固定三发；三发期间不接受新的鼠标任务；
   *   - 调试状态始终保持连发；
   *   - 每发必须完成“稳定按下 -> 稳定释放”才扣减余量。
   */
  bool_t was_reversing;
  const bool_t debug = shoot_control.shoot_state == SHOOT_STATE_DEBUG;

  if (debug)
  {
    shoot_control.fire_mode = SHOOT_FIRE_CONTINUOUS;
  }
  else
  {
    if (shoot_control.fire_mode == SHOOT_FIRE_BURST)
    {
      /* 三发执行期间丢弃左键请求，避免三发结束后突然补发。 */
      if (shoot_control.press_l)
      {
        left_mouse_ready = 0;
      }
      shoot_control.press_l_time = 0;
    }
    if (shoot_control.fire_mode == SHOOT_FIRE_IDLE)
    {
      if (right_mouse_ready && shoot_control.press_r && !shoot_control.last_press_r)
      {
        shoot_control.fire_mode = SHOOT_FIRE_BURST;
        shoot_control.burst_remaining = 3;
        if (shoot_control.press_l)
        {
          left_mouse_ready = 0;
        }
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
    {
      right_mouse_ready = 0;
    }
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
    shoot_heat_control_reset(&shoot_control.heat_control);
    return;
  }

  /* 不按等待时间退出状态2/3。单发、三发仍等待有效开关周期完成计数；
   * 堵转期间继续自动反转，主状态切换由指令仲裁负责。 */
  was_reversing = shoot_control.reverse_active;
  trigger_motor_turn_back();
  shoot_control.shoot_mode = shoot_control.fire_mode == SHOOT_FIRE_CONTINUOUS
      ? SHOOT_CONTINUE_BULLET : SHOOT_BULLET;
  if (was_reversing || shoot_control.reverse_active || shoot_control.speed > 0.0f)
  {
    /* 反转或反馈仍为正向时忽略释放事件，必须重新确认按下后才能计数。 */
    shoot_control.switch_armed = 0;
    shoot_control.switch_stable_time = 0;
    return;
  }
  if (shoot_control.switch_stable == SWITCH_TRIGGER_ON &&
      shoot_control.switch_raw == SWITCH_TRIGGER_ON &&
      shoot_control.switch_stable_time >= SHOOT_SWITCH_DEBOUNCE_TIME)
  {
    shoot_control.switch_armed = 1;
  }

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

/**
 * @brief 检测拨弹堵转并执行一次反转恢复。
 */
static void trigger_motor_turn_back(void)
{
  /* 堵转时先反转恢复；正常运行时低速累计时间，达到阈值才反转。 */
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
  else if (fabs(shoot_control.speed) < BLOCK_TRIGGER_SPEED_RPM)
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
  {
    shoot_control.block_time = 0;
  }

  /* 三连发使用独立的较快转速；堵转反转沿用普通拨弹反向速度。 */
  if (shoot_control.reverse_active)
  {
    shoot_control.trigger_speed_set = -TRIGGER_SPEED_RPM;
  }
  else if (shoot_control.fire_mode == SHOOT_FIRE_BURST)
  {
    shoot_control.trigger_speed_set = TRIGGER_BURST_SPEED_RPM;
  }
  else
  {
    shoot_control.trigger_speed_set = TRIGGER_SPEED_RPM;
  }

  /* 连续射击使用裁判热量闭环；单发/三发/调试保持原有目标速度。 */
  if (shoot_control.shoot_state == SHOOT_STATE_KEY_MOUSE &&
      shoot_control.fire_mode == SHOOT_FIRE_CONTINUOUS &&
      !shoot_control.reverse_active)
  {
    referee_telemetry_t telemetry;
    shoot_heat_telemetry_t heat;
    shoot_heat_command_t command;
    referee_get_telemetry(&telemetry);
    heat.status_valid = telemetry.status_valid;
    heat.heat_valid = telemetry.heat_valid;
    heat.heat = telemetry.heat_17mm;
    heat.heat_limit = telemetry.heat_limit;
    heat.cooling_per_second = telemetry.cooling_per_second;
    heat.now_ms = telemetry.now_ms;
    shoot_heat_control_update(&shoot_control.heat_control, &heat,
                              telemetry.now_ms, 1, &command);
    if (!command.allow_fire)
      shoot_control.trigger_speed_set = 0.0f;
    else
      shoot_control.trigger_speed_set = -command.trigger_speed_abs;
  }
}

/**
 * @brief 切换主状态并清除旧状态遗留的发弹任务。
 */
static void shoot_enter_state(shoot_state_e state)
{
  /* 切换主状态时清空未完成发弹、余量、反转计时和 PID 积分。 */
  if (shoot_control.shoot_state == state)
  {
    return;
  }
  shoot_control.shoot_state = state;
  shoot_control.fire_mode = SHOOT_FIRE_IDLE;
  shoot_control.burst_remaining = 0;
  shoot_control.trigger_active = shoot_control.move_flag = 0;
  shoot_control.trigger_time = shoot_control.block_time = shoot_control.reverse_time = 0;
  shoot_control.trigger_speed_set = shoot_control.speed_set = 0.0f;
  shoot_control.reverse_active = shoot_control.switch_armed = 0;
  shoot_heat_control_reset(&shoot_control.heat_control);
  shoot_control.press_l_time = shoot_control.press_r_time = 0;
  left_mouse_ready = !shoot_control.press_l;
  right_mouse_ready = !shoot_control.press_r;
  if (state == SHOOT_STATE_KEY_MOUSE || state == SHOOT_STATE_DEBUG)
  {
    shoot_control.trigger_timeout = 0;
  }
  shoot_control.shoot_mode = (state == SHOOT_STATE_POWERLESS || state == SHOOT_STATE_STOP)
      ? SHOOT_STOP : SHOOT_READY_FRIC;
  PID_clear(&shoot_control.trigger_motor_pid);
  PID_clear(&shoot_control.fric_motor_pid[0]);
  PID_clear(&shoot_control.fric_motor_pid[1]);
}

/**
 * @brief 采集电机、鼠标和微动开关反馈，并生成本周期事件。
 */
static void shoot_feedback_update(void)
{
  const motor_measure_t *trigger = shoot_control.shoot_motor_measure;
  const bool_t raw_key = BUTTON_TRIGGER_STATE;
  int32_t ecd_delta = (int32_t)trigger->ecd - last_trigger_ecd;
  last_trigger_ecd = trigger->ecd;
  /* 直接使用 CAN 的有符号转子 RPM，反馈和目标采用相同单位。 */
  shoot_control.speed = trigger->speed_rpm;
  shoot_control.motor_fric[0].speed =
      shoot_control.motor_fric[0].fric_motor_measure->speed_rpm;
  shoot_control.motor_fric[1].speed =
      shoot_control.motor_fric[1].fric_motor_measure->speed_rpm;
  /* 编码器角度仅用于诊断，保持原有累计圈数和换算方式。 */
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
  shoot_control.angle =
      (shoot_control.ecd_count * ECD_RANGE + trigger->ecd) * MOTOR_ECD_TO_ANGLE;

  /* 微动开关消抖：事件只保持一个控制周期。 */
  shoot_control.switch_press_event = shoot_control.switch_release_event = 0;
  if (raw_key != shoot_control.switch_raw)
  {
    shoot_control.switch_raw = raw_key;
    shoot_control.switch_stable_time = SHOOT_CONTROL_TIME;
  }
  else if (shoot_control.switch_stable_time < SHOOT_SWITCH_DEBOUNCE_TIME)
  {
    shoot_control.switch_stable_time += SHOOT_CONTROL_TIME;
  }
  if (shoot_control.switch_stable_time >= SHOOT_SWITCH_DEBOUNCE_TIME &&
      shoot_control.switch_stable != shoot_control.switch_raw)
  {
    shoot_control.switch_press_event = raw_key == SWITCH_TRIGGER_ON;
    shoot_control.switch_release_event = raw_key == SWITCH_TRIGGER_OFF;
    shoot_control.switch_stable = raw_key;
  }
  shoot_control.key = shoot_control.switch_stable;

  /* 保存鼠标边沿，并限制持续按键计时的最大值。 */
  shoot_control.last_press_l = shoot_control.press_l;
  shoot_control.last_press_r = shoot_control.press_r;
  shoot_control.press_l = shoot_control.shoot_rc->mouse.press_l;
  shoot_control.press_r = shoot_control.shoot_rc->mouse.press_r;
  if (!shoot_control.press_l)
  {
    left_mouse_ready = 1;
  }
  if (!shoot_control.press_r)
  {
    right_mouse_ready = 1;
  }
  if (!shoot_control.press_l || !left_mouse_ready)
  {
    shoot_control.press_l_time = 0;
  }
  else if (shoot_control.press_l_time < SHOOT_CONTINUOUS_DELAY)
  {
    shoot_control.press_l_time += SHOOT_CONTROL_TIME;
  }
  if (!shoot_control.press_r || !right_mouse_ready)
  {
    shoot_control.press_r_time = 0;
  }
  else if (shoot_control.press_r_time < SHOOT_CONTINUOUS_DELAY)
  {
    shoot_control.press_r_time += SHOOT_CONTROL_TIME;
  }
}
