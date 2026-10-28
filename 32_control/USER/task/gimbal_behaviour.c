/**
 * @file gimbal_behaviour.cW
 * @author {白秉鑫}-{bbx20010518@outlook.com}
 * @brief 完成云台控制任务，由于云台使用陀螺仪解算出的角度，其范围在（-pi,pi）
  *             故而设置目标角度均为范围，存在许多对角度计算的函数。云台主要分为2种
  *             状态，陀螺仪控制状态是利用板载陀螺仪解算的姿态角进行控制，编码器控制
  *             状态是通过电机反馈的编码值控制的校准，此外还有校准状态，停止状态等。
 * @version 0.1
 * 如果要添加一个新的行为模式
    1.首先，在gimbal_behaviour.h文件中， 添加一个新行为名字在 gimbal_behaviour_e
    erum
    {
        ...
        ...
        GIMBAL_XXX_XXX, // 新添加的
    }gimbal_behaviour_e,

    2. 实现一个新的函数 gimbal_xxx_xxx_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set);
        "yaw, pitch" 参数是云台运动控制输入量
        第一个参数: 'yaw' 通常控制yaw轴移动,通常是角度增量,正值是逆时针运动,负值是顺时针
        第二个参数: 'pitch' 通常控制pitch轴移动,通常是角度增量,正值是逆时针运动,负值是顺时针
        在这个新的函数, 你能给 "yaw"和"pitch"赋值想要的参数
    3.  在"gimbal_behavour_set"这个函数中，添加新的逻辑判断，给gimbal_behaviour赋值成GIMBAL_XXX_XXX
        在gimbal_behaviour_mode_set函数最后，添加"else if(gimbal_behaviour == GIMBAL_XXX_XXX)" ,然后选择一种云台控制模式
        3种:
        GIMBAL_MOTOR_RAW : 使用'yaw' and 'pitch' 作为电机电流设定值,直接发送到CAN总线上.
        GIMBAL_MOTOR_ENCONDE : 'yaw' and 'pitch' 是角度增量,  控制编码相对角度.
        GIMBAL_MOTOR_GYRO : 'yaw' and 'pitch' 是角度增量,  控制陀螺仪绝对角度.
    4.  在"gimbal_behaviour_control_set" 函数的最后，添加
        else if(gimbal_behaviour == GIMBAL_XXX_XXX)
        {
            gimbal_xxx_xxx_control(&rc_add_yaw, &rc_add_pit, gimbal_control_set);
        }
 * @date 2023-02-20
 *
 * @copyright Copyright (c) 2023
 *
 */
#include "gimbal_behaviour.h"
#include "gimbal_cali_gyro.h"
#include "user_c.h"

// 当云台在校准, 设置蜂鸣器频率和强度
// 蜂鸣器 开
#define gimbal_warn_buzzer_on() buzzer_on(31, 20000)
// 蜂鸣器 关
#define gimbal_warn_buzzer_off() buzzer_off()

// 取值正负
#define int_abs(x) ((x) > 0 ? (x) : (-x))

#define Pitch_Angle_Max 0.00
#define Pitch_Angle_Min -0.15

static LastSendTime_t LastTime;
extern fp32 Radion_change;
extern fp32 INT_Pitch_angle;
extern SendShoot USB_RxShootNode;

extern fp32 Radion_change;

extern uint8_t spin_flag;



/**
 * @brief          遥控器的死区判断，因为遥控器的拨杆在中位的时候，不一定为0，
 * @param          输入的遥控器值
 * @param          输出的死区处理后遥控器值
 * @param          死区值
 */
#define rc_deadband_limit(input, output, dealine)    \
  {                                                  \
    if ((input) > (dealine) || (input) < -(dealine)) \
    {                                                \
      (output) = (input);                            \
    }                                                \
    else                                             \
    {                                                \
      (output) = 0;                                  \
    }                                                \
  }

/**
 * @brief          通过判断角速度来判断云台是否到达极限位置
 * @param          对应轴的角速度，单位rad/s
 * @param          计时时间，到达GIMBAL_CALI_STEP_TIME的时间后归零
 * @param          记录的角度 rad
 * @param          反馈的角度 rad
 * @param          记录的编码值 raw
 * @param          反馈的编码值 raw
 * @param          校准的步骤 完成一次 加一
 */
#define gimbal_cali_gyro_judge(gyro, cmd_time, angle_set, angle, ecd_set, ecd, step) \
  {                                                                                  \
    if (gimbal_cali_gyro_is_stopped((gyro), GIMBAL_CALI_GYRO_LIMIT))                 \
    {                                                                                \
      (cmd_time)++;                                                                  \
      if ((cmd_time) > GIMBAL_CALI_STEP_TIME)                                        \
      {                                                                              \
        (cmd_time) = 0;                                                              \
        (angle_set) = (angle);                                                       \
        (ecd_set) = (ecd);                                                           \
        (step)++;                                                                    \
      }                                                                              \
    }                                                                                \
  }

/**
 * @brief          云台行为状态机设置.
 * @param[in]      gimbal_mode_set: 云台数据指针
 * @retval         none
 */
static void gimbal_behavour_set(gimbal_control_t *gimbal_mode_set);

/**
 * @brief          当云台行为模式是GIMBAL_ZERO_FORCE, 这个函数会被调用,云台控制模式是raw模式.原始模式意味着
 *                 设定值会直接发送到CAN总线上,这个函数将会设置所有为0.
 * @param[in]      yaw:发送yaw电机的原始值，会直接通过can 发送到电机
 * @param[in]      pitch:发送pitch电机的原始值，会直接通过can 发送到电机
 * @param[in]      gimbal_control_set: 云台数据指针
 * @retval         none
 */
static void gimbal_zero_force_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set);

/**
 * @brief          云台初始化控制，电机是陀螺仪角度控制，云台先抬起pitch轴，后旋转yaw轴
 * @param[out]     yaw轴角度控制，为角度的增量 单位 rad
 * @param[out]     pitch轴角度控制，为角度的增量 单位 rad
 * @param[in]      云台数据指针
 * @retval         返回空
 */
static void gimbal_init_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set);

/**
 * @brief          云台校准控制，电机是raw控制，云台先抬起pitch，放下pitch，在正转yaw，最后反转yaw，记录当时的角度和编码值
 *                 yaw 仍是 6020 电流校准；pitch 已换成达妙 DM-J4340P，输出的是 MIT 前馈力矩（Nm）
 * @author         RM
 * @param[out]     yaw:发送yaw电机的原始值，会直接通过can 发送到电机
 * @param[out]     pitch:发送pitch电机的原始值，达妙电机时表示 MIT 前馈力矩，单位 Nm
 * @param[in]      gimbal_control_set:云台数据指针
 * @retval         none
 */
static void gimbal_cali_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set);

/**
 * @brief          云台陀螺仪控制，电机是陀螺仪角度控制，
 * @param[out]     yaw: yaw轴角度控制，为角度的增量 单位 rad
 * @param[out]     pitch:pitch轴角度控制，为角度的增量 单位 rad
 * @param[in]      gimbal_control_set:云台数据指针
 * @retval         none
 */
static void gimbal_absolute_angle_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set);

/**
 * @brief          云台编码值控制，电机是相对角度控制，
 * @param[in]      yaw: yaw轴角度控制，为角度的增量 单位 rad
 * @param[in]      pitch: pitch轴角度控制，为角度的增量 单位 rad
 * @param[in]      gimbal_control_set: 云台数据指针
 * @retval         none
 */
static void gimbal_relative_angle_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set);

/**
 * @brief          云台进入遥控器无输入控制，电机是相对角度控制，
 * @author         RM
 * @param[in]      yaw: yaw轴角度控制，为角度的增量 单位 rad
 * @param[in]      pitch: pitch轴角度控制，为角度的增量 单位 rad
 * @param[in]      gimbal_control_set:云台数据指针
 * @retval         none
 */
static void gimbal_motionless_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set);

// 云台行为状态机
static gimbal_behaviour_e gimbal_behaviour = GIMBAL_ZERO_FORCE;

/**
 * @brief          被gimbal_set_mode函数调用在gimbal_task.c,云台行为状态机以及电机状态机设置
 * @param[out]     gimbal_mode_set: 云台数据指针
 * @retval         none
 */
void gimbal_behaviour_mode_set(gimbal_control_t *gimbal_mode_set)
{
  if (gimbal_mode_set == NULL)
  {
    return;
  }
  // 云台行为状态机设置
  gimbal_behavour_set(gimbal_mode_set);
  // 根据云台行为状态机设置电机状态机
  if (gimbal_behaviour == GIMBAL_ZERO_FORCE)
  {
    gimbal_mode_set->gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_RAW;
    gimbal_mode_set->gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_RAW;
  }
  else if (gimbal_behaviour == GIMBAL_INIT)
  {
    gimbal_mode_set->gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE;
    gimbal_mode_set->gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE;
  }
  else if (gimbal_behaviour == GIMBAL_CALI)
  {
    gimbal_mode_set->gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_RAW;
    gimbal_mode_set->gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_RAW;
  }
  else if (gimbal_behaviour == GIMBAL_ABSOLUTE_ANGLE)
  {
    gimbal_mode_set->gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
    gimbal_mode_set->gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
  }
  else if (gimbal_behaviour == GIMBAL_RELATIVE_ANGLE)
  {
    gimbal_mode_set->gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE;
    gimbal_mode_set->gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE;
  }
  else if (gimbal_behaviour == GIMBAL_MOTIONLESS)
  {
    gimbal_mode_set->gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE;
    gimbal_mode_set->gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE;
  }
}

/**
 * @brief          云台行为控制，根据不同行为采用不同控制函数
 * @param[out]     add_yaw:设置的yaw角度增加值，单位 rad
 * @param[out]     add_pitch:设置的pitch角度增加值，单位 rad
 * @param[in]      gimbal_mode_set:云台数据指针
 * @retval         none
 */
void gimbal_behaviour_control_set(fp32 *add_yaw, fp32 *add_pitch, gimbal_control_t *gimbal_control_set)
{

  if (add_yaw == NULL || add_pitch == NULL || gimbal_control_set == NULL)
  {
    return;
  }

  if (gimbal_behaviour == GIMBAL_ZERO_FORCE)
  {
    gimbal_zero_force_control(add_yaw, add_pitch, gimbal_control_set);
  }
  else if (gimbal_behaviour == GIMBAL_INIT)
  {
    gimbal_init_control(add_yaw, add_pitch, gimbal_control_set);
  }
  else if (gimbal_behaviour == GIMBAL_CALI)
  {
    gimbal_cali_control(add_yaw, add_pitch, gimbal_control_set);
  }
  else if (gimbal_behaviour == GIMBAL_ABSOLUTE_ANGLE)
  {
    gimbal_absolute_angle_control(add_yaw, add_pitch, gimbal_control_set);
  }
  else if (gimbal_behaviour == GIMBAL_RELATIVE_ANGLE)
  {
    gimbal_relative_angle_control(add_yaw, add_pitch, gimbal_control_set);
  }
  else if (gimbal_behaviour == GIMBAL_MOTIONLESS)
  {
    gimbal_motionless_control(add_yaw, add_pitch, gimbal_control_set);
  }
}

/**
 * @brief          云台在某些行为下，需要底盘不动
 * @param[in]      none
 * @retval         1: no move 0:normal
 */
bool_t gimbal_cmd_to_chassis_stop(void)
{
  if (gimbal_behaviour == GIMBAL_INIT || gimbal_behaviour == GIMBAL_CALI || gimbal_behaviour == GIMBAL_MOTIONLESS || gimbal_behaviour == GIMBAL_ZERO_FORCE)
  {
    return 1;
  }
  else
  {
    return 0;
  }
}

/**
 * @brief          云台在某些行为下，需要射击停止
 * @param[in]      none
 * @retval         1: no move 0:normal
 */
bool_t gimbal_cmd_to_shoot_stop(void)
{
  if (gimbal_behaviour == GIMBAL_INIT || gimbal_behaviour == GIMBAL_CALI || gimbal_behaviour == GIMBAL_ZERO_FORCE)
  {
    return 1;
  }
  else
  {
    return 0;
  }
}

/**
 * @brief          云台行为状态机设置.
 * @param[in]      gimbal_mode_set: 云台数据指针
 * @retval         none
 */
static void gimbal_behavour_set(gimbal_control_t *gimbal_mode_set)
{
  if (gimbal_mode_set == NULL)
  {
    return;
  }
  // 校准行为，return 不会设置其他的模式
  if (gimbal_behaviour == GIMBAL_CALI && gimbal_mode_set->gimbal_cali.step != GIMBAL_CALI_END_STEP)
  {
    return;
  }
  // 如果外部使得校准步骤从0 变成 start，则进入校准模式
  if (gimbal_mode_set->gimbal_cali.step == GIMBAL_CALI_START_STEP && !toe_is_error(DBUS_TOE))
  {
    gimbal_behaviour = GIMBAL_CALI;
    return;
  }

  // 初始化模式判断是否到达中值位置
  if (gimbal_behaviour == GIMBAL_INIT)
  {
    static uint16_t init_time = 0;
    static uint16_t init_stop_time = 0;
    init_time++;

    if ((fabs(gimbal_mode_set->gimbal_yaw_motor.relative_angle - INIT_YAW_SET) < GIMBAL_INIT_ANGLE_ERROR &&
         fabs(gimbal_mode_set->gimbal_pitch_motor.absolute_angle - INIT_PITCH_SET) < GIMBAL_INIT_ANGLE_ERROR))
    {

      if (init_stop_time < GIMBAL_INIT_STOP_TIME)
      {
        init_stop_time++;
      }
    }
    else
    {

      if (init_time < GIMBAL_INIT_TIME)
      {
        init_time++;
      }
    }

    // 超过初始化最大时间，或者已经稳定到中值一段时间，退出初始化状态开关打下档，或者掉线
    if (init_time < GIMBAL_INIT_TIME && init_stop_time < GIMBAL_INIT_STOP_TIME &&
        !switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->rc.s[GIMBAL_MODE_CHANNEL]) && !toe_is_error(DBUS_TOE))
    {
      return;
    }
    else
    {
      init_stop_time = 0;
      init_time = 0;
    }
  }

  // 开关控制 云台状态

  // 云台关闭
  if (switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->rc.s[GIMBAL_MODE_CHANNEL]))
  {
    gimbal_behaviour = GIMBAL_ZERO_FORCE;
  }
  // 云台编码值控制
  else if (switch_is_mid(gimbal_mode_set->gimbal_rc_ctrl->rc.s[GIMBAL_MODE_CHANNEL]))
  {
    gimbal_behaviour = GIMBAL_ABSOLUTE_ANGLE;
  }
  // 云台陀螺仪控制
  else if (switch_is_up(gimbal_mode_set->gimbal_rc_ctrl->rc.s[GIMBAL_MODE_CHANNEL]))
  {
	  // 如果小陀螺开启，强制云台进入绝对角度(陀螺仪)模式，不跟随底盘
        if(spin_flag != 0) {
            gimbal_behaviour = GIMBAL_ABSOLUTE_ANGLE; 
        } else {
            gimbal_behaviour = GIMBAL_RELATIVE_ANGLE; // 否则保持你想要的编码器跟随模式
        }
  }

  // 如果有设备错误 ,云台电机关闭
  if (toe_is_error(DBUS_TOE))
  {
    gimbal_behaviour = GIMBAL_ZERO_FORCE;
  }

  // 判断进入init状态机
  {
    static gimbal_behaviour_e last_gimbal_behaviour = GIMBAL_ZERO_FORCE;
    if (last_gimbal_behaviour == GIMBAL_ZERO_FORCE && gimbal_behaviour != GIMBAL_ZERO_FORCE)
    {
      gimbal_behaviour = GIMBAL_INIT;
    }
    last_gimbal_behaviour = gimbal_behaviour;
  }
}

/**
 * @brief          当云台行为模式是GIMBAL_ZERO_FORCE, 这个函数会被调用,云台控制模式是raw模式.原始模式意味着
 *                 设定值会直接发送到CAN总线上,这个函数将会设置所有为0.
 * @param[in]      yaw:发送yaw电机的原始值，会直接通过can 发送到电机
 * @param[in]      pitch:发送pitch电机的原始值，会直接通过can 发送到电机
 * @param[in]      gimbal_control_set: 云台数据指针
 * @retval         none
 */
static void gimbal_zero_force_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set)
{
  if (yaw == NULL || pitch == NULL || gimbal_control_set == NULL)
  {
    return;
  }

  *yaw = 0.0f;
  *pitch = 0.0f;
}

/**
 * @brief          云台初始化控制，电机是陀螺仪角度控制，云台先抬起pitch轴，后旋转yaw轴
 * @author         RM
 * @param[out]     yaw轴角度控制，为角度的增量 单位 rad
 * @param[out]     pitch轴角度控制，为角度的增量 单位 rad
 * @param[in]      云台数据指针
 * @retval         返回空
 */
static void gimbal_init_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set)
{
  if (yaw == NULL || pitch == NULL || gimbal_control_set == NULL)
  {
    return;
  }

  // 初始化状态控制量计算
  if (fabs(INIT_PITCH_SET - gimbal_control_set->gimbal_pitch_motor.absolute_angle) > GIMBAL_INIT_ANGLE_ERROR)
  {
    *pitch = (INIT_PITCH_SET - gimbal_control_set->gimbal_pitch_motor.absolute_angle) * GIMBAL_INIT_PITCH_SPEED;
    *yaw = 0.0f;
  }
  else
  {
    *pitch = (INIT_PITCH_SET - gimbal_control_set->gimbal_pitch_motor.absolute_angle) * GIMBAL_INIT_PITCH_SPEED;
    *yaw = (INIT_YAW_SET - gimbal_control_set->gimbal_yaw_motor.relative_angle) * GIMBAL_INIT_YAW_SPEED;
  }
}

/**
 * @brief          云台校准控制，电机是raw控制，云台先抬起pitch，放下pitch，在正转yaw，最后反转yaw，记录当时的角度和编码值
 * @author         RM
 * @param[out]     yaw:发送yaw电机的原始值，会直接通过can 发送到电机
 * @param[out]     pitch:发送pitch电机的原始值，会直接通过can 发送到电机
 * @param[in]      gimbal_control_set:云台数据指针
 * @retval         none
 */
static void gimbal_cali_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set)
{
  if (yaw == NULL || pitch == NULL || gimbal_control_set == NULL)
  {
    return;
  }
  static uint16_t cali_time = 0;

  if (gimbal_control_set->gimbal_cali.step == GIMBAL_CALI_PITCH_MAX_STEP)
  {

    // pitch 轴为达妙 DM-J4340P，这里输出的是 MIT 前馈力矩（Nm），不是 6020 电流
    *pitch = GIMBAL_CALI_PITCH_TORQUE;
    *yaw = 0;

    // 判断陀螺仪数据， 并记录最大最小角度数据
    gimbal_cali_gyro_judge(gimbal_control_set->gimbal_pitch_motor.motor_gyro, cali_time, gimbal_control_set->gimbal_cali.max_pitch,
                           gimbal_control_set->gimbal_pitch_motor.absolute_angle, gimbal_control_set->gimbal_cali.max_pitch_ecd,
                           gimbal_control_set->gimbal_pitch_motor.gimbal_motor_measure->ecd, gimbal_control_set->gimbal_cali.step);
  }
  else if (gimbal_control_set->gimbal_cali.step == GIMBAL_CALI_PITCH_MIN_STEP)
  {
    *pitch = -GIMBAL_CALI_PITCH_TORQUE;
    *yaw = 0;

    gimbal_cali_gyro_judge(gimbal_control_set->gimbal_pitch_motor.motor_gyro, cali_time, gimbal_control_set->gimbal_cali.min_pitch,
                           gimbal_control_set->gimbal_pitch_motor.absolute_angle, gimbal_control_set->gimbal_cali.min_pitch_ecd,
                           gimbal_control_set->gimbal_pitch_motor.gimbal_motor_measure->ecd, gimbal_control_set->gimbal_cali.step);
  }
  else if (gimbal_control_set->gimbal_cali.step == GIMBAL_CALI_YAW_MAX_STEP)
  {
    *pitch = 0;
    *yaw = GIMBAL_CALI_MOTOR_SET;

    gimbal_cali_gyro_judge(gimbal_control_set->gimbal_yaw_motor.motor_gyro, cali_time, gimbal_control_set->gimbal_cali.max_yaw,
                           gimbal_control_set->gimbal_yaw_motor.absolute_angle, gimbal_control_set->gimbal_cali.max_yaw_ecd,
                           gimbal_control_set->gimbal_yaw_motor.gimbal_motor_measure->ecd, gimbal_control_set->gimbal_cali.step);
  }

  else if (gimbal_control_set->gimbal_cali.step == GIMBAL_CALI_YAW_MIN_STEP)
  {
    *pitch = 0;
    *yaw = -GIMBAL_CALI_MOTOR_SET;

    gimbal_cali_gyro_judge(gimbal_control_set->gimbal_yaw_motor.motor_gyro, cali_time, gimbal_control_set->gimbal_cali.min_yaw,
                           gimbal_control_set->gimbal_yaw_motor.absolute_angle, gimbal_control_set->gimbal_cali.min_yaw_ecd,
                           gimbal_control_set->gimbal_yaw_motor.gimbal_motor_measure->ecd, gimbal_control_set->gimbal_cali.step);
  }
  else if (gimbal_control_set->gimbal_cali.step == GIMBAL_CALI_END_STEP)
  {
    cali_time = 0;
  }
}

/**
 * @brief          云台陀螺仪控制，电机是陀螺仪角度控制
 */
static void gimbal_absolute_angle_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set)
{
    if (yaw == NULL || pitch == NULL || gimbal_control_set == NULL)
    {
        return;
    }
    static int16_t yaw_channel = 0, pitch_channel = 0;

    // 处理遥控器死区
    rc_deadband_limit(gimbal_control_set->gimbal_rc_ctrl->rc.ch[YAW_CHANNEL], yaw_channel, RC_DEADBAND);
    rc_deadband_limit(gimbal_control_set->gimbal_rc_ctrl->rc.ch[PITCH_CHANNEL], pitch_channel, RC_DEADBAND);

    // ============================================================
    // 情况 A：自瞄模式开启 且 识别到有效目标 -> 【强力抗拖拽自瞄】
    // ============================================================
    if(key_content.aiming_mode == 1 && USB_RxDataNode.tracking == 1)
    {
        // 【核心逻辑 1】：判断是否接收到了"新"的视觉数据帧
        if (fabs(USB_RxDataNode.yaw_radion) > 0.00001f || fabs(USB_RxDataNode.pitch_radion) > 0.00001f)
        {
            // 完美复刻相对模式的“比例目标”算法：爆发强劲的跟随电流，硬抗小陀螺拖拽！
            fp32 target_yaw_abs   = gimbal_control_set->gimbal_yaw_motor.absolute_angle + (USB_RxDataNode.yaw_radion * AUTO_AIM_YAW_GAIN);
            fp32 target_pitch_abs = gimbal_control_set->gimbal_pitch_motor.absolute_angle - (USB_RxDataNode.pitch_radion * AUTO_AIM_PITCH_GAIN);

            *yaw   = target_yaw_abs - gimbal_control_set->gimbal_yaw_motor.absolute_angle_set;
            *pitch = target_pitch_abs - gimbal_control_set->gimbal_pitch_motor.absolute_angle_set;

            // 获取完目标后立刻清零标志，防止下一毫秒重复计算
            USB_RxDataNode.yaw_radion = 0;
            USB_RxDataNode.pitch_radion = 0;
        }
        else
        {
            // 【核心逻辑 2】：视觉数据的 9ms 空窗期处理（消除发抖的关键）
            // 当数据为0时，直接传出 0！这意味着底层计算的 add 为 0。
            // 设定值 (absolute_angle_set) 保持上一次的 Target 不变！
            // 云台会平滑且坚定地向目标点追击，绝不回头踩刹车！
            *yaw = 0.0f;
            *pitch = 0.0f;
        }
    }
    // ============================================================
    // 情况 B：无视觉目标，或者手动操作 (掉帧保护)
    // ============================================================
    else
    {
        uint8_t has_manual_input = (abs(yaw_channel) > 0) || 
                                   (abs(pitch_channel) > 0) ||
                                   (abs(gimbal_control_set->gimbal_rc_ctrl->mouse.x) > 0) ||
                                   (abs(gimbal_control_set->gimbal_rc_ctrl->mouse.y) > 0);

        if (has_manual_input)
        {
            *yaw = yaw_channel * YAW_RC_SEN - gimbal_control_set->gimbal_rc_ctrl->mouse.x * YAW_MOUSE_SEN;
            *pitch = pitch_channel * PITCH_RC_SEN - gimbal_control_set->gimbal_rc_ctrl->mouse.y * PITCH_MOUSE_SEN;
        }
        else
        {
            // 小陀螺丢视野瞬间，设定值保持不变，云台稳锁陀螺仪绝对坐标系
            *yaw = 0.0f;
            *pitch = 0.0f;
        }
    }
}
/**
 * @brief          云台编码值控制，电机是相对角度控制，
 * @param[in]      yaw: yaw轴角度控制，为角度的增量 单位 rad
 * @param[in]      pitch: pitch轴角度控制，为角度的增量 单位 rad
 * @param[in]      gimbal_control_set: 云台数据指针
 * @retval         none
 */
static void gimbal_relative_angle_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set)
{
    if (yaw == NULL || pitch == NULL || gimbal_control_set == NULL)
    {
        return;
    }
    static int16_t yaw_channel = 0, pitch_channel = 0;

    // 1. 处理遥控器死区
    rc_deadband_limit(gimbal_control_set->gimbal_rc_ctrl->rc.ch[YAW_CHANNEL], yaw_channel, RC_DEADBAND);
    rc_deadband_limit(gimbal_control_set->gimbal_rc_ctrl->rc.ch[PITCH_CHANNEL], pitch_channel, RC_DEADBAND);

    // ============================================================
    // 情况 A：自瞄模式开启 且 识别到有效目标 -> 【绝对锁定】
    // ============================================================
    if(key_content.aiming_mode == 1 && USB_RxDataNode.tracking == 1)
    {
        if (fabs(USB_RxDataNode.yaw_radion) > 0.00001f || fabs(USB_RxDataNode.pitch_radion) > 0.00001f)
        {
            // 计算绝对目标位置 (Target = Current + Error * Gain)
            fp32 target_yaw_abs   = gimbal_control_set->gimbal_yaw_motor.relative_angle + (USB_RxDataNode.yaw_radion * AUTO_AIM_YAW_GAIN);
            fp32 target_pitch_abs = gimbal_control_set->gimbal_pitch_motor.relative_angle - (USB_RxDataNode.pitch_radion * AUTO_AIM_PITCH_GAIN);

            // 强行拉动设定值
            *yaw   = target_yaw_abs - gimbal_control_set->gimbal_yaw_motor.relative_angle_set;
            *pitch = target_pitch_abs - gimbal_control_set->gimbal_pitch_motor.relative_angle_set;

            // 清除数据
            USB_RxDataNode.yaw_radion = 0;
            USB_RxDataNode.pitch_radion = 0;
        }
        else
        {
            // 数据空窗期锁住
            *yaw = 0.0f;
            *pitch = 0.0f;
        }
    }
    // ============================================================
    // 情况 B：没识别到目标 (需要判断是 手动搜索 还是 自动回中)
    // ============================================================
    else
    {
        // 1. 检测是否有手动输入 (摇杆 或 鼠标)
        // 注意：yaw_channel 已经在上面经过死区处理了，非0即代表有输入
        uint8_t has_manual_input = (abs(yaw_channel) > 0) || 
                                   (abs(pitch_channel) > 0) ||
                                   (abs(gimbal_control_set->gimbal_rc_ctrl->mouse.x) > 0) ||
                                   (abs(gimbal_control_set->gimbal_rc_ctrl->mouse.y) > 0);

        if (has_manual_input)
        {
            // === B1. 有手动输入 -> 执行手动控制 (方便你去寻找目标) ===
            *yaw = yaw_channel * YAW_RC_SEN - gimbal_control_set->gimbal_rc_ctrl->mouse.x * YAW_MOUSE_SEN;
            *pitch = pitch_channel * PITCH_RC_SEN - gimbal_control_set->gimbal_rc_ctrl->mouse.y * PITCH_MOUSE_SEN;
        }
        else
        {
            // === B2. 无手动输入 (手松开) -> 执行自动回中 ===
            // 只有当 Aiming Mode 开启时才回中，普通模式下应该保持姿态
            if(key_content.aiming_mode == 1) 
            {
//                 *yaw   = (0.0f - gimbal_control_set->gimbal_yaw_motor.relative_angle_set) * RETURN_SPEED_FACTOR;
//                 *pitch = (0.0f - gimbal_control_set->gimbal_pitch_motor.relative_angle_set) * RETURN_SPEED_FACTOR;
            }
            else
            {
                // 普通模式手松开：不动
                *yaw = 0.0f;
                *pitch = 0.0f;
            }
        }
    }
}							
/**
 * @brief          云台进入遥控器无输入控制，电机是相对角度控制，
 * @author         RM
 * @param[in]      yaw: yaw轴角度控制，为角度的增量 单位 rad
 * @param[in]      pitch: pitch轴角度控制，为角度的增量 单位 rad
 * @param[in]      gimbal_control_set:云台数据指针
 * @retval         none
 */
static void gimbal_motionless_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set)
{
  if (yaw == NULL || pitch == NULL || gimbal_control_set == NULL)
  {
    return;
  }
  *yaw = 0.0f;
  *pitch = 0.0f;
}
