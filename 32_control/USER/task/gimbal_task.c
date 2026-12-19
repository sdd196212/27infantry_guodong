/**
 * @file gimbal_task.c
 * @author {白秉鑫}-{bbx20010518@outlook.com}
 * @brief
 * @version 0.1
 *        完成云台控制任务，由于云台使用陀螺仪解算出的角度，其范围在（-pi,pi）
 *        故而设置目标角度均为范围，存在许多对角度计算的函数。云台主要分为2种
 *        状态，陀螺仪控制状态是利用板载陀螺仪解算的姿态角进行控制，编码器控制
 *        状态是通过电机反馈的编码值控制的校准，此外还有校准状态，停止状态等。
 * @date 2023-02-20
 *
 * @copyright Copyright (c) 2023
 *
 */
#include "gimbal_task.h"

#include "user_c.h"
#include "dm_gimbal_pitch.h"
#include "pitch_gravity_ff.h"
#include "gimbal_yaw_debug.h"
#include "usb_jetson.h"
#include "smc_controller.h"
#include "yaw_smc_follow.h"
#include <math.h>
#include <float.h>

extern TIM_HandleTypeDef htim8;


// 定义角度旋转是否有限制
#define ANGLE_AREA 0

#define User_yaw 1
#define User_pitch 2

#define PITCH_MAX_RELATIVE_ANGLE  0.4f  // 向上仰的最大弧度（示例值）
#define PITCH_MIN_RELATIVE_ANGLE -0.2f  // 向下俯的最大弧度（示例值）
#define PITCH_LIMIT_DEADZONE      0.001f // 你代码中已有的死区

// 电机编码值规整 0—8191
#define ecd_format(ecd)    \
  {                        \
    if ((ecd) > ECD_RANGE) \
      (ecd) -= ECD_RANGE;  \
    else if ((ecd) < 0)    \
      (ecd) += ECD_RANGE;  \
  }

/**
 * @brief 清除云台PID计算值
 */
#define gimbal_total_pid_clear(gimbal_clear)                                               \
  {                                                                                        \
    gimbal_PID_clear(&(gimbal_clear)->gimbal_yaw_motor.gimbal_motor_absolute_angle_pid);   \
    gimbal_PID_clear(&(gimbal_clear)->gimbal_yaw_motor.gimbal_motor_relative_angle_pid);   \
    PID_clear(&(gimbal_clear)->gimbal_yaw_motor.gimbal_motor_gyro_pid);                    \
                                                                                           \
    gimbal_PID_clear(&(gimbal_clear)->gimbal_pitch_motor.gimbal_motor_absolute_angle_pid); \
    gimbal_PID_clear(&(gimbal_clear)->gimbal_pitch_motor.gimbal_motor_relative_angle_pid); \
    PID_clear(&(gimbal_clear)->gimbal_pitch_motor.gimbal_motor_gyro_pid);                  \
  }

#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t gimbal_high_water;
#endif

/**
 * @brief          初始化"gimbal_control"变量，包括pid初始化， 遥控器指针初始化，云台电机指针初始化，陀螺仪角度指针初始化
 */
static void gimbal_init(gimbal_control_t *init);
/**
 * @brief          设置云台控制模式，主要在'gimbal_behaviour_mode_set'函数中改变
 */
static void gimbal_set_mode(gimbal_control_t *set_mode);
/**
 * @brief          底盘测量数据更新，包括电机速度，欧拉角度，机器人速度
 */
static void gimbal_feedback_update(gimbal_control_t *feedback_update);
/**
 * @brief          云台模式改变，有些参数需要改变，例如控制yaw角度设定值应该变成当前yaw角度
 */
static void gimbal_mode_change_control_transit(gimbal_control_t *mode_change);
/**
 * @brief          计算ecd与offset_ecd之间的相对角度
 */
static fp32 motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd);
/**
 * @brief          设置云台控制设定值，控制值是通过gimbal_behaviour_control_set函数设置的
 */
static void gimbal_set_control(gimbal_control_t *set_control);
static bool_t gimbal_yaw_smc_follow_control(gimbal_control_t *control);
static bool_t gimbal_jetson_control(gimbal_control_t *control);
#if GIMBAL_YAW_CONTROL_ALGORITHM == GIMBAL_YAW_CONTROL_SMC
static void gimbal_yaw_smc_angle_control(gimbal_motor_t *gimbal_motor);
#endif
/**
 * @brief          控制循环，根据控制设定值，计算电机电流值，进行控制
 */
static void gimbal_control_loop(gimbal_control_t *control_loop);
/**
 * @brief          云台控制模式:GIMBAL_MOTOR_GYRO，使用陀螺仪计算的欧拉角进行控制
 */
static void gimbal_motor_absolute_angle_control(gimbal_motor_t *gimbal_motor);
/**
 * @brief          云台控制模式:GIMBAL_MOTOR_ENCONDE，使用编码相对角进行控制
 */
static void gimbal_motor_relative_angle_control(gimbal_motor_t *gimbal_motor);
/**
 * @brief          云台控制模式:GIMBAL_MOTOR_RAW，电流值直接发送到CAN总线.
 */
static void gimbal_motor_raw_angle_control(gimbal_motor_t *gimbal_motor);
/**
 * @brief          在GIMBAL_MOTOR_GYRO模式，限制角度设定,防止超过最大
 */
static void gimbal_absolute_angle_limit(gimbal_motor_t *gimbal_motor, fp32 add, unsigned char set);
static fp32 gimbal_auto_aim_target_update(fp32 current_target,
                                          fp32 desired_target,
                                          fp32 *target_rate,
                                          fp32 max_rate,
                                          fp32 max_accel,
                                          fp32 dt_s,
                                          unsigned char axis);
/**
 * @brief          在GIMBAL_MOTOR_ENCONDE模式，限制角度设定,防止超过最大
 */
static void gimbal_relative_angle_limit(gimbal_motor_t *gimbal_motor, fp32 add, unsigned char set);
/**
 * @brief          云台角度PID初始化, 因为角度范围在(-pi,pi)，不能用PID.c的PID
 */
static void gimbal_PID_init(gimbal_PID_t *pid, fp32 maxout, fp32 intergral_limit, fp32 kp, fp32 ki, fp32 kd);
/**
 * @brief          云台PID清除，清除pid的out,iout
 * @param[out]     pid_clear:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_PID_clear(gimbal_PID_t *pid_clear);
/**
 * @brief          云台角度PID计算, 因为角度范围在(-pi,pi)，不能用PID.c的PID
 */
static fp32 gimbal_PID_calc(gimbal_PID_t *pid, fp32 get, fp32 set, fp32 error_delta);
/**
 * @brief          云台校准计算
 */
static void calc_gimbal_cali(const gimbal_step_cali_t *gimbal_cali, uint16_t *yaw_offset, uint16_t *pitch_offset, fp32 *max_yaw, fp32 *min_yaw, fp32 *max_pitch, fp32 *min_pitch);


void Key_Bit_Content_Init(void);

/**
 * @brief          键盘按键相对应的内容
 * @param[out]     
 * @retval         none
 */
static void Key_Bit_Content(void);

#if GIMBAL_TEST_MODE
// j-scope 帮助pid调参
static void J_scope_gimbal_test(void);
#endif


// 云台控制所有相关数据
gimbal_control_t gimbal_control;

#if GIMBAL_YAW_CONTROL_ALGORITHM == GIMBAL_YAW_CONTROL_SMC
static smc_controller_t yaw_smc_controller;
#endif
static yaw_smc_follow_t yaw_smc_follow;

//键位对应的内容
gimbal_Aiming_Mode key_content;

/**
 * @brief
 * @param yaw_can_set_current: yaw(偏航角)设置电流
 *
 */
static int16_t yaw_can_set_current = 0;

/* 当前控制周期仅用于限制角度目标的增量，不限制 PID 输出的变化速度。 */
static fp32 gimbal_control_dt_s = (fp32)GIMBAL_CONTROL_TIME * 0.001f;

/**
 * @brief          判断当前校准步骤是否需要 pitch 达妙电机输出校准力矩
 * @param[in]      gimbal: 云台数据指针
 * @retval         1:当前处于 pitch 校准步 0:其它情况
 */
static bool_t gimbal_pitch_cali_torque_step(const gimbal_control_t *gimbal)
{
  if (gimbal == NULL)
  {
    return 0;
  }

  return (gimbal->gimbal_cali.step == GIMBAL_CALI_PITCH_MAX_STEP ||
          gimbal->gimbal_cali.step == GIMBAL_CALI_PITCH_MIN_STEP);
}

/**
 * @brief          计算 pitch 达妙电机本周期的前馈力矩指令
 * @param[in]      gimbal: 云台数据指针
 * @retval         力矩指令，单位 Nm
 */
static fp32 gimbal_pitch_torque_command(const gimbal_control_t *gimbal)
{
  const gimbal_motor_t *pitch_motor;
  fp32 torque;
  pitch_gravity_debug_t sample = {0};

  if (gimbal == NULL)
  {
    pitch_gravity_debug = sample;
    return 0.0f;
  }
  pitch_motor = &gimbal->gimbal_pitch_motor;
  sample.angle_deg = pitch_motor->absolute_angle * PITCH_GRAVITY_RAD_TO_DEG;

  if (gimbal_pitch_cali_torque_step(gimbal))
  {
    // 校准步：behaviour 给出的 raw_cmd_current 直接就是校准力矩（Nm）
    torque = pitch_motor->raw_cmd_current;
  }
  else if (pitch_motor->gimbal_motor_mode == GIMBAL_MOTOR_RAW)
  {
    // 无力模式：raw 输出保持 0
    torque = 0.0f;
  }
  else if (pitch_motor->gimbal_motor_mode == GIMBAL_MOTOR_GYRO ||
           pitch_motor->gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
  {
    // Closed-loop PID output is in legacy current units; gravity is already Nm.
    // Use measured absolute pitch: gravity follows attitude to the world, not
    // the encoder-relative/command angle or the vision input sign mapping.
    sample.pid_torque_nm = pitch_motor->current_set * PITCH_SPEED_OUT_TO_TORQUE;
    sample.gravity_torque_nm = pitch_gravity_lookup_nm(pitch_motor->absolute_angle);
    sample.active = pitch_gravity_enabled ? 1U : 0U;
    torque = sample.pid_torque_nm + sample.gravity_torque_nm;
  }
  else
  {
    torque = 0.0f;
  }

  if (!(torque >= -FLT_MAX && torque <= FLT_MAX)) torque = 0.0f;

// 俯仰角是否翻转
#if PITCH_TURN
  torque = -torque;
#endif

  if (torque > GIMBAL_PITCH_MAX_TORQUE)
  {
    torque = GIMBAL_PITCH_MAX_TORQUE;
    sample.saturated = 1U;
  }
  else if (torque < -GIMBAL_PITCH_MAX_TORQUE)
  {
    torque = -GIMBAL_PITCH_MAX_TORQUE;
    sample.saturated = 1U;
  }

  sample.motor_torque_nm = torque;
  pitch_gravity_debug = sample;
  return torque;
}

/**
 * @brief          云台任务，间隔 1ms
 * @param[in]      pvParameters: 空
 * @retval         none
 */

void gimbal_task(void const *pvParameters)
{
  uint32_t yaw_loop_tick = 0U;
  uint32_t yaw_previous_tick = 0U;
  uint8_t yaw_loop_started = 0U;
  // 等待陀螺仪任务更新陀螺仪数据
  vTaskDelay(GIMBAL_TASK_INIT_TIME);
  // 云台初始化
  gimbal_init(&gimbal_control);

  // 射击初始化
  shoot_init();

  /* Bench shooting tests skip the disconnected yaw and pitch motors. */
	Key_Bit_Content_Init();
	
	
  while (1)
  {
    yaw_loop_tick = HAL_GetTick();
    gimbal_yaw_debug.loop_dt_ms = yaw_loop_started ? yaw_loop_tick - yaw_previous_tick : 0U;
    gimbal_control_dt_s = yaw_loop_started ? (fp32)gimbal_yaw_debug.loop_dt_ms * 0.001f
                                         : (fp32)GIMBAL_CONTROL_TIME * 0.001f;
    if (gimbal_yaw_debug.loop_dt_ms > gimbal_yaw_debug.max_loop_dt_ms)
      gimbal_yaw_debug.max_loop_dt_ms = gimbal_yaw_debug.loop_dt_ms;
    yaw_previous_tick = yaw_loop_tick;
    yaw_loop_started = 1U;
    /* Sample before shoot/control code, so a stopped loop is visible in Watch. */
    can2_debug_sample();
		//键盘键位设置模式
		Key_Bit_Content();
		
		// 射击任务控制循环
    shoot_control_loop();
		
    // 先取得本周期反馈，模式切换时用当前角度初始化目标。
    gimbal_feedback_update(&gimbal_control);
    // 设置云台控制模式
    gimbal_set_mode(&gimbal_control);
    // 控制模式切换 控制数据过渡
    gimbal_mode_change_control_transit(&gimbal_control);

    // 设置云台控制量
    gimbal_set_control(&gimbal_control);
    // 云台控制PID计算
    gimbal_control_loop(&gimbal_control);

    

// 偏航角是否翻转
#if YAW_TURN
    yaw_can_set_current = -gimbal_control.gimbal_yaw_motor.given_current;
#else
    yaw_can_set_current = gimbal_control.gimbal_yaw_motor.given_current;
#endif

    // 判断电机是否在线,至少有一个电机在线
    if (!(toe_is_error(YAW_GIMBAL_MOTOR_TOE) && toe_is_error(PITCH_GIMBAL_MOTOR_TOE)))
    {
      // 电机连接出错
      if (toe_is_error(DBUS_TOE))
      {
        // 遥控器掉线立即卸掉 pitch 力矩，避免达妙电机继续出力
        (void)dm_gimbal_pitch_disable();
        // 发送0电流
        CAN_cmd_gimbal(0);
      }
      else
      {
        // pitch 轴已完全由达妙 DM-J4340P 驱动：闭环/校准/无力都通过 MIT 前馈力矩下发
        fp32 pitch_torque = gimbal_pitch_torque_command(&gimbal_control);
        // 力矩已做幅值保护，直接发送本周期控制结果，避免延迟制动。
        (void)dm_gimbal_pitch_set_torque(pitch_torque);

        // yaw 直接发送本周期 PID 输出，CAN_cmd_gimbal 保留最终电流幅值保护。
        CAN_cmd_gimbal(yaw_can_set_current);
      }
		//printf("%f,%f\n",gimbal_control.gimbal_pitch_motor.motor_gyro,gimbal_control.gimbal_pitch_motor.motor_gyro_set);                                                                                                                      
		//printf("%f,%f\n",gimbal_control.gimbal_pitch_motor.relative_angle,gimbal_control.gimbal_pitch_motor.relative_angle_set);    
		//printf("%f,%f\n",gimbal_control.gimbal_yaw_motor.relative_angle,gimbal_control.gimbal_yaw_motor.relative_angle_set);    
		printf("%f,%f,%f,%f\n",gimbal_control.gimbal_pitch_motor.motor_gyro,gimbal_control.gimbal_pitch_motor.motor_gyro_set
    ,gimbal_control.gimbal_pitch_motor.absolute_angle,gimbal_control.gimbal_pitch_motor.absolute_angle_set);
    }

    // 控制任务只保存诊断值，不格式化、不等待串口。
    // gimbal_yaw_debug.tick_ms = yaw_loop_tick;
    // gimbal_yaw_debug.angle = gimbal_control.gimbal_yaw_motor.absolute_angle;
    // gimbal_yaw_debug.angle_set = gimbal_control.gimbal_yaw_motor.absolute_angle_set;
    // gimbal_yaw_debug.relative_angle = gimbal_control.gimbal_yaw_motor.relative_angle;
    // gimbal_yaw_debug.rate = gimbal_control.gimbal_yaw_motor.motor_gyro;
    // gimbal_yaw_debug.rate_set = gimbal_control.gimbal_yaw_motor.motor_gyro_set;
    // gimbal_yaw_debug.angle_error = rad_format(
    //     gimbal_control.gimbal_yaw_motor.absolute_angle_set - gimbal_control.gimbal_yaw_motor.absolute_angle);
    // gimbal_yaw_debug.pid_current = gimbal_control.gimbal_yaw_motor.current_set;
    // gimbal_yaw_debug.speed_iout = gimbal_control.gimbal_yaw_motor.gimbal_motor_gyro_pid.Iout;
    // gimbal_yaw_debug.rc_yaw = gimbal_control.gimbal_rc_ctrl->rc.ch[YAW_CHANNEL];
    // gimbal_yaw_debug.mode = (uint8_t)gimbal_control.gimbal_yaw_motor.gimbal_motor_mode;
    // gimbal_yaw_debug.samples++;

#if GIMBAL_TEST_MODE
    J_scope_gimbal_test();
#endif

    vTaskDelay(GIMBAL_CONTROL_TIME);

#if INCLUDE_uxTaskGetStackHighWaterMark
    // 检查当前任务的堆栈
    gimbal_high_water = uxTaskGetStackHighWaterMark(NULL);
#endif
	
  }
}

/**
 * @brief          云台校准设置，将校准的云台中值以及最小最大机械相对角度
 * @param[in]      yaw_offse:yaw 中值
 * @param[in]      pitch_offset:pitch 中值
 * @param[in]      max_yaw:max_yaw:yaw 最大相对角度
 * @param[in]      min_yaw:yaw 最小相对角度
 * @param[in]      max_yaw:pitch 最大相对角度
 * @param[in]      min_yaw:pitch 最小相对角度
 * @retval         返回空
 * @waring         这个函数使用到gimbal_control 静态变量导致函数不适用以上通用指针复用
 */
void set_cali_gimbal_hook(const uint16_t yaw_offset, const uint16_t pitch_offset, const fp32 max_yaw, const fp32 min_yaw, const fp32 max_pitch, const fp32 min_pitch)
{
  gimbal_control.gimbal_yaw_motor.offset_ecd = yaw_offset;
  gimbal_control.gimbal_yaw_motor.max_relative_angle = max_yaw;
  gimbal_control.gimbal_yaw_motor.min_relative_angle = min_yaw;
	
  gimbal_control.gimbal_pitch_motor.offset_ecd = pitch_offset;
  gimbal_control.gimbal_pitch_motor.max_relative_angle = max_pitch;
  gimbal_control.gimbal_pitch_motor.min_relative_angle = min_pitch;
}

/**
 * @brief          云台校准计算，将校准记录的中值,最大 最小值返回
 * @param[out]     yaw 中值 指针
 * @param[out]     pitch 中值 指针
 * @param[out]     yaw 最大相对角度 指针
 * @param[out]     yaw 最小相对角度 指针
 * @param[out]     pitch 最大相对角度 指针
 * @param[out]     pitch 最小相对角度 指针
 * @retval         返回1 代表成功校准完毕， 返回0 代表未校准完
 * @waring         这个函数使用到gimbal_control 静态变量导致函数不适用以上通用指针复用
 */
bool_t cmd_cali_gimbal_hook(uint16_t *yaw_offset, uint16_t *pitch_offset, fp32 *max_yaw, fp32 *min_yaw, fp32 *max_pitch, fp32 *min_pitch)
{
  if (gimbal_control.gimbal_cali.step == 0)
  {
    gimbal_control.gimbal_cali.step = GIMBAL_CALI_START_STEP;
    // 保存进入时候的数据，作为起始数据，来判断最大，最小值
    gimbal_control.gimbal_cali.max_pitch = gimbal_control.gimbal_pitch_motor.absolute_angle;
    gimbal_control.gimbal_cali.max_pitch_ecd = gimbal_control.gimbal_pitch_motor.gimbal_motor_measure->ecd;
    gimbal_control.gimbal_cali.max_yaw = gimbal_control.gimbal_yaw_motor.absolute_angle;
    gimbal_control.gimbal_cali.max_yaw_ecd = gimbal_control.gimbal_yaw_motor.gimbal_motor_measure->ecd;
    gimbal_control.gimbal_cali.min_pitch = gimbal_control.gimbal_pitch_motor.absolute_angle;
    gimbal_control.gimbal_cali.min_pitch_ecd = gimbal_control.gimbal_pitch_motor.gimbal_motor_measure->ecd;
    gimbal_control.gimbal_cali.min_yaw = gimbal_control.gimbal_yaw_motor.absolute_angle;
    gimbal_control.gimbal_cali.min_yaw_ecd = gimbal_control.gimbal_yaw_motor.gimbal_motor_measure->ecd;
    return 0;
  }
  else if (gimbal_control.gimbal_cali.step == GIMBAL_CALI_END_STEP)
  {
    calc_gimbal_cali(&gimbal_control.gimbal_cali, yaw_offset, pitch_offset, max_yaw, min_yaw, max_pitch, min_pitch);
    (*max_yaw) -= GIMBAL_CALI_REDUNDANT_ANGLE;
    (*min_yaw) += GIMBAL_CALI_REDUNDANT_ANGLE;
    (*max_pitch) -= GIMBAL_CALI_REDUNDANT_ANGLE;
    (*min_pitch) += GIMBAL_CALI_REDUNDANT_ANGLE;
    gimbal_control.gimbal_yaw_motor.offset_ecd = *yaw_offset;
    gimbal_control.gimbal_yaw_motor.max_relative_angle = *max_yaw;
    gimbal_control.gimbal_yaw_motor.min_relative_angle = *min_yaw;
    gimbal_control.gimbal_pitch_motor.offset_ecd = *pitch_offset;
    gimbal_control.gimbal_pitch_motor.max_relative_angle = *max_pitch;
    gimbal_control.gimbal_pitch_motor.min_relative_angle = *min_pitch;
    gimbal_control.gimbal_cali.step = 0;
    return 1;
  }
  else
  {
    return 0;
  }
}

/**
 * @brief          云台校准计算，将校准记录的中值,最大 最小值
 * @param[out]     yaw 中值 指针
 * @param[out]     pitch 中值 指针
 * @param[out]     yaw 最大相对角度 指针
 * @param[out]     yaw 最小相对角度 指针
 * @param[out]     pitch 最大相对角度 指针
 * @param[out]     pitch 最小相对角度 指针
 * @retval         none
 */
static void calc_gimbal_cali(const gimbal_step_cali_t *gimbal_cali, uint16_t *yaw_offset, uint16_t *pitch_offset, fp32 *max_yaw, fp32 *min_yaw, fp32 *max_pitch, fp32 *min_pitch)
{
  if (gimbal_cali == NULL || yaw_offset == NULL || pitch_offset == NULL || max_yaw == NULL || min_yaw == NULL || max_pitch == NULL || min_pitch == NULL)
  {
    return;
  }

  int16_t temp_max_ecd = 0, temp_min_ecd = 0, temp_ecd = 0;

#if YAW_TURN
  temp_ecd = gimbal_cali->min_yaw_ecd - gimbal_cali->max_yaw_ecd;

  if (temp_ecd < 0)
  {
    temp_ecd += ECD_RANGE;
  }
  temp_ecd = gimbal_cali->max_yaw_ecd + (temp_ecd / 2);

  ecd_format(temp_ecd);
  *yaw_offset = temp_ecd;
  *max_yaw = -motor_ecd_to_angle_change(gimbal_cali->max_yaw_ecd, *yaw_offset);
  *min_yaw = -motor_ecd_to_angle_change(gimbal_cali->min_yaw_ecd, *yaw_offset);

#else

  temp_ecd = gimbal_cali->max_yaw_ecd - gimbal_cali->min_yaw_ecd;

  if (temp_ecd < 0)
  {
    temp_ecd += ECD_RANGE;
  }
  temp_ecd = gimbal_cali->max_yaw_ecd - (temp_ecd / 2);

  ecd_format(temp_ecd);
  *yaw_offset = temp_ecd;
  *max_yaw = motor_ecd_to_angle_change(gimbal_cali->max_yaw_ecd, *yaw_offset);
  *min_yaw = motor_ecd_to_angle_change(gimbal_cali->min_yaw_ecd, *yaw_offset);

#endif

#if PITCH_TURN

  temp_ecd = (int16_t)(gimbal_cali->max_pitch / MOTOR_ECD_TO_RAD);
  temp_max_ecd = gimbal_cali->max_pitch_ecd + temp_ecd;
  temp_ecd = (int16_t)(gimbal_cali->min_pitch / MOTOR_ECD_TO_RAD);
  temp_min_ecd = gimbal_cali->min_pitch_ecd + temp_ecd;

  ecd_format(temp_max_ecd);
  ecd_format(temp_min_ecd);

  temp_ecd = temp_max_ecd - temp_min_ecd;

  if (temp_ecd > HALF_ECD_RANGE)
  {
    temp_ecd -= ECD_RANGE;
  }
  else if (temp_ecd < -HALF_ECD_RANGE)
  {
    temp_ecd += ECD_RANGE;
  }

  if (temp_max_ecd > temp_min_ecd)
  {
    temp_min_ecd += ECD_RANGE;
  }

  temp_ecd = temp_max_ecd - temp_ecd / 2;

  ecd_format(temp_ecd);

  *pitch_offset = temp_ecd;

  *max_pitch = -motor_ecd_to_angle_change(gimbal_cali->max_pitch_ecd, *pitch_offset);
  *min_pitch = -motor_ecd_to_angle_change(gimbal_cali->min_pitch_ecd, *pitch_offset);

#else
  temp_ecd = (int16_t)(gimbal_cali->max_pitch / MOTOR_ECD_TO_RAD);
  temp_max_ecd = gimbal_cali->max_pitch_ecd - temp_ecd;
  temp_ecd = (int16_t)(gimbal_cali->min_pitch / MOTOR_ECD_TO_RAD);
  temp_min_ecd = gimbal_cali->min_pitch_ecd - temp_ecd;

  ecd_format(temp_max_ecd);
  ecd_format(temp_min_ecd);

  temp_ecd = temp_max_ecd - temp_min_ecd;

  if (temp_ecd > HALF_ECD_RANGE)
  {
    temp_ecd -= ECD_RANGE;
  }
  else if (temp_ecd < -HALF_ECD_RANGE)
  {
    temp_ecd += ECD_RANGE;
  }

  temp_ecd = temp_max_ecd - temp_ecd / 2;

  ecd_format(temp_ecd);

  *pitch_offset = temp_ecd;

  *max_pitch = motor_ecd_to_angle_change(gimbal_cali->max_pitch_ecd, *pitch_offset);
  *min_pitch = motor_ecd_to_angle_change(gimbal_cali->min_pitch_ecd, *pitch_offset);
#endif
}

/**
 * @brief          返回yaw 电机数据指针
 * @param[in]      none
 * @retval         yaw电机指针
 */
const gimbal_motor_t *get_yaw_motor_point(void)
{
  return &gimbal_control.gimbal_yaw_motor;
}

/**
 * @brief          返回pitch 电机数据指针
 * @param[in]      none
 * @retval         pitch
 */
const gimbal_motor_t *get_pitch_motor_point(void)
{
  return &gimbal_control.gimbal_pitch_motor;
}

/**
 * @brief          初始化"gimbal_control"变量，包括pid初始化， 遥控器指针初始化，云台电机指针初始化，陀螺仪角度指针初始化
 * @param[out]     init:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_init(gimbal_control_t *init)
{
  // 俯仰角 速度PID
  static const fp32 Pitch_speed_pid[3] = {PITCH_SPEED_PID_KP, PITCH_SPEED_PID_KI, PITCH_SPEED_PID_KD};
  // 偏航角 数据PID
  static const fp32 Yaw_speed_pid[3] = {YAW_SPEED_PID_KP, YAW_SPEED_PID_KI, YAW_SPEED_PID_KD};

  // 电机数据指针获取
  // 偏航角数据
  init->gimbal_yaw_motor.gimbal_motor_measure = get_yaw_gimbal_motor_measure_point();
  // 俯仰角数据：pitch 轴为达妙 DM-J4340P，反馈由 MIT 帧解析后换算成 motor_measure_t
  (void)dm_gimbal_pitch_init();
  init->gimbal_pitch_motor.gimbal_motor_measure = dm_gimbal_pitch_measure();

  // 陀螺仪数据
  init->gimbal_INT_angle_point = get_INS_angle_point();

  // 角速度数据
  init->gimbal_INT_gyro_point = get_gyro_data_point();

  // 遥控器数据指针获取
  init->gimbal_rc_ctrl = get_remote_control_point();

  // 初始化电机模式

  // 偏航角模式 陀螺仪角度控制
  init->gimbal_yaw_motor.gimbal_motor_mode = init->gimbal_yaw_motor.last_gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
  // 俯仰角模式 陀螺仪角度控制
  init->gimbal_pitch_motor.gimbal_motor_mode = init->gimbal_pitch_motor.last_gimbal_motor_mode = GIMBAL_MOTOR_GYRO;

  // 初始化yaw电机pid
  gimbal_PID_init(&init->gimbal_yaw_motor.gimbal_motor_absolute_angle_pid, YAW_GYRO_ABSOLUTE_PID_MAX_OUT, YAW_GYRO_ABSOLUTE_PID_MAX_IOUT, YAW_GYRO_ABSOLUTE_PID_KP, YAW_GYRO_ABSOLUTE_PID_KI, YAW_GYRO_ABSOLUTE_PID_KD);
  gimbal_PID_init(&init->gimbal_yaw_motor.gimbal_motor_relative_angle_pid, YAW_ENCODE_RELATIVE_PID_MAX_OUT, YAW_ENCODE_RELATIVE_PID_MAX_IOUT, YAW_ENCODE_RELATIVE_PID_KP, YAW_ENCODE_RELATIVE_PID_KI, YAW_ENCODE_RELATIVE_PID_KD);
  PID_init(&init->gimbal_yaw_motor.gimbal_motor_gyro_pid, PID_POSITION, Yaw_speed_pid, YAW_SPEED_PID_MAX_OUT, YAW_SPEED_PID_MAX_IOUT);
  // 初始化pitch电机pid
  gimbal_PID_init(&init->gimbal_pitch_motor.gimbal_motor_absolute_angle_pid, PITCH_GYRO_ABSOLUTE_PID_MAX_OUT, PITCH_GYRO_ABSOLUTE_PID_MAX_IOUT, PITCH_GYRO_ABSOLUTE_PID_KP, PITCH_GYRO_ABSOLUTE_PID_KI, PITCH_GYRO_ABSOLUTE_PID_KD);
  // 初始化 电机PID
  gimbal_PID_init(&init->gimbal_pitch_motor.gimbal_motor_relative_angle_pid, PITCH_ENCODE_RELATIVE_PID_MAX_OUT, PITCH_ENCODE_RELATIVE_PID_MAX_IOUT, PITCH_ENCODE_RELATIVE_PID_KP, PITCH_ENCODE_RELATIVE_PID_KI, PITCH_ENCODE_RELATIVE_PID_KD);
  // PID初始化
  PID_init(&init->gimbal_pitch_motor.gimbal_motor_gyro_pid, PID_POSITION, Pitch_speed_pid, PITCH_SPEED_PID_MAX_OUT, PITCH_SPEED_PID_MAX_IOUT);

  // 清除所有PID
  gimbal_total_pid_clear(init);
  // 更新数据
  gimbal_feedback_update(init);

  // 初始化数据
  // 初始化偏航角数据
  init->gimbal_yaw_motor.absolute_angle_set = init->gimbal_yaw_motor.absolute_angle;
  init->gimbal_yaw_motor.relative_angle_set = init->gimbal_yaw_motor.relative_angle;
  init->gimbal_yaw_motor.motor_gyro_set = init->gimbal_yaw_motor.motor_gyro;
  // 初始化俯仰角数据
  init->gimbal_pitch_motor.absolute_angle_set = init->gimbal_pitch_motor.absolute_angle;
  init->gimbal_pitch_motor.relative_angle_set = init->gimbal_pitch_motor.relative_angle;
  init->gimbal_pitch_motor.motor_gyro_set = init->gimbal_pitch_motor.motor_gyro;

#if GIMBAL_YAW_CONTROL_ALGORITHM == GIMBAL_YAW_CONTROL_SMC
  smc_controller_init(&yaw_smc_controller);
#endif
  yaw_smc_follow_init(&yaw_smc_follow,
                      GIMBAL_YAW_SMC_FOLLOW_FREQUENCY_HZ,
                      GIMBAL_YAW_SMC_FOLLOW_AMPLITUDE_DEG * PI / 180.0f,
                      GIMBAL_YAW_SMC_FOLLOW_WAVEFORM);

}

/**
 * @brief          设置云台控制模式，主要在'gimbal_behaviour_mode_set'函数中改变
 * @param[out]     gimbal_set_mode:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_set_mode(gimbal_control_t *set_mode)
{
  if (set_mode == NULL)
  {
    return;
  }
  // 云台模式设置
  gimbal_behaviour_mode_set(set_mode);
}

/**
 * @brief          底盘测量数据更新，包括电机速度，欧拉角度，机器人速度
 * @param[out]     gimbal_feedback_update:"gimbal_control"变量指针.
 * @retval         none
 */
//static void gimbal_feedback_update(gimbal_control_t *feedback_update)
//{
//  if (feedback_update == NULL)
//  {
//    return;
//  }
//  // 云台数据更新
//  feedback_update->gimbal_pitch_motor.absolute_angle = *(feedback_update->gimbal_INT_angle_point + INS_PITCH_ADDRESS_OFFSET);

//#if PITCH_TURN
//  feedback_update->gimbal_pitch_motor.relative_angle = -motor_ecd_to_angle_change(feedback_update->gimbal_pitch_motor.gimbal_motor_measure->ecd,
//                                                                                  feedback_update->gimbal_pitch_motor.offset_ecd);
//#else

//  feedback_update->gimbal_pitch_motor.relative_angle = motor_ecd_to_angle_change(feedback_update->gimbal_pitch_motor.gimbal_motor_measure->ecd,
//                                                                                 feedback_update->gimbal_pitch_motor.offset_ecd);
//#endif

//  feedback_update->gimbal_pitch_motor.motor_gyro = *(feedback_update->gimbal_INT_gyro_point + INS_GYRO_Y_ADDRESS_OFFSET);

//  feedback_update->gimbal_yaw_motor.absolute_angle = *(feedback_update->gimbal_INT_angle_point + INS_YAW_ADDRESS_OFFSET);

//#if YAW_TURN
//  feedback_update->gimbal_yaw_motor.relative_angle = -motor_ecd_to_angle_change(feedback_update->gimbal_yaw_motor.gimbal_motor_measure->ecd,
//                                                                                feedback_update->gimbal_yaw_motor.offset_ecd);

//#else
//  feedback_update->gimbal_yaw_motor.relative_angle = motor_ecd_to_angle_change(feedback_update->gimbal_yaw_motor.gimbal_motor_measure->ecd,
//                                                                               feedback_update->gimbal_yaw_motor.offset_ecd);
//#endif
//  feedback_update->gimbal_yaw_motor.motor_gyro = arm_cos_f32(feedback_update->gimbal_pitch_motor.relative_angle) * (*(feedback_update->gimbal_INT_gyro_point + INS_GYRO_Z_ADDRESS_OFFSET)) - arm_sin_f32(feedback_update->gimbal_pitch_motor.relative_angle) * (*(feedback_update->gimbal_INT_gyro_point + INS_GYRO_X_ADDRESS_OFFSET));
//}
static void gimbal_feedback_update(gimbal_control_t *feedback_update)
{
    if (feedback_update == NULL) return;

    // ==========================================
    // 1. Pitch 轴更新：本云台机械 pitch 绕机体 X 轴，对应 AHRS 的 roll/X 通道。
    //    IMU 安装矩阵已经在 INS_task.c 中完成坐标变换，这里不能再次交换到 pitch/Y。
    //    实机抬头时编码器、INS_ROLL 和 INS_GYRO_X 均为正向；正力矩也抬头。
    //    角度与角速度须保持同向，取负会使速度反馈变为正反馈。
    // ==========================================
    feedback_update->gimbal_pitch_motor.absolute_angle = *(feedback_update->gimbal_INT_angle_point + INS_ROLL_ADDRESS_OFFSET);
    
    #if PITCH_TURN
        feedback_update->gimbal_pitch_motor.relative_angle = -motor_ecd_to_angle_change(feedback_update->gimbal_pitch_motor.gimbal_motor_measure->ecd, feedback_update->gimbal_pitch_motor.offset_ecd);
    #else
        feedback_update->gimbal_pitch_motor.relative_angle = motor_ecd_to_angle_change(feedback_update->gimbal_pitch_motor.gimbal_motor_measure->ecd, feedback_update->gimbal_pitch_motor.offset_ecd);
    #endif

    feedback_update->gimbal_pitch_motor.motor_gyro = *(feedback_update->gimbal_INT_gyro_point + INS_GYRO_X_ADDRESS_OFFSET);


    // ==========================================
    // 2. Yaw 轴更新 (这里补回了相对角度计算！)
    // ==========================================
    
    // (1) 绝对角度
    feedback_update->gimbal_yaw_motor.absolute_angle = *(feedback_update->gimbal_INT_angle_point + INS_YAW_ADDRESS_OFFSET);

    // (2) 【关键修复】补回相对角度计算
    // 之前这里被删掉了，导致数据永远是0
    #if YAW_TURN
        feedback_update->gimbal_yaw_motor.relative_angle = -motor_ecd_to_angle_change(feedback_update->gimbal_yaw_motor.gimbal_motor_measure->ecd, feedback_update->gimbal_yaw_motor.offset_ecd);
    #else
        feedback_update->gimbal_yaw_motor.relative_angle = motor_ecd_to_angle_change(feedback_update->gimbal_yaw_motor.gimbal_motor_measure->ecd, feedback_update->gimbal_yaw_motor.offset_ecd);
    #endif

    // (3) 角速度
    feedback_update->gimbal_yaw_motor.motor_gyro = *(feedback_update->gimbal_INT_gyro_point + INS_GYRO_Z_ADDRESS_OFFSET); 
}
/**
 * @brief          计算ecd与offset_ecd之间的相对角度
 * @param[in]      ecd: 电机当前编码
 * @param[in]      offset_ecd: 电机中值编码
 * @retval         相对角度，单位rad
 */
static fp32 motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd)
{
  int32_t relative_ecd = ecd - offset_ecd;
  if (relative_ecd > HALF_ECD_RANGE)
  {
    relative_ecd -= ECD_RANGE;
  }
  else if (relative_ecd < -HALF_ECD_RANGE)
  {
    relative_ecd += ECD_RANGE;
  }

  return relative_ecd * MOTOR_ECD_TO_RAD;
}

/**
 * @brief          云台模式改变，有些参数需要改变，例如控制yaw角度设定值应该变成当前yaw角度
 * @param[out]     gimbal_mode_change:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_mode_change_control_transit(gimbal_control_t *gimbal_mode_change)
{
  if (gimbal_mode_change == NULL)
  {
    return;
  }
  // yaw电机状态机切换保存数据
  if (gimbal_mode_change->gimbal_yaw_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_RAW && gimbal_mode_change->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_RAW)
  {
    gimbal_mode_change->gimbal_yaw_motor.raw_cmd_current = gimbal_mode_change->gimbal_yaw_motor.current_set = gimbal_mode_change->gimbal_yaw_motor.given_current;
  }
  else if (gimbal_mode_change->gimbal_yaw_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_GYRO && gimbal_mode_change->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_GYRO)
  {
    gimbal_mode_change->gimbal_yaw_motor.absolute_angle_set = gimbal_mode_change->gimbal_yaw_motor.absolute_angle;
  }
  else if (gimbal_mode_change->gimbal_yaw_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_ENCONDE && gimbal_mode_change->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
  {
    gimbal_mode_change->gimbal_yaw_motor.relative_angle_set = gimbal_mode_change->gimbal_yaw_motor.relative_angle;
  }
#if GIMBAL_YAW_CONTROL_ALGORITHM == GIMBAL_YAW_CONTROL_SMC
  {
    gimbal_motor_mode_e previous_mode = gimbal_mode_change->gimbal_yaw_motor.last_gimbal_motor_mode;
    gimbal_motor_mode_e current_mode = gimbal_mode_change->gimbal_yaw_motor.gimbal_motor_mode;
    if (previous_mode != current_mode &&
        (previous_mode == GIMBAL_MOTOR_GYRO || current_mode == GIMBAL_MOTOR_GYRO))
    {
      smc_controller_reset(&yaw_smc_controller);
    }
  }
#endif
  gimbal_mode_change->gimbal_yaw_motor.last_gimbal_motor_mode =
      gimbal_mode_change->gimbal_yaw_motor.gimbal_motor_mode;

  // pitch电机状态机切换保存数据
  if (gimbal_mode_change->gimbal_pitch_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_RAW && gimbal_mode_change->gimbal_pitch_motor.gimbal_motor_mode == GIMBAL_MOTOR_RAW)
  {
    gimbal_mode_change->gimbal_pitch_motor.raw_cmd_current = gimbal_mode_change->gimbal_pitch_motor.current_set = gimbal_mode_change->gimbal_pitch_motor.given_current;
  }
  else if (gimbal_mode_change->gimbal_pitch_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_GYRO && gimbal_mode_change->gimbal_pitch_motor.gimbal_motor_mode == GIMBAL_MOTOR_GYRO)
  {
    gimbal_mode_change->gimbal_pitch_motor.absolute_angle_set = gimbal_mode_change->gimbal_pitch_motor.absolute_angle;
  }
  else if (gimbal_mode_change->gimbal_pitch_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_ENCONDE && gimbal_mode_change->gimbal_pitch_motor.gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
  {
    gimbal_mode_change->gimbal_pitch_motor.relative_angle_set = gimbal_mode_change->gimbal_pitch_motor.relative_angle;
  }
  gimbal_mode_change->gimbal_pitch_motor.last_gimbal_motor_mode = gimbal_mode_change->gimbal_pitch_motor.gimbal_motor_mode;
}

/**
 * @brief          设置云台控制设定值，控制值是通过gimbal_behaviour_control_set函数设置的
 * @param[out]     gimbal_set_control:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_set_control(gimbal_control_t *set_control)
{
  if (set_control == NULL)
  {
    return;
  }

  fp32 add_yaw_angle = 0.0f;
  fp32 add_pitch_angle = 0.0f;

  if (gimbal_yaw_smc_follow_control(set_control))
  {
    set_control->gimbal_yaw_motor.vision_rate_feedforward = 0.0f;
    set_control->gimbal_pitch_motor.vision_rate_feedforward = 0.0f;
    set_control->gimbal_yaw_motor.vision_rate_active = 0U;
    set_control->gimbal_pitch_motor.vision_rate_active = 0U;
    return;
  }
  if (gimbal_jetson_control(set_control)) return;

  gimbal_behaviour_control_set(&add_yaw_angle, &add_pitch_angle, set_control);
  // yaw电机模式控制
  if (set_control->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_RAW)
  {
    // raw模式下，直接发送控制值
    set_control->gimbal_yaw_motor.raw_cmd_current = add_yaw_angle;
  }
  else if (set_control->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_GYRO)
  {
    // gyro模式下，陀螺仪角度控制
    gimbal_absolute_angle_limit(&set_control->gimbal_yaw_motor, add_yaw_angle, User_yaw);
  }
  else if (set_control->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
  {
    // enconde模式下，电机编码角度控制
    gimbal_relative_angle_limit(&set_control->gimbal_yaw_motor, add_yaw_angle, User_yaw);
  }

  // pitch电机模式控制
  if (set_control->gimbal_pitch_motor.gimbal_motor_mode == GIMBAL_MOTOR_RAW)
  {
    // raw模式下，直接发送控制值
    set_control->gimbal_pitch_motor.raw_cmd_current = add_pitch_angle;
  }
  else if (set_control->gimbal_pitch_motor.gimbal_motor_mode == GIMBAL_MOTOR_GYRO)
  {
    // gyro模式下，陀螺仪角度控制
    gimbal_absolute_angle_limit(&set_control->gimbal_pitch_motor, add_pitch_angle, User_pitch);
  }
  else if (set_control->gimbal_pitch_motor.gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
  {
    // enconde模式下，电机编码角度控制
    gimbal_relative_angle_limit(&set_control->gimbal_pitch_motor, add_pitch_angle, User_pitch);
  }
}

/**
 * @brief          云台控制模式:GIMBAL_MOTOR_GYRO，使用陀螺仪计算的欧拉角进行控制
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */
static fp32 gimbal_angle_increment_limit(fp32 add, unsigned char axis)
{
    fp32 dt_s = gimbal_control_dt_s;
    fp32 rate = axis == User_yaw ? GIMBAL_YAW_ANGLE_RATE_RAD_S : GIMBAL_PITCH_ANGLE_RATE_RAD_S;
    fp32 max_step;

    if (!(dt_s > 0.0f) || !(add > -1.0e30f && add < 1.0e30f)) return 0.0f;
    if (dt_s > GIMBAL_ANGLE_RATE_MAX_DT_S) dt_s = GIMBAL_ANGLE_RATE_MAX_DT_S;
    max_step = rate * dt_s;
    if (add > max_step) return max_step;
    if (add < -max_step) return -max_step;
    return add;
}

static fp32 gimbal_yaw_target_update(fp32 actual, fp32 target, fp32 add)
{
    fp32 error = rad_format(target - actual);
    fp32 available;

    // 只裁剪本周期输入，不能把已有目标改写成 actual +/- limit。
    // 超前量已因外部扰动越界时，仍允许反向输入减小误差。
    if (add > 0.0f)
    {
        available = YAW_MAX_TARGET_LEAD_RAD - error;
        if (available < 0.0f) available = 0.0f;
        if (add > available) add = available;
    }
    else if (add < 0.0f)
    {
        available = -YAW_MAX_TARGET_LEAD_RAD - error;
        if (available > 0.0f) available = 0.0f;
        if (add < available) add = available;
    }

    return rad_format(target + add);
}

static void gimbal_absolute_angle_limit(gimbal_motor_t *gimbal_motor, fp32 add, unsigned char set)
{
    if (gimbal_motor == NULL) return;
    add = gimbal_angle_increment_limit(add, set);

    if (set == User_yaw)
    {
        gimbal_motor->absolute_angle_set = gimbal_yaw_target_update(
            gimbal_motor->absolute_angle, gimbal_motor->absolute_angle_set, add);
        return;
    }

    // 1. 累加控制增量
    gimbal_motor->absolute_angle_set += add;

    // 2. Pitch轴：【核心修复】动态底盘姿态限幅
    if (set == User_pitch)
    {
        // 计算当前底盘的倾角 (底盘倾角 = 大地绝对角度 - 云台相对底盘角度)
        fp32 chassis_tilt = gimbal_motor->absolute_angle - gimbal_motor->relative_angle;

        // 将底盘的机械相对死区，映射到当前的大地绝对坐标系下，并向内收缩 PITCH_LIMIT_DEADZONE (约2.8度)
        fp32 dynamic_max_abs = gimbal_motor->max_relative_angle + chassis_tilt - PITCH_LIMIT_DEADZONE;
        fp32 dynamic_min_abs = gimbal_motor->min_relative_angle + chassis_tilt + PITCH_LIMIT_DEADZONE;

        // 严格限幅：无论底盘怎么晃，或者自瞄给多大增量，绝对目标值永远进不了机械死区
        if (gimbal_motor->absolute_angle_set > dynamic_max_abs)
        {
            gimbal_motor->absolute_angle_set = dynamic_max_abs;
        }
        else if (gimbal_motor->absolute_angle_set < dynamic_min_abs)
        {
            gimbal_motor->absolute_angle_set = dynamic_min_abs;
        }
    }
}

static fp32 gimbal_auto_aim_target_update(fp32 current_target,
                                          fp32 desired_target,
                                          fp32 *target_rate,
                                          fp32 max_rate,
                                          fp32 max_accel,
                                          fp32 dt_s,
                                          unsigned char axis)
{
  fp32 error;
  fp32 desired_rate;
  fp32 stopping_rate;
  fp32 rate_delta;
  fp32 max_rate_delta;
  fp32 next_target;

  if (target_rate == NULL || !(dt_s > 0.0f) ||
      !(max_rate > 0.0f) || !(max_accel > 0.0f))
  {
    if (target_rate != NULL) *target_rate = 0.0f;
    return current_target;
  }

  error = axis == User_yaw ? rad_format(desired_target - current_target)
                           : desired_target - current_target;
  desired_rate = error / dt_s;
  /* Brake before reaching a stationary target. Using error/dt alone produces
   * persistent overshoot with an acceleration-limited velocity state. */
  stopping_rate = sqrtf(2.0f * max_accel * fabsf(error));
  if (desired_rate > stopping_rate) desired_rate = stopping_rate;
  if (desired_rate < -stopping_rate) desired_rate = -stopping_rate;
  if (desired_rate > max_rate) desired_rate = max_rate;
  if (desired_rate < -max_rate) desired_rate = -max_rate;

  max_rate_delta = max_accel * dt_s;
  rate_delta = desired_rate - *target_rate;
  if (rate_delta > max_rate_delta) rate_delta = max_rate_delta;
  if (rate_delta < -max_rate_delta) rate_delta = -max_rate_delta;
  *target_rate += rate_delta;

  next_target = current_target + *target_rate * dt_s;
  return axis == User_yaw ? rad_format(next_target) : next_target;
}

/**
 * @brief          云台控制模式:GIMBAL_MOTOR_ENCONDE，使用编码相对角进行控制
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */

static bool_t gimbal_yaw_smc_follow_control(gimbal_control_t *control)
{
  gimbal_motor_t *yaw;
  bool_t enabled;
  bool_t was_active;
  bool_t running;
  fp32 target;

  if (control == NULL || control->gimbal_rc_ctrl == NULL)
  {
    return 0U;
  }

  yaw = &control->gimbal_yaw_motor;
  was_active = yaw_smc_follow.active;
  enabled = GIMBAL_YAW_SMC_FOLLOW_ENABLE &&
            switch_is_mid(control->gimbal_rc_ctrl->rc.s[GIMBAL_YAW_SMC_FOLLOW_SWITCH_CHANNEL]) &&
            !toe_is_error(DBUS_TOE) &&
            yaw->gimbal_motor_mode == GIMBAL_MOTOR_GYRO;
  running = yaw_smc_follow_update(&yaw_smc_follow, enabled, HAL_GetTick(),
                                  yaw->absolute_angle, &target);

  if (running)
  {
    gimbal_absolute_angle_limit(yaw,
                                rad_format(target - yaw->absolute_angle_set),
                                User_yaw);
    gimbal_yaw_debug.test_target = target;
    gimbal_yaw_debug.test_active = 1U;
    return 1U;
  }

  gimbal_yaw_debug.test_active = 0U;
  gimbal_yaw_debug.test_target = yaw->absolute_angle;
  if (was_active)
  {
    yaw->absolute_angle_set = yaw->absolute_angle;
    gimbal_PID_clear(&yaw->gimbal_motor_absolute_angle_pid);
    PID_clear(&yaw->gimbal_motor_gyro_pid);
#if GIMBAL_YAW_CONTROL_ALGORITHM == GIMBAL_YAW_CONTROL_SMC
    smc_controller_reset(&yaw_smc_controller);
#endif
    return 1U;
  }
  return 0U;
}

/* Slew only the received velocity; angle-reference differentiation must not
 * be added again when SMC consumes this explicit reference velocity. */
static fp32 gimbal_auto_aim_feedforward_update(fp32 current_rate, fp32 desired_rate,
                                               fp32 max_rate, fp32 max_accel, fp32 dt_s)
{
    fp32 delta, max_delta;
    if (!(dt_s > 0.0f) || !(desired_rate > -1.0e30f && desired_rate < 1.0e30f))
        return 0.0f;
    if (desired_rate > max_rate) desired_rate = max_rate;
    if (desired_rate < -max_rate) desired_rate = -max_rate;
    max_delta = max_accel * dt_s;
    delta = desired_rate - current_rate;
    if (delta > max_delta) delta = max_delta;
    if (delta < -max_delta) delta = -max_delta;
    return current_rate + delta;
}

static bool_t gimbal_jetson_control(gimbal_control_t *control)
{
    static bool_t target_limiter_active = 0;
    static uint32_t last_frame_seq = 0;
    static fp32 desired_yaw_target = 0.0f;
    static fp32 desired_pitch_target = 0.0f;
    static fp32 yaw_target_rate = 0.0f;
    static fp32 pitch_target_rate = 0.0f;
    fp32 yaw_next_target, pitch_next_target, dt_s;
    fp32 chassis_tilt, pitch_min, pitch_max, yaw_lead;
    uint32_t frame_seq;

    if (control == NULL || control->gimbal_rc_ctrl == NULL ||
        !switch_is_up(control->gimbal_rc_ctrl->rc.s[GIMBAL_AUTO_AIM_SWITCH_CHANNEL]) ||
        switch_is_down(control->gimbal_rc_ctrl->rc.s[GIMBAL_MODE_CHANNEL]) ||
        toe_is_error(DBUS_TOE) ||
        control->gimbal_yaw_motor.gimbal_motor_mode != GIMBAL_MOTOR_GYRO ||
        control->gimbal_pitch_motor.gimbal_motor_mode != GIMBAL_MOTOR_GYRO ||
        !usb_jetson_rx.online || !usb_jetson_rx.tracking ||
        (uint32_t)(HAL_GetTick() - usb_jetson_rx.last_rx_ms) >= USB_JETSON_RX_TIMEOUT_MS ||
        !(gimbal_control_dt_s > 0.0f && gimbal_control_dt_s < 1.0e30f))
    {
        target_limiter_active = 0;
        yaw_target_rate = pitch_target_rate = 0.0f;
        if (control != NULL)
        {
            control->gimbal_yaw_motor.vision_rate_feedforward = 0.0f;
            control->gimbal_pitch_motor.vision_rate_feedforward = 0.0f;
            control->gimbal_yaw_motor.vision_rate_active = 0U;
            control->gimbal_pitch_motor.vision_rate_active = 0U;
        }
        return 0;
    }

    /* USB task publishes online last; this higher-priority task cannot read
     * angles and velocities from different frames. Per the working driver,
     * yaw/pitch are relative errors (left/nose-up positive), not world angles. */
    frame_seq = usb_jetson_rx.frame_seq;
    if (!target_limiter_active || !control->gimbal_yaw_motor.vision_rate_active)
    {
        yaw_target_rate = pitch_target_rate = 0.0f;
        /* Entry holds the measured attitude, never an old absolute target. */
        control->gimbal_yaw_motor.absolute_angle_set = control->gimbal_yaw_motor.absolute_angle;
        control->gimbal_pitch_motor.absolute_angle_set = control->gimbal_pitch_motor.absolute_angle;
        target_limiter_active = 0;
    }
    if (!target_limiter_active || frame_seq != last_frame_seq)
    {
        /* Capture one correction against CURRENT feedback per received frame.
         * Reusing the same frame must not integrate its error repeatedly.
         * Zero error at any IMU heading means hold that heading. */
        desired_yaw_target = rad_format(control->gimbal_yaw_motor.absolute_angle +
            AUTO_AIM_YAW_INPUT_SIGN * fmodf(usb_jetson_rx.yaw, 2.0f * PI));
        desired_pitch_target = control->gimbal_pitch_motor.absolute_angle +
            AUTO_AIM_PITCH_INPUT_SIGN * usb_jetson_rx.pitch;
        last_frame_seq = frame_seq;
        target_limiter_active = 1U;
    }

    dt_s = gimbal_control_dt_s;
    if (dt_s > GIMBAL_ANGLE_RATE_MAX_DT_S) dt_s = GIMBAL_ANGLE_RATE_MAX_DT_S;
    yaw_next_target = gimbal_auto_aim_target_update(
        control->gimbal_yaw_motor.absolute_angle_set, desired_yaw_target,
        &yaw_target_rate, AUTO_AIM_YAW_TARGET_RATE_RAD_S,
        AUTO_AIM_YAW_TARGET_ACCEL_RAD_S2, dt_s, User_yaw);
    pitch_next_target = gimbal_auto_aim_target_update(
        control->gimbal_pitch_motor.absolute_angle_set, desired_pitch_target,
        &pitch_target_rate, AUTO_AIM_PITCH_TARGET_RATE_RAD_S,
        AUTO_AIM_PITCH_TARGET_ACCEL_RAD_S2, dt_s, User_pitch);
    gimbal_absolute_angle_limit(&control->gimbal_yaw_motor,
        rad_format(yaw_next_target - control->gimbal_yaw_motor.absolute_angle_set), User_yaw);
    gimbal_absolute_angle_limit(&control->gimbal_pitch_motor,
        pitch_next_target - control->gimbal_pitch_motor.absolute_angle_set, User_pitch);

    control->gimbal_yaw_motor.vision_rate_feedforward = gimbal_auto_aim_feedforward_update(
        control->gimbal_yaw_motor.vision_rate_feedforward,
        AUTO_AIM_YAW_INPUT_SIGN * AUTO_AIM_YAW_FF_GAIN * usb_jetson_rx.yaw_vel,
        AUTO_AIM_YAW_TARGET_RATE_RAD_S, AUTO_AIM_YAW_TARGET_ACCEL_RAD_S2, dt_s);
    control->gimbal_pitch_motor.vision_rate_feedforward = gimbal_auto_aim_feedforward_update(
        control->gimbal_pitch_motor.vision_rate_feedforward,
        AUTO_AIM_PITCH_INPUT_SIGN * AUTO_AIM_PITCH_FF_GAIN * usb_jetson_rx.pitch_vel,
        AUTO_AIM_PITCH_TARGET_RATE_RAD_S, AUTO_AIM_PITCH_TARGET_ACCEL_RAD_S2, dt_s);

    chassis_tilt = control->gimbal_pitch_motor.absolute_angle - control->gimbal_pitch_motor.relative_angle;
    pitch_min = control->gimbal_pitch_motor.min_relative_angle + chassis_tilt + PITCH_LIMIT_DEADZONE;
    pitch_max = control->gimbal_pitch_motor.max_relative_angle + chassis_tilt - PITCH_LIMIT_DEADZONE;
    if ((control->gimbal_pitch_motor.vision_rate_feedforward > 0.0f &&
         (control->gimbal_pitch_motor.absolute_angle_set >= pitch_max ||
          control->gimbal_pitch_motor.absolute_angle >= pitch_max)) ||
        (control->gimbal_pitch_motor.vision_rate_feedforward < 0.0f &&
         (control->gimbal_pitch_motor.absolute_angle_set <= pitch_min ||
          control->gimbal_pitch_motor.absolute_angle <= pitch_min)))
        control->gimbal_pitch_motor.vision_rate_feedforward = 0.0f;
    yaw_lead = rad_format(control->gimbal_yaw_motor.absolute_angle_set - control->gimbal_yaw_motor.absolute_angle);
    if ((yaw_lead >= YAW_MAX_TARGET_LEAD_RAD && control->gimbal_yaw_motor.vision_rate_feedforward > 0.0f) ||
        (yaw_lead <= -YAW_MAX_TARGET_LEAD_RAD && control->gimbal_yaw_motor.vision_rate_feedforward < 0.0f))
        control->gimbal_yaw_motor.vision_rate_feedforward = 0.0f;
    control->gimbal_yaw_motor.vision_rate_active = 1U;
    control->gimbal_pitch_motor.vision_rate_active = 1U;
    return 1;
}

static void gimbal_relative_angle_limit(gimbal_motor_t *gimbal_motor, fp32 add, unsigned char set)
{
    if (gimbal_motor == NULL) return;
    add = gimbal_angle_increment_limit(add, set);

    if (set == User_yaw)
    {
        gimbal_motor->relative_angle_set = gimbal_yaw_target_update(
            gimbal_motor->relative_angle, gimbal_motor->relative_angle_set, add);
        return;
    }

    gimbal_motor->relative_angle_set += add;

    if (set == User_pitch)
    {
        // 【核心修复】：向内收缩一个死区，绝不把目标定在物理撞击点上
        fp32 safe_max = gimbal_motor->max_relative_angle - PITCH_LIMIT_DEADZONE;
        fp32 safe_min = gimbal_motor->min_relative_angle + PITCH_LIMIT_DEADZONE;

        // 是否超过安全的上下界
        if (gimbal_motor->relative_angle_set > safe_max)
        {
            gimbal_motor->relative_angle_set = safe_max;
        }
        else if (gimbal_motor->relative_angle_set < safe_min)
        {
            gimbal_motor->relative_angle_set = safe_min;
        }
    }
}

/**
 * @brief          控制循环，根据控制设定值，计算电机电流值，进行控制
 * @param[out]     gimbal_control_loop:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_control_loop(gimbal_control_t *control_loop)
{
  if (control_loop == NULL)
  {
    return;
  }
  // 判断 云台偏航角电机控制模式
  if (control_loop->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_RAW)
  {
    gimbal_motor_raw_angle_control(&control_loop->gimbal_yaw_motor);
  }
  else if (control_loop->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_GYRO)
  {
#if GIMBAL_YAW_CONTROL_ALGORITHM == GIMBAL_YAW_CONTROL_SMC
    gimbal_yaw_smc_angle_control(&control_loop->gimbal_yaw_motor);
#else
    gimbal_motor_absolute_angle_control(&control_loop->gimbal_yaw_motor);
#endif
  }
  else if (control_loop->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
  {
    gimbal_motor_relative_angle_control(&control_loop->gimbal_yaw_motor);
  }
  // 判断 云台俯仰角电机控制模式
  if (control_loop->gimbal_pitch_motor.gimbal_motor_mode == GIMBAL_MOTOR_RAW)
  {
    gimbal_motor_raw_angle_control(&control_loop->gimbal_pitch_motor);
  }
  else if (control_loop->gimbal_pitch_motor.gimbal_motor_mode == GIMBAL_MOTOR_GYRO)
  {
    gimbal_motor_absolute_angle_control(&control_loop->gimbal_pitch_motor);
  }
  else if (control_loop->gimbal_pitch_motor.gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
  {
    gimbal_motor_relative_angle_control(&control_loop->gimbal_pitch_motor);
  }
}

#if GIMBAL_YAW_CONTROL_ALGORITHM == GIMBAL_YAW_CONTROL_SMC
static void gimbal_yaw_smc_angle_control(gimbal_motor_t *gimbal_motor)
{
  fp32 current;

  if (gimbal_motor == NULL)
  {
    smc_controller_reset(&yaw_smc_controller);
    return;
  }

  if (toe_is_error(DBUS_TOE) || toe_is_error(YAW_GIMBAL_MOTOR_TOE))
  {
    smc_controller_reset(&yaw_smc_controller);
    gimbal_motor->motor_gyro_set = 0.0f;
    gimbal_motor->current_set = 0.0f;
    gimbal_motor->given_current = 0;
    return;
  }

  if (gimbal_motor->vision_rate_active)
  {
    current = smc_yaw_controller_tick_rate_rad(&yaw_smc_controller,
                                               gimbal_motor->absolute_angle,
                                               gimbal_motor->motor_gyro,
                                               gimbal_motor->absolute_angle_set,
                                               gimbal_motor->vision_rate_feedforward,
                                               gimbal_control_dt_s);
    gimbal_motor->motor_gyro_set = yaw_smc_controller.dref / SMC_YAW_RAD_TO_DEG;
  }
  else
  {
    current = smc_yaw_controller_tick_rad(&yaw_smc_controller,
                                          gimbal_motor->absolute_angle,
                                          gimbal_motor->motor_gyro,
                                          gimbal_motor->absolute_angle_set,
                                          gimbal_control_dt_s);
    gimbal_motor->motor_gyro_set = 0.0f;
  }
  gimbal_motor->current_set = current;
  gimbal_motor->given_current = (int16_t)current;
}
#endif

/**
 * @brief          云台控制模式:GIMBAL_MOTOR_GYRO，使用陀螺仪计算的欧拉角进行控制
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */
static void gimbal_motor_absolute_angle_control(gimbal_motor_t *gimbal_motor)
{
  if (gimbal_motor == NULL)
  {
    return;
  }
  // 角度环，速度环串级pid调试
  gimbal_motor->motor_gyro_set = gimbal_PID_calc(&gimbal_motor->gimbal_motor_absolute_angle_pid, gimbal_motor->absolute_angle, gimbal_motor->absolute_angle_set, gimbal_motor->motor_gyro);
  if (gimbal_motor->vision_rate_active)
  {
    gimbal_motor->motor_gyro_set += gimbal_motor->vision_rate_feedforward;
    abs_limit(&gimbal_motor->motor_gyro_set, gimbal_motor->gimbal_motor_absolute_angle_pid.max_out);
  }
  gimbal_motor->current_set = PID_calc(&gimbal_motor->gimbal_motor_gyro_pid, gimbal_motor->motor_gyro, gimbal_motor->motor_gyro_set);
  // 控制值赋值
  gimbal_motor->given_current = (int16_t)(gimbal_motor->current_set);
}

/**
 * @brief          云台控制模式:GIMBAL_MOTOR_ENCONDE，使用编码相对角进行控制
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */
static void gimbal_motor_relative_angle_control(gimbal_motor_t *gimbal_motor)
{
  if (gimbal_motor == NULL)
  {
    return;
  }

  // 角度环，速度环串级pid调试
  gimbal_motor->motor_gyro_set = gimbal_PID_calc(&gimbal_motor->gimbal_motor_relative_angle_pid, gimbal_motor->relative_angle, gimbal_motor->relative_angle_set, gimbal_motor->motor_gyro);
  gimbal_motor->current_set = PID_calc(&gimbal_motor->gimbal_motor_gyro_pid, gimbal_motor->motor_gyro, gimbal_motor->motor_gyro_set);

  // 控制值赋值
  gimbal_motor->given_current = (int16_t)(gimbal_motor->current_set);
}

/**
 * @brief          云台控制模式:GIMBAL_MOTOR_RAW，电流值直接发送到CAN总线.
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */
static void gimbal_motor_raw_angle_control(gimbal_motor_t *gimbal_motor)
{
  if (gimbal_motor == NULL)
  {
    return;
  }
  gimbal_motor->current_set = gimbal_motor->raw_cmd_current;
  gimbal_motor->given_current = (int16_t)(gimbal_motor->current_set);
}

#if GIMBAL_TEST_MODE
int32_t yaw_ins_int_1000, pitch_ins_int_1000;
int32_t yaw_ins_set_1000, pitch_ins_set_1000;
int32_t pitch_relative_set_1000, pitch_relative_angle_1000;
int32_t yaw_speed_int_1000, pitch_speed_int_1000;
int32_t yaw_speed_set_int_1000, pitch_speed_set_int_1000;
static void J_scope_gimbal_test(void)
{
  yaw_ins_int_1000 = (int32_t)(gimbal_control.gimbal_yaw_motor.absolute_angle * 1000);
  yaw_ins_set_1000 = (int32_t)(gimbal_control.gimbal_yaw_motor.absolute_angle_set * 1000);
  yaw_speed_int_1000 = (int32_t)(gimbal_control.gimbal_yaw_motor.motor_gyro * 1000);
  yaw_speed_set_int_1000 = (int32_t)(gimbal_control.gimbal_yaw_motor.motor_gyro_set * 1000);

  pitch_ins_int_1000 = (int32_t)(gimbal_control.gimbal_pitch_motor.absolute_angle * 1000);
  pitch_ins_set_1000 = (int32_t)(gimbal_control.gimbal_pitch_motor.absolute_angle_set * 1000);
  pitch_speed_int_1000 = (int32_t)(gimbal_control.gimbal_pitch_motor.motor_gyro * 1000);
  pitch_speed_set_int_1000 = (int32_t)(gimbal_control.gimbal_pitch_motor.motor_gyro_set * 1000);
  pitch_relative_angle_1000 = (int32_t)(gimbal_control.gimbal_pitch_motor.relative_angle * 1000);
  pitch_relative_set_1000 = (int32_t)(gimbal_control.gimbal_pitch_motor.relative_angle_set * 1000);
}

#endif

/**
 * @brief          初始化"gimbal_control"变量，包括pid初始化， 遥控器指针初始化，云台电机指针初始化，陀螺仪角度指针初始化
 * @param[out]     gimbal_init:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_PID_init(gimbal_PID_t *pid, fp32 maxout, fp32 max_iout, fp32 kp, fp32 ki, fp32 kd)
{
  if (pid == NULL)
  {
    return;
  }
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;

  pid->err = 0.0f;
  pid->get = 0.0f;

  pid->max_iout = max_iout;
  pid->max_out = maxout;
}
/**
 * @brief 云台PID计算
 *
 * @param pid pid参数
 * @param get 输入
 * @param set 输出
 * @param error_delta
 * @return fp32
 */
static fp32 gimbal_PID_calc(gimbal_PID_t *pid, fp32 get, fp32 set, fp32 error_delta)
{
    fp32 err;
    if (pid == NULL) return 0.0f;
    pid->get = get;
    pid->set = set;

    err = set - get;
    pid->err = rad_format(err);
    pid->Pout = pid->kp * pid->err;
    pid->Iout += pid->ki * pid->err;
    pid->Dout = pid->kd * error_delta;
    abs_limit(&pid->Iout, pid->max_iout);
    
    // 【修改点】 必须是减去 Dout (阻尼)
    // 你的原代码是 + pid->Dout
    pid->out = pid->Pout + pid->Iout - pid->Dout; 
    
    abs_limit(&pid->out, pid->max_out);
    return pid->out;
}

/**
 * @brief          云台PID清除，清除pid的out,iout
 * @param[out]     gimbal_pid_clear:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_PID_clear(gimbal_PID_t *gimbal_pid_clear)
{
  if (gimbal_pid_clear == NULL)
  {
    return;
  }
  gimbal_pid_clear->err = gimbal_pid_clear->set = gimbal_pid_clear->get = 0.0f;
  gimbal_pid_clear->out = gimbal_pid_clear->Pout = gimbal_pid_clear->Iout = gimbal_pid_clear->Dout = 0.0f;
}


void gimbal_yaw_telemetry_task(void const *pvParameters)
{
  gimbal_yaw_debug_t sample;
  (void)pvParameters;
  while (1)
  {
    osDelay(GIMBAL_YAW_TELEMETRY_PERIOD_MS);
    // 仅复制快照时进入短临界区；格式化和发送始终可被控制任务抢占。
    taskENTER_CRITICAL();
    sample = gimbal_yaw_debug;
    taskEXIT_CRITICAL();
    if (sample.samples == 0U) continue;
    // 保留原前四路顺序，追加误差、PID 电流、CAN 入队电流、控制周期(ms)。
    printf("%.4f,%.4f,%.4f,%.4f,%.4f,%.1f,%.1f,%lu\n",
           sample.rate, sample.rate_set, sample.angle, sample.angle_set,
           sample.angle_error, sample.pid_current, (double)sample.can_current,
           (unsigned long)sample.loop_dt_ms);
  }
}

const gimbal_control_t * get_gimbal_control(void)
{
	return &gimbal_control;
}


/**
 * @brief          键盘按键状态初始化
 * @param[out]     
 * @retval         none
 */
void Key_Bit_Content_Init(void)
{
	key_content.aiming_mode = 0;
	key_content.aiming_flag = 0;
	
	key_content.shell_cover = 0;
	key_content.shell_flag=0;
	
	key_content.color_change = 0;
	key_content.color_flag = 0;
	
	HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_2);
	__HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_2,1450);
	
}



/**
 * @brief          键盘按键相对应的内容
 * @param[out]     
 * @retval         none
 */
static void Key_Bit_Content(void)
{
    // Keep the UI enable flag aligned with the physical right switch upper position.
    key_content.aiming_mode =
        switch_is_up(gimbal_control.gimbal_rc_ctrl->rc.s[GIMBAL_AUTO_AIM_SWITCH_CHANNEL]) &&
        !switch_is_down(gimbal_control.gimbal_rc_ctrl->rc.s[GIMBAL_MODE_CHANNEL]) &&
        !toe_is_error(DBUS_TOE);

	//装弹盖开启或关闭
	if((gimbal_control.gimbal_rc_ctrl->key.v & KEY_PRESSED_OFFSET_R)  && key_content.shell_flag == 0)
	{
		key_content.shell_flag = 1;
		key_content.shell_cover = !key_content.shell_cover;
		if(key_content.shell_cover == 0)
		{
			__HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_2,1450);
		}
		else{
			__HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_2,2400);
		}
	}else if(!(gimbal_control.gimbal_rc_ctrl->key.v & KEY_PRESSED_OFFSET_R) && key_content.shell_flag == 1){
		key_content.shell_flag = 0;
	}
	
	//装甲板颜色变化
	if((gimbal_control.gimbal_rc_ctrl->key.v & KEY_PRESSED_OFFSET_G)  && key_content.color_flag == 0)
	{
		key_content.color_flag = 1;
		key_content.color_change = !key_content.color_change;
	}else if(!(gimbal_control.gimbal_rc_ctrl->key.v & KEY_PRESSED_OFFSET_G) && key_content.color_flag == 1){
		key_content.color_flag = 0;
	}

	
}


