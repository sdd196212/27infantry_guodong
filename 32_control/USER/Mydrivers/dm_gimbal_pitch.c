/**
 * @file dm_gimbal_pitch.c
 * @brief 云台 pitch 轴达妙 DM-J4340P 电机集成。
 *
 * pitch 轴的控制、校准和无力模式都使用 MIT 模式纯前馈力矩：位置、速度、Kp、Kd
 * 全部为 0，只有力矩字段生效。闭环 PID 在 gimbal_task 中算出力矩后通过本模块下发；
 * 校准阶段由云台校准状态机通过陀螺仪判断堵转并记录角度/编码值。
 */
#include "dm_gimbal_pitch.h"

#include "gimbal_task.h" /* MOTOR_ECD_TO_RAD：保证 ecd 语义与原 6020 一致 */

extern CAN_HandleTypeDef hcan2;

/* 单圈编码值个数，对应 MOTOR_ECD_TO_RAD = 2π/8192。 */
#define DM_GIMBAL_PITCH_ECD_PERIOD 8192L

static dm_motor_t dm_gimbal_pitch_motor;
static motor_measure_t dm_gimbal_pitch_measure_data;
static uint8_t dm_gimbal_pitch_initialized; /* 实例参数已完成初始化 */
static uint8_t dm_gimbal_pitch_enabled;     /* 已发送使能命令且尚未失能 */

/**
 * @brief          确保电机实例已初始化，只执行一次。
 * @retval         HAL_OK 表示实例可用
 */
static HAL_StatusTypeDef dm_gimbal_pitch_ensure_init(void)
{
  HAL_StatusTypeDef status;

  if (dm_gimbal_pitch_initialized != 0U)
  {
    return HAL_OK;
  }

  status = dm_motor_init(&dm_gimbal_pitch_motor, DM_GIMBAL_PITCH_MODEL, DM_GIMBAL_PITCH_CAN_ID);
  if (status != HAL_OK)
  {
    return status;
  }

  dm_gimbal_pitch_measure_data.ecd = 0U;
  dm_gimbal_pitch_measure_data.last_ecd = 0U;
  dm_gimbal_pitch_measure_data.speed_rpm = 0;
  dm_gimbal_pitch_measure_data.given_current = 0;
  dm_gimbal_pitch_measure_data.temperate = 0U;
  dm_gimbal_pitch_enabled = 0U;
  dm_gimbal_pitch_initialized = 1U;

  return HAL_OK;
}

/**
 * @brief          把达妙输出端弧度换算成单圈编码值。
 * @param[in]      position_rad: 达妙反馈位置，单位 rad
 * @retval         0~8191 的编码值
 */
static uint16_t dm_gimbal_pitch_position_to_ecd(float position_rad)
{
  int32_t ecd;

  /* 非法浮点（NaN/Inf）时保持上一次编码值，避免把垃圾写进校准数据。 */
  if (!(position_rad > -1.0e6f && position_rad < 1.0e6f))
  {
    return dm_gimbal_pitch_measure_data.ecd;
  }

  ecd = (int32_t)(position_rad / MOTOR_ECD_TO_RAD);
  ecd %= DM_GIMBAL_PITCH_ECD_PERIOD;
  if (ecd < 0)
  {
    ecd += DM_GIMBAL_PITCH_ECD_PERIOD;
  }

  return (uint16_t)ecd;
}

HAL_StatusTypeDef dm_gimbal_pitch_init(void)
{
  return dm_gimbal_pitch_ensure_init();
}

HAL_StatusTypeDef dm_gimbal_pitch_set_torque(float torque_nm)
{
  HAL_StatusTypeDef status = dm_gimbal_pitch_ensure_init();

  if (status != HAL_OK)
  {
    return status;
  }

  /* 达妙电机上电默认失能，第一次出力前先使能一次。 */
  if (dm_gimbal_pitch_enabled == 0U)
  {
    status = dm_motor_enable(&DM_GIMBAL_PITCH_CAN, &dm_gimbal_pitch_motor);
    if (status != HAL_OK)
    {
      return status;
    }
    dm_gimbal_pitch_enabled = 1U;
  }

  /* 纯前馈力矩：位置/速度/Kp/Kd 置零，避免 MIT 位置环与 PID 输出叠加。 */
  return dm_motor_mit_control(&DM_GIMBAL_PITCH_CAN, &dm_gimbal_pitch_motor,
                              0.0f, 0.0f, 0.0f, 0.0f, torque_nm);
}

HAL_StatusTypeDef dm_gimbal_pitch_disable(void)
{
  HAL_StatusTypeDef status;

  /* 未初始化或本来就没使能时直接返回，避免每周期重复发失能帧。 */
  if (dm_gimbal_pitch_initialized == 0U || dm_gimbal_pitch_enabled == 0U)
  {
    return HAL_OK;
  }

  status = dm_motor_disable(&DM_GIMBAL_PITCH_CAN, &dm_gimbal_pitch_motor);
  if (status == HAL_OK)
  {
    dm_gimbal_pitch_enabled = 0U;
  }

  return status;
}

HAL_StatusTypeDef dm_gimbal_pitch_feedback(const uint8_t *data, uint8_t length)
{
  HAL_StatusTypeDef status = dm_gimbal_pitch_ensure_init();

  if (status != HAL_OK)
  {
    return status;
  }

  status = dm_motor_decode_feedback(&dm_gimbal_pitch_motor, data, length);
  if (status != HAL_OK)
  {
    return status;
  }

  /* 达妙反馈是输出端弧度，按 2π/8192 换成编码值，沿用原 6020 的 ecd 语义。 */
  dm_gimbal_pitch_measure_data.last_ecd = dm_gimbal_pitch_measure_data.ecd;
  dm_gimbal_pitch_measure_data.ecd =
      dm_gimbal_pitch_position_to_ecd(dm_gimbal_pitch_motor.feedback.position);
  dm_gimbal_pitch_measure_data.speed_rpm =
      (int16_t)(dm_gimbal_pitch_motor.feedback.velocity * 60.0f / 6.28318530718f);
  /* 达妙 MIT 反馈只有力矩，没有 6020 那种电流采样，这里保持 0。 */
  dm_gimbal_pitch_measure_data.given_current = 0;
  dm_gimbal_pitch_measure_data.temperate = dm_gimbal_pitch_motor.feedback.mos_temperature;

  /* 电机自报错误（例如 0x0D CAN 超时）后必须重新使能才能继续输出力矩。 */
  if (dm_gimbal_pitch_motor.feedback.error != 0U)
  {
    dm_gimbal_pitch_enabled = 0U;
  }

  return HAL_OK;
}

const motor_measure_t *dm_gimbal_pitch_measure(void)
{
  return &dm_gimbal_pitch_measure_data;
}
