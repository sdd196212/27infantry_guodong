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
#include "can2_debug.h"

extern CAN_HandleTypeDef hcan2;

/* 单圈编码值个数，对应 MOTOR_ECD_TO_RAD = 2π/8192。 */
#define DM_GIMBAL_PITCH_ECD_PERIOD 8192L

 dm_motor_t dm_gimbal_pitch_motor;
static motor_measure_t dm_gimbal_pitch_measure_data;
static uint8_t dm_gimbal_pitch_initialized; /* 实例参数已完成初始化 */
static volatile uint8_t dm_gimbal_pitch_enabled; /* Shared with CAN RX interrupt. */
static volatile uint8_t dm_gimbal_pitch_recover_pending;
static volatile uint8_t dm_gimbal_pitch_enable_confirmed;
static volatile uint32_t dm_gimbal_pitch_feedback_tick;
static uint32_t dm_gimbal_pitch_enable_tick;

static HAL_StatusTypeDef dm_gimbal_pitch_tx_result(HAL_StatusTypeDef status, uint8_t kind)
{
  can2_debug.tx_attempts++;
  can2_debug.last_tx_kind = kind; /* 0=MIT torque; FC/FD/FB=management. */
  can2_debug.last_tx_status = status;
  if (status == HAL_OK)
  {
    can2_debug.tx_queued++;
    if (kind == 0xFCU) can2_debug.enable_queued++;
  }
  else can2_debug.tx_failed++;
  return status;
}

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
  dm_gimbal_pitch_recover_pending = 0U;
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
  uint32_t now = HAL_GetTick();
  can2_debug.pitch_control_calls++;

  if (status != HAL_OK)
  {
    return status;
  }

  /* A CAN timeout needs FB clear before FC enable and the next MIT frame.
   * Retain the pending flag on TX failure so the next cycle retries. */
  if (dm_gimbal_pitch_recover_pending != 0U)
  {
    status = dm_gimbal_pitch_tx_result(
        dm_motor_recover(&DM_GIMBAL_PITCH_CAN, &dm_gimbal_pitch_motor), 0xFBU);
    if (status != HAL_OK) return status;
    dm_gimbal_pitch_recover_pending = 0U;
    dm_gimbal_pitch_enabled = 0U;
  }

  /* 首次出力先使能；未确认使能或反馈中断时，每 100 ms 重试。
   * HAL 入队成功不代表电机已收到命令，总线上其他节点也会 ACK。 */
  if (dm_gimbal_pitch_enabled == 0U ||
      ((dm_gimbal_pitch_enable_confirmed == 0U ||
        (uint32_t)(now - dm_gimbal_pitch_feedback_tick) >= DM_GIMBAL_PITCH_ENABLE_RETRY_MS) &&
       (uint32_t)(now - dm_gimbal_pitch_enable_tick) >= DM_GIMBAL_PITCH_ENABLE_RETRY_MS))
  {
    status = dm_gimbal_pitch_tx_result(
        dm_motor_enable(&DM_GIMBAL_PITCH_CAN, &dm_gimbal_pitch_motor), 0xFCU);
    if (status != HAL_OK)
    {
      return status;
    }
    dm_gimbal_pitch_enabled = 1U;
    dm_gimbal_pitch_enable_tick = now;
  }

  /* 纯前馈力矩：位置/速度/Kp/Kd 置零，避免 MIT 位置环与 PID 输出叠加。 */
  return dm_gimbal_pitch_tx_result(
      dm_motor_mit_control(&DM_GIMBAL_PITCH_CAN, &dm_gimbal_pitch_motor,
                          0.0f, 0.0f, 0.0f, 0.0f, torque_nm), 0U);
}

HAL_StatusTypeDef dm_gimbal_pitch_disable(void)
{
  HAL_StatusTypeDef status;

  /* 未初始化或本来就没使能时直接返回，避免每周期重复发失能帧。 */
  if (dm_gimbal_pitch_initialized == 0U || dm_gimbal_pitch_enabled == 0U)
  {
    return HAL_OK;
  }

  status = dm_gimbal_pitch_tx_result(
      dm_motor_disable(&DM_GIMBAL_PITCH_CAN, &dm_gimbal_pitch_motor), 0xFDU);
  if (status == HAL_OK)
  {
    dm_gimbal_pitch_enabled = 0U;
    dm_gimbal_pitch_enable_confirmed = 0U;
  }

  return status;
}

HAL_StatusTypeDef dm_gimbal_pitch_feedback(const uint8_t *data, uint8_t length)
{
  HAL_StatusTypeDef status;

  /* Master ID can be shared; only accept feedback belonging to this motor. */
  if (data == NULL || length != DM_MOTOR_FRAME_LENGTH ||
      (data[0] & 0x0FU) != (DM_GIMBAL_PITCH_CAN_ID & 0x0FU))
  {
    can2_debug.feedback_rejected++;
    return HAL_ERROR;
  }

  status = dm_gimbal_pitch_ensure_init();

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
  dm_gimbal_pitch_feedback_tick = HAL_GetTick();
  dm_gimbal_pitch_enable_confirmed =
      (dm_gimbal_pitch_motor.feedback.error == DM_MOTOR_STATE_ENABLED);
  can2_debug.feedback_count++;
  can2_debug.feedback_tick = dm_gimbal_pitch_feedback_tick;
  can2_debug.motor_state = dm_gimbal_pitch_motor.feedback.error;

  /* ERR=1 is normal enabled operation, not a fault. ERR=0 also requires
   * re-enabling (e.g. the motor rebooted while the controller stayed on). */
  if (dm_gimbal_pitch_motor.feedback.error != DM_MOTOR_STATE_ENABLED)
  {
    dm_gimbal_pitch_enabled = 0U;
  }
  if (dm_gimbal_pitch_motor.feedback.error == DM_MOTOR_ERROR_CAN_TIMEOUT)
  {
    dm_gimbal_pitch_recover_pending = 1U;
  }

  return HAL_OK;
}

const motor_measure_t *dm_gimbal_pitch_measure(void)
{
  return &dm_gimbal_pitch_measure_data;
}
