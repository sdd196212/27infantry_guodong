#include "dm_motor.h"
#include "motor.h"

#include <string.h>

/*
 * 达妙手册默认参数范围：
 * 位置 ±12.5 rad，速度 ±30 rad/s，Kp 0~500，Kd 0~5，力矩 ±10 Nm。
 * 4340P 和 8009P 的协议字段宽度相同；如果机构使用不同标定范围，
 * 可在初始化后通过 dm_motor_set_limits() 覆盖对应实例的范围。
 */
static const dm_motor_limits_t dm_default_limits[] = {
  {
    -12.5f, 12.5f,
    -30.0f, 30.0f,
    0.0f, 500.0f,
    0.0f, 5.0f,
    -10.0f, 10.0f
  },
  {
    -12.5f, 12.5f,
    -30.0f, 30.0f,
    0.0f, 500.0f,
    0.0f, 5.0f,
    -10.0f, 10.0f
  }
};

static float dm_clamp(float value, float min, float max)
{
  /* 协议编码前先裁剪，避免浮点输入超出可表示范围。 */
  if (value < min) return min;
  if (value > max) return max;
  return value;
}

static uint32_t dm_max_value(uint8_t bits)
{
  /* 当前协议最多使用 16 位无符号字段。 */
  if (bits == 0U || bits > 16U) return 0U;
  return (1UL << bits) - 1UL;
}

uint32_t dm_float_to_uint(float value, float min, float max, uint8_t bits)
{
  uint32_t max_value = dm_max_value(bits);
  float span;

  if (max_value == 0U || !(min < max)) return 0U;
  value = dm_clamp(value, min, max);
  span = max - min;
  /* 将物理量线性映射到 [0, 2^bits-1]。 */
  return (uint32_t)((value - min) * (float)max_value / span);
}

float dm_uint_to_float(uint32_t value, float min, float max, uint8_t bits)
{
  uint32_t max_value = dm_max_value(bits);

  if (max_value == 0U || !(min < max)) return min;
  if (value > max_value) value = max_value;
  /* 将协议中的无符号定点值还原为物理量。 */
  return (float)value * (max - min) / (float)max_value + min;
}

static int dm_limits_valid(const dm_motor_limits_t *limits)
{
  /* 每个参数必须提供有效的最小值和最大值。 */
  return limits != NULL &&
         limits->position_min < limits->position_max &&
         limits->velocity_min < limits->velocity_max &&
         limits->kp_min < limits->kp_max &&
         limits->kd_min < limits->kd_max &&
         limits->torque_min < limits->torque_max;
}

HAL_StatusTypeDef dm_motor_init(dm_motor_t *motor, dm_motor_model_t model, uint16_t can_id)
{
  /* 标准 CAN ID 只有 11 位，型号枚举也必须落在支持范围内。 */
  if (motor == NULL || (int)model < (int)DM_MOTOR_4340P ||
      (int)model > (int)DM_MOTOR_8009P || can_id > 0x7FFU) return HAL_ERROR;
  memset(motor, 0, sizeof(*motor));
  motor->model = model;
  motor->can_id = can_id;
  motor->limits = dm_default_limits[model];
  return HAL_OK;
}

HAL_StatusTypeDef dm_motor_set_limits(dm_motor_t *motor, const dm_motor_limits_t *limits)
{
  if (motor == NULL || !dm_limits_valid(limits)) return HAL_ERROR;
  motor->limits = *limits;
  return HAL_OK;
}

HAL_StatusTypeDef dm_motor_get_limits(const dm_motor_t *motor, dm_motor_limits_t *limits)
{
  if (motor == NULL || limits == NULL) return HAL_ERROR;
  *limits = motor->limits;
  return HAL_OK;
}

static HAL_StatusTypeDef dm_send(CAN_HandleTypeDef *hcan, uint16_t id,
                                 const uint8_t *data, uint8_t length)
{
  CAN_TxHeaderTypeDef header;
  uint32_t mailbox = 0U;

  /* 位置-速度模式允许 8 字节，纯速度模式使用前 4 字节。 */
  if (hcan == NULL || data == NULL || (length != 4U && length != 8U) || id > 0x7FFU)
    return HAL_ERROR;

  memset(&header, 0, sizeof(header));
  header.StdId = id;
  header.IDE = CAN_ID_STD;
  header.RTR = CAN_RTR_DATA;
  header.DLC = length;
  return HAL_CAN_AddTxMessage(hcan, &header, (uint8_t *)data, &mailbox);
}

static HAL_StatusTypeDef dm_mode_id(const dm_motor_t *motor, uint16_t mode, uint16_t *id)
{
  /* 位置和速度模式分别在电机 ID 上增加 0x100/0x200。 */
  if (motor == NULL || id == NULL || motor->can_id > (uint16_t)(0x7FFU - mode)) return HAL_ERROR;
  *id = (uint16_t)(motor->can_id + mode);
  return HAL_OK;
}

static HAL_StatusTypeDef dm_command(CAN_HandleTypeDef *hcan, const dm_motor_t *motor, uint8_t command)
{
  uint8_t data[DM_MOTOR_FRAME_LENGTH];
  uint16_t id;
  uint8_t i;

  /* 管理命令帧的前 7 字节为 0xFF，最后 1 字节为命令码。 */
  if (dm_mode_id(motor, DM_MOTOR_MODE_MIT, &id) != HAL_OK) return HAL_ERROR;
  for (i = 0U; i < DM_MOTOR_FRAME_LENGTH; ++i) data[i] = 0xFFU;
  data[7] = command;
  return dm_send(hcan, id, data, DM_MOTOR_FRAME_LENGTH);
}

HAL_StatusTypeDef dm_motor_enable(CAN_HandleTypeDef *hcan, const dm_motor_t *motor)
{
  /* 0xFC：使能电机。 */
  return dm_command(hcan, motor, 0xFCU);
}

HAL_StatusTypeDef dm_motor_recover(CAN_HandleTypeDef *hcan, const dm_motor_t *motor)
{
  return dm_command(hcan, motor, 0xFBU);
}

HAL_StatusTypeDef dm_motor_disable(CAN_HandleTypeDef *hcan, const dm_motor_t *motor)
{
  /* 0xFD：失能电机。 */
  return dm_command(hcan, motor, 0xFDU);
}

HAL_StatusTypeDef dm_motor_save_zero(CAN_HandleTypeDef *hcan, const dm_motor_t *motor)
{
  /* 0xFE：保存当前位置为零点。 */
  return dm_command(hcan, motor, 0xFEU);
}

HAL_StatusTypeDef dm_motor_mit_control(CAN_HandleTypeDef *hcan, const dm_motor_t *motor,
                                       float position, float velocity, float kp, float kd, float torque)
{
  uint8_t data[DM_MOTOR_FRAME_LENGTH];
  uint16_t id;
  uint32_t position_raw;
  uint32_t velocity_raw;
  uint32_t kp_raw;
  uint32_t kd_raw;
  uint32_t torque_raw;

  /* MIT 帧字段布局：位置 16 位、速度 12 位、Kp 12 位、Kd 12 位、力矩 12 位。 */
  if (motor == NULL || dm_mode_id(motor, DM_MOTOR_MODE_MIT, &id) != HAL_OK) return HAL_ERROR;
  position_raw = dm_float_to_uint(position, motor->limits.position_min, motor->limits.position_max, 16U);
  velocity_raw = dm_float_to_uint(velocity, motor->limits.velocity_min, motor->limits.velocity_max, 12U);
  kp_raw = dm_float_to_uint(kp, motor->limits.kp_min, motor->limits.kp_max, 12U);
  kd_raw = dm_float_to_uint(kd, motor->limits.kd_min, motor->limits.kd_max, 12U);
  {
    float limit;
    switch (motor->model)
    {
      case DM_MOTOR_4340P: limit = MOTOR_DM4340_TORQUE_LIMIT_NM; break;
      case DM_MOTOR_8009P: limit = MOTOR_DM8009_TORQUE_LIMIT_NM; break;
      default: return HAL_ERROR;
    }
    /* 输出限幅独立于 MIT 映射范围；不能缩放 T_MAX，否则接收端会解码成错误力矩。 */
    if (!(limit > 0.0f) || motor->limits.torque_min > limit ||
        motor->limits.torque_max < -limit || torque != torque) return HAL_ERROR;
    torque = dm_clamp(torque, -limit, limit);
    torque_raw = dm_float_to_uint(torque, motor->limits.torque_min, motor->limits.torque_max, 12U);
    /* 12 位量化向零侧收紧边界，避免负向截断使发送值越过电流上限。 */
    if (dm_uint_to_float(torque_raw, motor->limits.torque_min, motor->limits.torque_max, 12U) < -limit)
      ++torque_raw;
    if (dm_uint_to_float(torque_raw, motor->limits.torque_min, motor->limits.torque_max, 12U) > limit)
      --torque_raw;
  }

  data[0] = (uint8_t)(position_raw >> 8);
  data[1] = (uint8_t)position_raw;
  data[2] = (uint8_t)(velocity_raw >> 4);
  data[3] = (uint8_t)(((velocity_raw & 0x0FU) << 4) | (kp_raw >> 8));
  data[4] = (uint8_t)kp_raw;
  data[5] = (uint8_t)(kd_raw >> 4);
  data[6] = (uint8_t)(((kd_raw & 0x0FU) << 4) | (torque_raw >> 8));
  data[7] = (uint8_t)torque_raw;
  return dm_send(hcan, id, data, DM_MOTOR_FRAME_LENGTH);
}

static void dm_pack_float_le(uint8_t *data, float value)
{
  /* 达妙位置/速度模式按小端格式直接传输 IEEE-754 单精度浮点数。 */
  memcpy(data, &value, sizeof(value));
}

HAL_StatusTypeDef dm_motor_position_speed_control(CAN_HandleTypeDef *hcan, const dm_motor_t *motor,
                                                  float position, float velocity)
{
  uint8_t data[DM_MOTOR_FRAME_LENGTH];
  uint16_t id;

  /* 位置-速度模式的 8 字节数据为 position[0..3]、velocity[4..7]。 */
  if (motor == NULL || dm_mode_id(motor, DM_MOTOR_MODE_POSITION, &id) != HAL_OK) return HAL_ERROR;
  position = dm_clamp(position, motor->limits.position_min, motor->limits.position_max);
  velocity = dm_clamp(velocity, motor->limits.velocity_min, motor->limits.velocity_max);
  dm_pack_float_le(&data[0], position);
  dm_pack_float_le(&data[4], velocity);
  return dm_send(hcan, id, data, DM_MOTOR_FRAME_LENGTH);
}

HAL_StatusTypeDef dm_motor_speed_control(CAN_HandleTypeDef *hcan, const dm_motor_t *motor,
                                         float velocity)
{
  uint8_t data[DM_MOTOR_FRAME_LENGTH] = {0U};
  uint16_t id;

  /* 纯速度模式只发送 4 字节速度数据，CAN DLC 设置为 4。 */
  if (motor == NULL || dm_mode_id(motor, DM_MOTOR_MODE_SPEED, &id) != HAL_OK) return HAL_ERROR;
  velocity = dm_clamp(velocity, motor->limits.velocity_min, motor->limits.velocity_max);
  dm_pack_float_le(data, velocity);
  return dm_send(hcan, id, data, 4U);
}

HAL_StatusTypeDef dm_motor_decode_feedback(dm_motor_t *motor, const uint8_t *data, uint8_t length)
{
  uint16_t position_raw;
  uint16_t velocity_raw;
  uint16_t torque_raw;

  /* 反馈帧固定为 8 字节：字节 0 为错误码和电机 ID，字节 1~5 为三组定点量，
   * 字节 6/7 分别为 MOS 温度和转子温度。 */
  if (motor == NULL || data == NULL || length != DM_MOTOR_FRAME_LENGTH) return HAL_ERROR;
  position_raw = (uint16_t)(((uint16_t)data[1] << 8) | data[2]);
  velocity_raw = (uint16_t)(((uint16_t)data[3] << 4) | (data[4] >> 4));
  torque_raw = (uint16_t)((((uint16_t)data[4] & 0x0FU) << 8) | data[5]);
  motor->feedback.id = (uint8_t)(data[0] & 0x0FU);
  motor->feedback.error = (uint8_t)(data[0] >> 4);
  motor->feedback.position_raw = position_raw;
  motor->feedback.velocity_raw = velocity_raw;
  motor->feedback.torque_raw = torque_raw;
  motor->feedback.position = dm_uint_to_float(position_raw, motor->limits.position_min, motor->limits.position_max, 16U);
  motor->feedback.velocity = dm_uint_to_float(velocity_raw, motor->limits.velocity_min, motor->limits.velocity_max, 12U);
  motor->feedback.torque = dm_uint_to_float(torque_raw, motor->limits.torque_min, motor->limits.torque_max, 12U);
  motor->feedback.mos_temperature = data[6];
  motor->feedback.rotor_temperature = data[7];
  return HAL_OK;
}
