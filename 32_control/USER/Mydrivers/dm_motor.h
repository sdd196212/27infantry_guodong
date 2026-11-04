/*
 * 达妙 DM-J4340P/DM-J8009P 电机驱动接口。
 *
 * 本驱动使用标准 CAN（11 位标准帧 ID），发送和接收帧均为 8 字节协议帧。
 * 驱动只负责协议打包、解包和 HAL 发送，不自动接管 CAN 接收中断；
 * 使用者应在自己的 CAN 接收回调中调用 dm_motor_decode_feedback()。
 */
#ifndef DM_MOTOR_H
#define DM_MOTOR_H

#include "stm32f4xx_hal.h"

/* 控制模式对应的 CAN ID 偏移量。MIT 模式使用电机原始 ID。 */
#define DM_MOTOR_MODE_MIT          0x000U
#define DM_MOTOR_MODE_POSITION     0x100U
#define DM_MOTOR_MODE_SPEED        0x200U
#define DM_MOTOR_FRAME_LENGTH      8U
#define DM_MOTOR_STATE_DISABLED    0x00U
#define DM_MOTOR_STATE_ENABLED     0x01U
#define DM_MOTOR_ERROR_CAN_TIMEOUT 0x0DU

/* 支持的达妙电机型号。两种型号默认采用手册中的 MIT 参数范围。 */
typedef enum
{
  DM_MOTOR_4340P = 0,
  DM_MOTOR_8009P = 1
} dm_motor_model_t;

/* MIT 控制和反馈解码使用的物理量范围。范围可以按机构标定值覆盖。 */
typedef struct
{
  float position_min;
  float position_max;
  float velocity_min;
  float velocity_max;
  float kp_min;
  float kp_max;
  float kd_min;
  float kd_max;
  float torque_min;
  float torque_max;
} dm_motor_limits_t;

/* 一帧反馈数据的原始字段和换算后的物理量。 */
typedef struct
{
  uint8_t id;
  uint8_t error; /* Protocol ERR field: 0=disabled, 1=enabled, others=fault. */
  uint16_t position_raw;
  uint16_t velocity_raw;
  uint16_t torque_raw;
  float position;
  float velocity;
  float torque;
  uint8_t mos_temperature;
  uint8_t rotor_temperature;
} dm_motor_feedback_t;

/* 电机实例：型号、标准 CAN ID、参数范围和最近一次反馈。 */
typedef struct
{
  dm_motor_model_t model;
  uint16_t can_id;
  dm_motor_limits_t limits;
  dm_motor_feedback_t feedback;
} dm_motor_t;

/* 初始化和参数范围配置。can_id 必须是 11 位标准 CAN ID。 */
HAL_StatusTypeDef dm_motor_init(dm_motor_t *motor, dm_motor_model_t model, uint16_t can_id);
HAL_StatusTypeDef dm_motor_set_limits(dm_motor_t *motor, const dm_motor_limits_t *limits);
HAL_StatusTypeDef dm_motor_get_limits(const dm_motor_t *motor, dm_motor_limits_t *limits);

/* 在浮点物理量和协议中的无符号定点值之间转换，超范围输入会被裁剪。 */
uint32_t dm_float_to_uint(float value, float min, float max, uint8_t bits);
float dm_uint_to_float(uint32_t value, float min, float max, uint8_t bits);

/* 电机管理命令：使能、失能和保存当前位置为零点。 */
HAL_StatusTypeDef dm_motor_enable(CAN_HandleTypeDef *hcan, const dm_motor_t *motor);
/* 0xFB clears a fault; callers decide which faults may be recovered. */
HAL_StatusTypeDef dm_motor_recover(CAN_HandleTypeDef *hcan, const dm_motor_t *motor);
HAL_StatusTypeDef dm_motor_disable(CAN_HandleTypeDef *hcan, const dm_motor_t *motor);
HAL_StatusTypeDef dm_motor_save_zero(CAN_HandleTypeDef *hcan, const dm_motor_t *motor);

/* MIT 五参数控制：位置、速度、Kp、Kd、前馈力矩。
 * 4340 / 8009 的前馈力矩另受 motor.h 的电流等效限幅约束；协议映射范围保持不变。
 * 此限制不包含电调内部 PD 产生的力矩，位置/速度模式也不带电流字段。
 */
HAL_StatusTypeDef dm_motor_mit_control(CAN_HandleTypeDef *hcan, const dm_motor_t *motor,
                                       float position, float velocity, float kp, float kd, float torque);

/* 位置-速度模式和纯速度模式控制。 */
HAL_StatusTypeDef dm_motor_position_speed_control(CAN_HandleTypeDef *hcan, const dm_motor_t *motor,
                                                  float position, float velocity);
HAL_StatusTypeDef dm_motor_speed_control(CAN_HandleTypeDef *hcan, const dm_motor_t *motor,
                                         float velocity);

/* 解码 8 字节反馈帧，并将结果写入 motor->feedback。 */
HAL_StatusTypeDef dm_motor_decode_feedback(dm_motor_t *motor, const uint8_t *data, uint8_t length);

#endif
