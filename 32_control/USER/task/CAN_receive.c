/**
 * @file CAN_receive.c
 * @author {白秉鑫}-{bbx20010518@outlook.com}
 * @brief CAN中断接收函数，接收电机数据,CAN发送函数发送电机电流控制电机.
 * @version 0.1
 * @date 2023-02-19
 *
 * @copyright Copyright (c) 2023
 *
 */
#include "CAN_receive.h"
#include "motor.h"
#include "user_c.h"
#include "supercap.h"
#include "dm_gimbal_pitch.h"
#include "can2_debug.h"
#include "gimbal_yaw_debug.h"

volatile can2_debug_t can2_debug;
volatile gimbal_yaw_debug_t gimbal_yaw_debug;

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
// 电机数据读取
#define get_motor_measure(ptr, data)                               \
  {                                                                \
    (ptr)->last_ecd = (ptr)->ecd;                                  \
    (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);           \
    (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);     \
    (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]); \
    (ptr)->temperate = (data)[6];                                  \
  }
/*
电机数据, 0:底盘电机1 3508电机,  1:底盘电机2 3508电机,2:底盘电机3 3508电机,3:底盘电机4 3508电机;
	4:摩擦轮右侧电机 3508电机; 5:摩擦轮左侧电机 3508电机; 6:拨弹电机 2006电机; 
	7:yaw云台电机 6020电机。pitch 轴改为达妙 DM-J4340P，反馈由 dm_gimbal_pitch 管理*/
static motor_measure_t motor_chassis[8];

static CAN_TxHeaderTypeDef gimbal_tx_message;
static uint8_t gimbal_can_send_data[8];
static CAN_TxHeaderTypeDef chassis_tx_message;
static CAN_TxHeaderTypeDef friction_tx_message;
static uint8_t chassis_can_send_data[8];
static uint8_t friction_can_send_data[8];

uint8_t CAN_cmd_supercap(const uint8_t data[8])
{
  CAN_TxHeaderTypeDef header = {0};
  uint8_t payload[8];
  uint32_t mailbox;
  unsigned j;
  header.StdId = SUPERCAP_TX_ID;
  header.IDE = CAN_ID_STD;
  header.RTR = CAN_RTR_DATA;
  header.DLC = 8;
  for (j = 0; j < 8; ++j) payload[j] = data[j];
  return HAL_CAN_AddTxMessage(&hcan1, &header, payload, &mailbox) == HAL_OK;
}

/**
 * @brief          hal库CAN回调函数,接收电机数据
 * @param[in]      hcan:CAN句柄指针
 * @retval         none
 */
CAN_RxHeaderTypeDef rx_header;
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{

  uint8_t rx_data[8];

  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) return;
  if (hcan == &hcan2)
  {
    unsigned j;
    can2_debug.raw_rx_count++;
    can2_debug.raw_rx_id = rx_header.StdId;
    can2_debug.raw_rx_ide = rx_header.IDE;
    can2_debug.raw_rx_dlc = rx_header.DLC;
    for (j = 0U; j < 8U; ++j)
      can2_debug.raw_rx_data[j] = j < rx_header.DLC ? rx_data[j] : 0U;
  }
  if (rx_header.StdId == SUPERCAP_RX_ID)
  {
    if (hcan == &hcan1 && rx_header.IDE == CAN_ID_STD &&
        rx_header.RTR == CAN_RTR_DATA && rx_header.DLC == 8)
      supercap_receive(rx_data, 8, HAL_GetTick());
    return;
  }

  /* DM-J4340P feedback uses Master ID, independently of the command CAN ID. */
  if (hcan == &hcan2 && rx_header.StdId == DM_GIMBAL_PITCH_MASTER_ID &&
      rx_header.IDE == CAN_ID_STD && rx_header.RTR == CAN_RTR_DATA &&
      rx_header.DLC == DM_MOTOR_FRAME_LENGTH)
  {
    unsigned j;
    can2_debug.master_rx_count++;
    for (j = 0U; j < 8U; ++j) can2_debug.master_rx_data[j] = rx_data[j];
    if (dm_gimbal_pitch_feedback(rx_data, DM_MOTOR_FRAME_LENGTH) == HAL_OK)
      detect_hook(PITCH_GIMBAL_MOTOR_TOE);
    return;
  }
	
	static uint8_t i = 0;
	
  switch (rx_header.StdId)
  {
  case CAN_3508_M1_ID:
  case CAN_3508_M2_ID:
  case CAN_3508_M3_ID:
  case CAN_3508_M4_ID:
  case CAN_Friction_3508_Left:
  case CAN_Friction_3508_Right:
  case CAN_TRIGGER_MOTOR_ID:
  {
    
    // get motor id
    i = rx_header.StdId - CAN_3508_M1_ID;
    get_motor_measure(&motor_chassis[i], rx_data);
    detect_hook(CHASSIS_MOTOR1_TOE + i);
    break;
  }
	case CAN_YAW_MOTOR_ID:
	{
		get_motor_measure(&motor_chassis[7], rx_data);
		detect_hook(YAW_GIMBAL_MOTOR_TOE);
		break;
	}
	

  default:
  {
    break;
  }
  }
}

static int16_t motor_limit_current(int16_t current, int16_t limit)
{
  if (current > limit) return limit;
  if (current < -limit) return (int16_t)-limit;
  return current;
}

/**
 * @brief          在CAN1发送yaw 6020控制电流，控制帧ID为0x2FF
 * @param[in]      yaw: (0x209) 6020电机控制电流, 范围 [-25000,25000]
 *                  pitch 轴已改成达妙 DM-J4340P，0x2FF 不再包含 pitch 电流槽
 * @retval         none
 */
void CAN_cmd_gimbal(int16_t yaw)
{
  uint32_t send_mail_box;
  yaw = motor_limit_current(yaw, MOTOR_6020_CURRENT_LIMIT);
  gimbal_tx_message.StdId = CAN_GIMBAL_ALL_ID;
  gimbal_tx_message.IDE = CAN_ID_STD;
  gimbal_tx_message.RTR = CAN_RTR_DATA;
  gimbal_tx_message.DLC = 0x06;

  // CAN1: yaw (0x209) 占用 0x2FF 帧的第一个电流槽
  gimbal_can_send_data[0] = (yaw >> 8);
  gimbal_can_send_data[1] = yaw;
  gimbal_can_send_data[2] = 0;
  gimbal_can_send_data[3] = 0;
  gimbal_can_send_data[4] = 0;
  gimbal_can_send_data[5] = 0;
  gimbal_can_send_data[6] = 0;
  gimbal_can_send_data[7] = 0;
  gimbal_yaw_debug.can_current = yaw;
  gimbal_yaw_debug.can_tx_tick_ms = HAL_GetTick();
  gimbal_yaw_debug.can_tx_status = (uint32_t)HAL_CAN_AddTxMessage(
      &YAW_CAN, &gimbal_tx_message, gimbal_can_send_data, &send_mail_box);
  if (gimbal_yaw_debug.can_tx_status != HAL_OK) gimbal_yaw_debug.can_tx_failures++;
}

/**
 * @brief          发送ID为0x700的CAN包,它会设置3508电机进入快速设置ID
 * @param[in]      none
 * @retval         none
 */
void CAN_cmd_chassis_reset_ID(void)
{
  uint32_t send_mail_box;
  chassis_tx_message.StdId = 0x700;
  chassis_tx_message.IDE = CAN_ID_STD;
  chassis_tx_message.RTR = CAN_RTR_DATA;
  chassis_tx_message.DLC = 0x08;
  chassis_can_send_data[0] = 0;
  chassis_can_send_data[1] = 0;
  chassis_can_send_data[2] = 0;
  chassis_can_send_data[3] = 0;
  chassis_can_send_data[4] = 0;
  chassis_can_send_data[5] = 0;
  chassis_can_send_data[6] = 0;
  chassis_can_send_data[7] = 0;

  HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
}

/**
 * @brief          发送电机控制电流(0x201,0x202,0x203,0x204)
 * @param[in]      motor1: (0x201) 3508电机控制电流, 范围 [-16000,16000]
 * @param[in]      motor2: (0x202) 3508电机控制电流, 范围 [-16000,16000]
 * @param[in]      motor3: (0x203) 3508电机控制电流, 范围 [-16000,16000]
 * @param[in]      motor4: (0x204) 3508电机控制电流, 范围 [-16000,16000]
 * @retval         none
 */
void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
  uint32_t send_mail_box;
  motor1 = motor_limit_current(motor1, MOTOR_3508_CURRENT_LIMIT);
  motor2 = motor_limit_current(motor2, MOTOR_3508_CURRENT_LIMIT);
  motor3 = motor_limit_current(motor3, MOTOR_3508_CURRENT_LIMIT);
  motor4 = motor_limit_current(motor4, MOTOR_3508_CURRENT_LIMIT);
  chassis_tx_message.StdId = CAN_CHASSIS_ALL_ID;
  chassis_tx_message.IDE = CAN_ID_STD;
  chassis_tx_message.RTR = CAN_RTR_DATA;
  chassis_tx_message.DLC = 0x08;
  chassis_can_send_data[0] = motor1 >> 8;
  chassis_can_send_data[1] = motor1;
  chassis_can_send_data[2] = motor2 >> 8;
  chassis_can_send_data[3] = motor2;
  chassis_can_send_data[4] = motor3 >> 8;
  chassis_can_send_data[5] = motor3;
  chassis_can_send_data[6] = motor4 >> 8;
  chassis_can_send_data[7] = motor4;

  HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
}

/**
 * @brief          发送电机控制电流(0x205,0x206,0x207,0x208)
 * @param[in]      friction_left: (0x205) 3508电机控制电流, 范围 [-16000,16000]
 * @param[in]      friction_right: (0x206) 3508电机控制电流, 范围 [-16000,16000]
 * @param[in]      shoot: (0x207) 2006电机控制电流, 范围 [-9000,9000]
 * @param[in]      rev: (0x208) 保留，电机控制电流
 * @retval         none
 */
void CAN_cmd_Friction(int16_t left,int16_t right,int16_t shoot,int16_t rev)
{
	uint32_t send_mail_box;
  left = motor_limit_current(left, MOTOR_3508_CURRENT_LIMIT);
  right = motor_limit_current(right, MOTOR_3508_CURRENT_LIMIT);
  shoot = motor_limit_current(shoot, MOTOR_2006_CURRENT_LIMIT);
  friction_tx_message.StdId = CAN_Friction_ALL_ID;
  friction_tx_message.IDE = CAN_ID_STD;
  friction_tx_message.RTR = CAN_RTR_DATA;
  friction_tx_message.DLC = 0x08;
  friction_can_send_data[0] = left >> 8;
  friction_can_send_data[1] = left;
  friction_can_send_data[2] = right >> 8;
  friction_can_send_data[3] = right;
  friction_can_send_data[4] = shoot >> 8;
  friction_can_send_data[5] = shoot;
  friction_can_send_data[6] = rev >> 8;
  friction_can_send_data[7] = rev;
	
	HAL_CAN_AddTxMessage(&FRICTION_CAN, &friction_tx_message, friction_can_send_data, &send_mail_box);
}



/**
 * @brief          返回yaw 6020电机数据指针
 * @param[in]      none
 * @retval         电机数据指针
 */
const motor_measure_t *get_yaw_gimbal_motor_measure_point(void)
{
  return &motor_chassis[7];
}

/**
 * @brief          返回拨弹电机 2006电机数据指针
 * @param[in]      none
 * @retval         电机数据指针
 */
const motor_measure_t *get_trigger_motor_measure_point(void)
{
  return &motor_chassis[6];
}

/**
 * @brief          返回底盘电机 3508电机数据指针
 * @param[in]      i: 电机编号,范围[0,3]
 * @retval         电机数据指针
 */
const motor_measure_t *get_chassis_motor_measure_point(uint8_t i)
{
  return &motor_chassis[(i & 0x03)];
}

/**
 * @brief          返回摩擦轮左侧电机 3508电机数据指针
 * @param[in]      none
 * @retval         电机数据指针
 */
const motor_measure_t *get_friction_left_motor_measure_point(void)
{
	return &motor_chassis[5];
}

/**
 * @brief          返回摩擦轮右侧电机 3508电机数据指针
 * @param[in]      none
 * @retval         电机数据指针
 */
const motor_measure_t *get_friction_rigth_motor_measure_point(void)
{
	return &motor_chassis[4];
}

