#ifndef TEST_USER_C_H
#define TEST_USER_C_H
#include "CAN_receive.h"
typedef struct { unsigned bus; } CAN_HandleTypeDef;
typedef struct {
  uint32_t StdId, ExtId, IDE, RTR, DLC, TransmitGlobalTime;
} CAN_TxHeaderTypeDef;
typedef struct {
  uint32_t StdId, ExtId, IDE, RTR, DLC, Timestamp, FilterMatchIndex;
} CAN_RxHeaderTypeDef;
#define CAN_ID_STD 0U
#define CAN_RTR_DATA 0U
#define CAN_RX_FIFO0 0U
#define HAL_OK 0
/* 打开 pitch 达妙电机分支，验证 CAN2/0x22 反馈路由。 */
#define GIMBAL_PITCH_MOTOR_DM 1
uint32_t HAL_GetTick(void);
#define CHASSIS_MOTOR1_TOE 1U
#define YAW_GIMBAL_MOTOR_TOE 8U
#define PITCH_GIMBAL_MOTOR_TOE 9U
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *, CAN_TxHeaderTypeDef *, uint8_t *, uint32_t *);
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *, uint32_t, CAN_RxHeaderTypeDef *, uint8_t *);
void detect_hook(uint8_t);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *);
#endif
