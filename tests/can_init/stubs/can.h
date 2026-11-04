#ifndef TEST_CAN_INIT_H
#define TEST_CAN_INIT_H
#include <stdint.h>
typedef struct { uint32_t ESR, TSR; } CAN_TypeDef;
typedef struct { CAN_TypeDef *Instance; uint32_t ErrorCode; } CAN_HandleTypeDef;
typedef int HAL_StatusTypeDef;
typedef struct {
  uint32_t FilterIdHigh, FilterIdLow, FilterMaskIdHigh, FilterMaskIdLow;
  uint32_t FilterFIFOAssignment, FilterBank, FilterMode, FilterScale;
  uint32_t FilterActivation, SlaveStartFilterBank;
} CAN_FilterTypeDef;
#define HAL_OK 0
#define ENABLE 1
#define CAN_FILTERMODE_IDMASK 0
#define CAN_FILTERSCALE_32BIT 1
#define CAN_RX_FIFO0 0
#define CAN_IT_RX_FIFO0_MSG_PENDING 2
extern CAN_HandleTypeDef hcan1, hcan2;
int HAL_CAN_ConfigFilter(CAN_HandleTypeDef *, CAN_FilterTypeDef *);
int HAL_CAN_Start(CAN_HandleTypeDef *);
int HAL_CAN_ActivateNotification(CAN_HandleTypeDef *, uint32_t);
uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *);
uint32_t HAL_GetTick(void);
#endif
