#ifndef TEST_STM32F4XX_HAL_H
#define TEST_STM32F4XX_HAL_H

#include <stdint.h>

typedef enum {
  HAL_OK = 0U,
  HAL_ERROR = 1U
} HAL_StatusTypeDef;

typedef struct {
  uint32_t bus;
} CAN_HandleTypeDef;

typedef struct {
  uint32_t StdId;
  uint32_t ExtId;
  uint32_t IDE;
  uint32_t RTR;
  uint32_t DLC;
  uint32_t TransmitGlobalTime;
} CAN_TxHeaderTypeDef;

#define CAN_ID_STD 0U
#define CAN_RTR_DATA 0U
uint32_t HAL_GetTick(void);

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan,
                                       CAN_TxHeaderTypeDef *header,
                                       uint8_t *data,
                                       uint32_t *mailbox);

#endif
