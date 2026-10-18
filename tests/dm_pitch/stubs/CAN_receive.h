#ifndef TEST_CAN_RECEIVE_H
#define TEST_CAN_RECEIVE_H

#include "stm32f4xx_hal.h"

/* 与 32_control/USER/task/CAN_receive.h 一致：pitch 达妙电机所在总线。 */
extern CAN_HandleTypeDef hcan2;
#define PITCH_CAN hcan2

/* 与 32_control/USER/task/CAN_receive.h 中的电机反馈结构体保持一致。 */
typedef struct
{
  uint16_t ecd;
  int16_t speed_rpm;
  int16_t given_current;
  uint8_t temperate;
  int16_t last_ecd;
} motor_measure_t;

#endif
