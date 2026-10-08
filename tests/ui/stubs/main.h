#ifndef UI_TEST_MAIN_H
#define UI_TEST_MAIN_H
#include <stdint.h>
#include "struct_typedef.h"
typedef struct { int unused; } UART_HandleTypeDef;
#define HAL_OK 0
#define HAL_BUSY 2
uint32_t HAL_GetTick(void);
int HAL_UART_Transmit(UART_HandleTypeDef *, uint8_t *, uint16_t, uint32_t);
#endif
