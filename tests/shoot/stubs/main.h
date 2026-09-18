#ifndef TEST_MAIN_H
#define TEST_MAIN_H
#include <stddef.h>
#include "struct_typedef.h"
#define BUTTON_TRIG_GPIO_Port 0
#define BUTTON_TRIG_Pin 0
int HAL_GPIO_ReadPin(int port, int pin);
#endif
