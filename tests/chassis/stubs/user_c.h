#ifndef __USER_C_H
#define __USER_C_H
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "arm_math.h"
#include "chassis_task.h"
#include "chassis_behaviour.h"
#include "gimbal_behaviour.h"
#include "INS_task.h"
#include "detect_task.h"
void vTaskDelay(uint32_t ticks);
#endif
