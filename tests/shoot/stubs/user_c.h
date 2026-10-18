#ifndef SHOOT_TEST_USER_C_H
#define SHOOT_TEST_USER_C_H
#define __USER_C_H
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "main.h"
#include "rtos.h"
#include "shoot.h"
#include "chassis_task.h"
#include "detect_task.h"
#include "user_fric.h"
#define PI 3.14159265358979323846f
/* USB packet is only declared (never accessed) by shoot.c. */
typedef struct SendPacket SendPacket;
extern int shoot_flag;
void laser_on(void);
void laser_off(void);
bool_t gimbal_cmd_to_shoot_stop(void);
void usb_task(void const *);
void led_RGB_flow_task(void const *);
void INS_task(void const *);
void referee_usart_task(void const *);
void draw_UI_task(void const *);
typedef struct { unsigned bus; } CAN_HandleTypeDef;
typedef struct { uint32_t StdId,ExtId,IDE,RTR,DLC,TransmitGlobalTime; } CAN_TxHeaderTypeDef;
typedef struct { uint32_t StdId,ExtId,IDE,RTR,DLC,Timestamp,FilterMatchIndex; } CAN_RxHeaderTypeDef;
#define CAN_ID_STD 0U
#define CAN_RTR_DATA 0U
#define CAN_RX_FIFO0 0U
#define HAL_OK 0
/* 该测试只关心射击逻辑，关掉 CAN_receive.c 里的 pitch 达妙反馈分支。 */
#undef GIMBAL_PITCH_MOTOR_DM
#define GIMBAL_PITCH_MOTOR_DM 0
uint32_t HAL_GetTick(void);
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *,CAN_TxHeaderTypeDef *,uint8_t *,uint32_t *);
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *,uint32_t,CAN_RxHeaderTypeDef *,uint8_t *);
#endif
