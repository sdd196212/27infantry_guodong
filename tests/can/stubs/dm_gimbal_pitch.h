#ifndef TEST_DM_GIMBAL_PITCH_H
#define TEST_DM_GIMBAL_PITCH_H

#include <stdint.h>

/* 主机测试只验证 CAN_receive 的路由，电机行为由 test_can.c 的桩函数记录。 */
#define DM_GIMBAL_PITCH_CAN_ID 0x22U
#define DM_MOTOR_FRAME_LENGTH 8U

int dm_gimbal_pitch_feedback(const uint8_t *data, uint8_t length);

#endif
