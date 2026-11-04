#ifndef TEST_DM_GIMBAL_PITCH_H
#define TEST_DM_GIMBAL_PITCH_H

#include <stdint.h>

/* 射击测试只用到 CAN_receive.c 的编译，达妙 pitch 反馈用桩函数承接。 */
#define DM_GIMBAL_PITCH_CAN_ID 0x09U
#define DM_GIMBAL_PITCH_MASTER_ID 0x00U
#define DM_MOTOR_FRAME_LENGTH 8U

int dm_gimbal_pitch_feedback(const uint8_t *data, uint8_t length);

#endif
