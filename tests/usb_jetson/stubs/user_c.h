#ifndef USB_TEST_USER_C_H
#define USB_TEST_USER_C_H
#include <stdint.h>
typedef float fp32;
typedef struct { float absolute_angle; } test_motor_t;
typedef struct { test_motor_t gimbal_yaw_motor, gimbal_pitch_motor; } gimbal_control_t;
typedef struct { uint8_t robot_id; } ext_game_robot_state_t;
uint32_t HAL_GetTick(void);
#endif
