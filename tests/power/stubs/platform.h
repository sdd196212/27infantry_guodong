#ifndef POWER_TEST_PLATFORM_H
#define POWER_TEST_PLATFORM_H
#include <stdint.h>
#include "pid.h"
#include "CAN_receive.h"
/* 只替代底盘外围依赖；功率模块、PID 类型、CAN 测量类型均编译真实源码。 */
#define CHASSIS_TASK_H
#define DETECT_TASK_H
#define CHASSIS_MOTOR_RPM_TO_VECTOR_SEN 0.000415809748903494517209f
#define MAX_MOTOR_CAN_CURRENT 15000.0f
enum { DBUS_TOE, CHASSIS_MOTOR1_TOE, CHASSIS_MOTOR2_TOE, CHASSIS_MOTOR3_TOE, CHASSIS_MOTOR4_TOE };
typedef struct {
    const motor_measure_t *chassis_motor_measure;
    float accel, speed, speed_set;
    int16_t give_current;
} chassis_motor_t;
typedef struct {
    chassis_motor_t motor_chassis[4];
    pid_type_def motor_speed_pid[4];
} chassis_move_t;
bool_t toe_is_error(uint8_t toe);
#endif
