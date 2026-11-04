/*
 * 云台 pitch 轴达妙 DM-J4340P 电机集成接口。
 *
 * pitch 轴已完全由 DM-J4340P 驱动：闭环控制、校准和无力模式都通过 MIT 模式的前馈力矩
 * （位置/速度/Kp/Kd 均为 0）下发，不再有 6020 电流通道。
 * 本模块只负责该电机的实例管理、使能/失能、MIT 力矩发送和反馈换算，
 * 不接管 CAN 接收中断，反馈由 CAN_receive.c 调用 dm_gimbal_pitch_feedback()。
 */
#ifndef DM_GIMBAL_PITCH_H
#define DM_GIMBAL_PITCH_H

#include "dm_motor.h"
#include "CAN_receive.h"

/* pitch 达妙电机型号与所在总线：接在原 pitch 所在的 CAN2 上。 */
#define DM_GIMBAL_PITCH_MODEL       DM_MOTOR_4340P
#define DM_GIMBAL_PITCH_CAN         PITCH_CAN
/* CAN ID controls TX; Master ID independently selects the feedback frame ID. */
#define DM_GIMBAL_PITCH_CAN_ID      0x09U
#define DM_GIMBAL_PITCH_MASTER_ID   0x00U
#define DM_GIMBAL_PITCH_ENABLE_RETRY_MS 100U

/* 初始化电机实例。只做参数初始化，不发送任何 CAN 帧，可重复调用。 */
HAL_StatusTypeDef dm_gimbal_pitch_init(void);

/*
 * 输出前馈力矩：首次调用先发送使能命令，随后按控制周期持续发送 MIT 力矩帧。
 * 未收到使能反馈或反馈中断 100 ms 时重发使能；正常持续反馈时不重复使能。
 * torque_nm 为输出端力矩，单位 Nm，符号决定转动方向；驱动打包前执行 motor.h 的总限幅。
 */
HAL_StatusTypeDef dm_gimbal_pitch_set_torque(float torque_nm);

/* 失能电机。只有当前处于使能状态时才发送一次失能命令，可每周期调用。 */
HAL_StatusTypeDef dm_gimbal_pitch_disable(void);

/* 解析 8 字节 MIT 反馈帧，刷新 ecd/转速等数据；非法帧返回 HAL_ERROR。 */
HAL_StatusTypeDef dm_gimbal_pitch_feedback(const uint8_t *data, uint8_t length);

/* 返回与 motor_measure_t 兼容的 pitch 反馈数据指针，供云台任务使用。 */
const motor_measure_t *dm_gimbal_pitch_measure(void);

#endif
