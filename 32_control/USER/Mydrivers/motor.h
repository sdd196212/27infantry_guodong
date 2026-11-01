#ifndef MOTOR_H
#define MOTOR_H

/* 最终输出限幅：在 CAN 打包前执行，不替代 PID / 功率控制的局部限幅。
 * DJI 数值为 CAN 电流指令单位，不是安培。正负方向使用相同幅值。
 */
#define MOTOR_3508_CURRENT_LIMIT 16000
#define MOTOR_6020_CURRENT_LIMIT 25000
#define MOTOR_2006_CURRENT_LIMIT 9000

/* 达妙 MIT 发送量为 Nm，按标称系数换算电流限幅；
 * 下列系数是手册额定力矩 / 额定相电流的估算，应按驱动器 KT_Value 校准。
 * 这里只限制前馈指令；MIT 内部 PD 及位置/速度模式的总电流须由驱动器限流。
 */
#define MOTOR_DM_CURRENT_LIMIT_RATIO       0.9f

/* 原版 DM-J4340P-2EC 24 V（不是 V1.1 或 48 V 版）。
 * 使用说明书 V1.2 (2026-09-14) 第 7 页：峰值相电流 8 A，额定 9 Nm / 3 A。
 * 90% 为 7.2 A，按额定标称系数 3 Nm/A 换算为 21.6 Nm 前馈指令限幅。
 * 保留现有更小的协议 / PID 限幅；不修改驱动器 T_MAX。
 */
#define MOTOR_DM4340_MAX_CURRENT_A         8.0f
#define MOTOR_DM4340_CURRENT_LIMIT_A       (MOTOR_DM4340_MAX_CURRENT_A * MOTOR_DM_CURRENT_LIMIT_RATIO)
#define MOTOR_DM4340_TORQUE_CONSTANT_NM_A   (9.0f / 3.0f)
#define MOTOR_DM4340_TORQUE_LIMIT_NM        (MOTOR_DM4340_CURRENT_LIMIT_A * MOTOR_DM4340_TORQUE_CONSTANT_NM_A)

/* DM-J8009P-2EC 使用说明书 V1.3 (2026-09-10) 第 5 页：
 * 峰值相电流 40 A，额定 20 Nm / 20 A，峰值 40 Nm / 40 A。
 */
#define MOTOR_DM8009_MAX_CURRENT_A         40.0f
#define MOTOR_DM8009_CURRENT_LIMIT_A       (MOTOR_DM8009_MAX_CURRENT_A * MOTOR_DM_CURRENT_LIMIT_RATIO)
#define MOTOR_DM8009_TORQUE_CONSTANT_NM_A   1.0f
#define MOTOR_DM8009_TORQUE_LIMIT_NM        (MOTOR_DM8009_CURRENT_LIMIT_A * MOTOR_DM8009_TORQUE_CONSTANT_NM_A)

#endif
