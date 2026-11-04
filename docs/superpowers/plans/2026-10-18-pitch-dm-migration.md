# pitch 轴整体迁移到达妙 DM-J4340P

> 2026-11-04 更新：当前命令 ID 为 0x09、反馈 Master ID 为 0x00，并已修正使能状态判断及超时清错流程。下文为原迁移记录；当前配置见 `docs/dm-pitch-communication.md`。

**目标：** pitch 轴不再保留 6020 通道，闭环控制、校准和无力模式全部由 DM-J4340P 通过
MIT 前馈力矩驱动。yaw 仍是 6020 电流控制。

## 控制链路

```text
角度环 gimbal_PID_calc(absolute_angle / relative_angle) -> motor_gyro_set(rad/s)
      -> 速度环 PID_calc(motor_gyro)  -> current_set（沿用原 6020 电流量纲）
      -> PITCH_SPEED_OUT_TO_TORQUE    -> torque(Nm)
      -> dm_gimbal_pitch_set_torque() -> CAN2/0x22 MIT 帧（位置/速度/Kp/Kd = 0）
      -> DM-J4340P
```

- 速度环参数仍是原来的 `PITCH_SPEED_PID_KP/KI/MAX_OUT`，只是输出在下发前线性折算成力矩：
  满量程 `PITCH_SPEED_PID_MAX_OUT`(30000) 对应 `GIMBAL_PITCH_MAX_TORQUE`(1.5Nm)。
  这样原 PID 的调参量级不变，可以先沿用原来的参数，再按手感微调。
- 校准：`GIMBAL_CALI_PITCH_MAX/MIN_STEP` 由 `gimbal_behaviour.c` 直接给出 ±0.8Nm，
  `gimbal_pitch_torque_command()` 不再折算。
- 无力：`GIMBAL_ZERO_FORCE` 下 raw 输出为 0，达妙电机保持使能、输出 0Nm。
- 方向：`PITCH_TURN` 统一作用在最终力矩上（包含校准力矩），与原来作用在电流上的语义一致。
- 遥控器掉线：立即 `dm_gimbal_pitch_disable()`，不再保留任何力矩输出。

## 参数

| 项目 | 值 |
| --- | --- |
| 型号 | DM-J4340P（`DM_GIMBAL_PITCH_MODEL`） |
| 总线 / CAN ID | CAN2 / `0x22`（标准帧，1 Mbps） |
| 力矩上限 | `GIMBAL_PITCH_MAX_TORQUE` 1.5 Nm |
| 校准力矩 | `GIMBAL_CALI_PITCH_TORQUE` 0.8 Nm |
| 力矩折算 | 30000 电流单位 = 1.5 Nm（5e-5 Nm/单位） |
| ecd 换算 | 输出端弧度 / `MOTOR_ECD_TO_RAD`，即 2π = 8192 |
| MIT 帧 | 位置 0、速度 0、Kp 0、Kd 0、前馈力矩 |

## 删除的 6020 pitch 通道

- `GIMBAL_PITCH_MOTOR_DM` 开关（不再保留回退分支）。
- `0x2FF` 帧的 pitch 电流槽：`CAN_cmd_gimbal()` 改为只发 CAN1 的 yaw 帧，
  不再在 CAN2 上重复发送 0x2FF。
- `0x20A` 的 pitch 6020 反馈解析、`CAN_PIT_MOTOR_ID`、
  `get_pitch_gimbal_motor_measure_point()`，`motor_chassis[]` 缩为 8 项。
- `gimbal_task` 的 `pitch_can_set_current`。

## 上机验证

1. 上电确认 CAN2/0x22 持续反馈，`gimbal_task` 不再卡在等待电机上线；手动转动 pitch 时
   `gimbal_pitch_motor.gimbal_motor_measure->ecd` 连续变化。
2. 遥控器拨杆松开（无力）时应没有力矩输出，pitch 可自由活动；电机保持使能，MIT 帧力矩字段为 0。
3. 切换到陀螺仪/编码器模式，pitch 应能跟随鼠标/摇杆，且力矩不超过 1.5Nm。
   若响应偏软：先按比例调大 `GIMBAL_PITCH_MAX_TORQUE`；若出现振荡，回头降低速度环 `KP`/`KI`。
4. 校准：max 步输出 +0.8Nm、min 步 -0.8Nm（MIT 帧末两字节 `08 A3` / `07 5B`），
   step 能按陀螺仪堵转正常推进。
5. 方向：如果 pitch 动作与预期相反，先检查 `PITCH_TURN`；单独只反校准方向时，
   交换 `gimbal_behaviour.c` 里两个 `±GIMBAL_CALI_PITCH_TORQUE`。
6. 校准后确认 `max_relative_angle > min_relative_angle`。
7. 遥控器掉线检查：掉线后不再有 MIT 帧，电机失能。

## 测试

- `tests/dm_pitch`：使能/失能时序、MIT 力矩字节（±0.8Nm）、反馈 ecd 换算、错误后重新使能。
- `tests/can`：`CAN2/0x22` 反馈路由；0x2FF 只发 yaw 帧；非 CAN2、错误 DLC 拒绝。
- `tests/dm_motor`、`tests/shoot`、`tests/referee`、`tests/power`、`tests/supercap`、
  `tests/imu_axis`、`tests/ui` 全部通过。
