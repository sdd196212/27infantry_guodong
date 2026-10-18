# pitch 轴换达妙 DM-J4340P：校准改造

> 本阶段只改 pitch 校准。yaw 仍是 6020 电流控制，正常 pitch 闭环也暂未迁移，
> 后续再单独改。

**目标：** 原代码给 6020 发 ±15000 校准电流，现在改为给 DM-J4340P 发 MIT 模式 ±0.8Nm 前馈力矩完成校准。

## 改动前的约束

- 原 pitch 6020 走 `CAN2/0x2FF` 的第 3、4 字节电流，反馈是 `CAN2/0x20A`。
- 校准状态机在 `GIMBAL_CALI_PITCH_MAX_STEP` / `GIMBAL_CALI_PITCH_MIN_STEP` 里设置
  `*pitch = ±GIMBAL_CALI_MOTOR_PITCH_SET`，由 `gimbal_task` 经 `CAN_cmd_gimbal()` 发出。
- 6020 拆掉后 `0x20A` 反馈消失：`PITCH_GIMBAL_MOTOR_TOE` 永远是错误，`gimbal_task`
  启动时的 `while (toe_is_error(...))` 会一直卡住，校准也读不到 `ecd`。
  因此“只改校准力矩”必须同时把 pitch 反馈切到达妙。

## 实现

### 1. 新增 `USER/Mydrivers/dm_gimbal_pitch.c/.h`

- 型号 `DM_MOTOR_4340P`，总线 `CAN2`，标准 ID `0x22`（宏 `DM_GIMBAL_PITCH_CAN_ID`）。
- `dm_gimbal_pitch_cali_torque(torque_nm)`：首次调用发一次使能（`0xFC`），之后每个控制周期
  发一帧 MIT：位置、速度、`Kp`、`Kd` 全为 0，只保留前馈力矩，避免位置环与校准力矩叠加。
- `dm_gimbal_pitch_disable()`：只在已使能时发一次失能（`0xFD`），可以每周期调用。
- `dm_gimbal_pitch_feedback()`：解码 8 字节 MIT 反馈，把输出端弧度按 `2π/8192` 换算成
  `motor_measure_t` 的 `ecd`（与原 6020 编码值语义一致），速度换算成 `speed_rpm`，
  记录 MOS 温度。反馈错误码非 0（例如 `0x0D` CAN 超时）时清除使能标志，
  下一次校准力矩会重新使能。

### 2. `CAN_receive.c`

- `CAN2` 上 `0x22` 的 8 字节标准帧交给 `dm_gimbal_pitch_feedback()`，
  并调用 `detect_hook(PITCH_GIMBAL_MOTOR_TOE)` 维持 pitch 在线检测。
- 原 `0x20A` 分支保留，便于回退到 6020。

### 3. `gimbal_task.c`

- `gimbal_init()` 的 pitch 反馈指针改为 `dm_gimbal_pitch_measure()`。
- 只有当前校准步骤是 `GIMBAL_CALI_PITCH_MAX_STEP` / `GIMBAL_CALI_PITCH_MIN_STEP` 时，
  才把 `gimbal_pitch_motor.raw_cmd_current`（此时单位是 Nm）通过 MIT 帧发出，
  `0x2FF` 的 pitch 电流槽固定发 0。
- 其它校准步骤（yaw 两步）、其它云台模式以及遥控器掉线时调用
  `dm_gimbal_pitch_disable()`，保证 `0.8Nm` 不会脱离校准流程持续出力。
- 其它模式仍走原 6020 电流通道，等后续迁移。

### 4. `gimbal_task.h` / `gimbal_behaviour.c`

- `GIMBAL_CALI_MOTOR_PITCH_SET 15000`（电流）改为 `GIMBAL_CALI_PITCH_TORQUE 0.8f`（Nm）。
- 新增开关 `GIMBAL_PITCH_MOTOR_DM`，置 0 可整体回退到 6020 校准路径。

## 参数

| 项目 | 值 |
| --- | --- |
| 型号 | DM-J4340P |
| 总线 / CAN ID | CAN2 / `0x22`（标准帧，1 Mbps） |
| 校准力矩 | ±0.8 Nm |
| MIT 字段 | 位置 0、速度 0、Kp 0、Kd 0、力矩 ±0.8 |
| 力矩字段原始值 | +0.8Nm → `0x8A3`，-0.8Nm → `0x75B` |

## 上机验证步骤

1. 上电确认 `CAN2/0x22` 有持续反馈，`gimbal_task` 不再卡在等待 pitch 电机上线；
   手动转动 pitch 时 `gimbal_pitch_motor.gimbal_motor_measure->ecd` 应连续变化。
2. 触发校准，确认 max 步输出 `+0.8Nm`、min 步输出 `-0.8Nm`（MIT 帧最后两字节
   `08 A3` / `07 5B`），且 `gimbal_cali` 的 step 能按陀螺仪堵转判断正常推进。
3. 如果 pitch 转动方向与“抬头/低头”相反：交换 `gimbal_behaviour.c` 中两个
   `±GIMBAL_CALI_PITCH_TORQUE` 的符号，或直接在达妙上位机里反转电机方向。
4. 校准结束后核对 `max_relative_angle` 必须大于 `min_relative_angle`。若上下限反了，
   说明编码器方向与物理角度方向相反，需要调整 `PITCH_TURN`。
5. 失能检查：校准结束、切模式或遥控器掉线后不再有 MIT 帧，pitch 轴可以自由转动。

## 回退

`gimbal_task.h` 把 `GIMBAL_PITCH_MOTOR_DM` 改为 0，接回 6020 即可恢复原校准路径。

## 测试

- 新增 `tests/dm_pitch`：使能/失能时序、MIT 力矩字节、反馈 `ecd` 换算、错误后重新使能。
- `tests/can` 增加 `CAN2/0x22` 反馈路由测试，以及非 CAN2、错误 DLC 的拒绝测试。
- `tests/dm_motor`、`tests/shoot`、`tests/referee`、`tests/power`、`tests/supercap`、
  `tests/imu_axis`、`tests/ui` 全部通过。
