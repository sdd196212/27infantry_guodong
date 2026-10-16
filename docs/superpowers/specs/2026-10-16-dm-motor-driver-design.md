# 达妙 4340P/8009P 电机驱动设计

## 目标

在 `27infantry_guodong` 中新增可复用的达妙 DM-J4340P-2EC 与 DM-J8009P-2EC 经典 CAN 驱动，覆盖反馈解码、MIT 控制、位置速度控制、速度控制和基础模式命令，同时保持现有云台、底盘和 CAN 回调行为不变。

## 依据与范围

- 参考 `leg_chassis/application/CAN_receive.c` 中的 J8009P 反馈和力矩发送格式。
- 参考 `DM-balance机加工版本/User/Devices/DM_Motor/dm4310_drv.c/.h` 中的 MIT 帧布局、模式 ID 偏移和使能/失能/保存零点命令。
- 依据 DM-J4340P-2EC V1.2 与 DM-J8009P-2EC V1.3 手册：标准 CAN、1 Mbps、8 字节 MIT 帧；位置/速度/Kp/Kd/力矩字段分别为 16/12/12/12/12 位。
- 本次只新增独立驱动模块，不把某个电机绑定到现有任务，也不修改现有 `CAN_receive.c` 的回调路由。

## 协议模型

`dm_motor_t` 保存电机型号、标准 CAN ID、当前模式和最近一次反馈。型号描述提供协议映射范围：位置 `[-12.5, 12.5]` rad、速度 `[-30, 30]` rad/s、Kp `[0, 500]`、Kd `[0, 5]`、力矩 `[-10, 10]` Nm。手册允许按实际机构调整范围，因此 API 提供实例级范围覆盖；默认范围不采用参考工程里针对特定机构的 J8009P 或 4340P 硬编码标定值。

控制帧使用标准 ID：

- MIT：`motor_id`
- 位置速度：`0x100 + motor_id`，4 字节小端浮点位置和速度，数据长度 8
- 速度：`0x200 + motor_id`，4 字节小端浮点速度，数据长度 4
- 使能、失能、保存零点：`motor_id`，全 `0xFF`，末字节分别为 `0xFC`、`0xFD`、`0xFE`

MIT 帧按手册字段打包：

```text
D0 = p[15:8]
D1 = p[7:0]
D2 = v[11:4]
D3 = (v[3:0] << 4) | kp[11:8]
D4 = kp[7:0]
D5 = kd[11:4]
D6 = (kd[3:0] << 4) | t[11:8]
D7 = t[7:0]
```

反馈帧按 `D0` 的低四位解析电机 ID、高四位解析错误码，随后解码位置、速度和力矩，最后两个字节保留 MOS 与转子温度。

## API 与边界行为

`dm_motor.h` 暴露：

- `dm_motor_init`、`dm_motor_set_limits`、`dm_motor_get_limits`
- `dm_motor_enable`、`dm_motor_disable`、`dm_motor_save_zero`
- `dm_motor_mit_control`、`dm_motor_position_speed_control`、`dm_motor_speed_control`
- `dm_motor_decode_feedback`
- 无 HAL 依赖的 `dm_float_to_uint`、`dm_uint_to_float`，便于主机侧测试

浮点输入在编码前裁剪到对应范围，避免越界后整数溢出。非法位宽、空指针、短反馈帧和超出标准 ID 范围的调用返回失败状态，不发送 CAN 帧。HAL 发送结果原样转换为 `HAL_StatusTypeDef`，驱动不接管接收中断。

## 文件和工程集成

- 新增独立驱动目录 `32_control/USER/Mydrivers/`
- 在 `32_control/USER/Mydrivers/` 新增 `dm_motor.h` 和 `dm_motor.c`
- 在 `32_control/MDK-ARM/U_RM_CM.uvprojx` 的 `Mydrivers` 组加入 `dm_motor.c`
- 新增 `tests/dm_motor/test_dm_motor.c` 与 `tests/dm_motor/run.ps1`，使用现有 MinGW 主机测试约定和 HAL stub

## 验证

主机测试覆盖：

1. 两种型号的默认范围和自定义范围。
2. MIT 帧在最小值、零值、最大值和越界输入下的字节结果。
3. 位置速度、速度和三种特殊命令的标准 ID、DLC 和 payload。
4. 反馈帧的 ID、错误码、位置、速度、力矩和温度解码，以及短帧拒绝。
5. 发送失败时的状态返回。

随后运行现有 CAN 测试，并检查 Keil 工程 XML 中新增源文件路径可解析。硬件方向、CAN 总线选择和具体电机 ID 由调用方传入，不在本模块内假设。
