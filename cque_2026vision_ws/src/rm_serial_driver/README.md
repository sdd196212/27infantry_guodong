# rm_serial_driver
RoboMaster 视觉系统与电控系统的串口通讯模块

<img src="docs/rm_vision.svg" alt="rm_vision" width="200" height="200">

该项目为 [rm_vision](https://github.com/chenjunnn/rm_vision) 的子模块

## Overview

本模块基于 [transport_drivers](https://github.com/ros-drivers/transport_drivers) 实现了 [rm_auto_aim](https://github.com/chenjunnn/rm_auto_aim) 项目与电控部分通讯的功能，也可作为使用 ros2 作为开发框架的参赛队的串口通讯模块参考

若有帮助请Star这个项目，感谢~

## 使用指南

安装依赖 `sudo apt install ros-humble-serial-driver`

更改 [serial_driver.yaml](config/serial_driver.yaml) 中的参数以匹配与电控通讯的串口

启动串口模块 `ros2 launch rm_serial_driver serial_driver.launch.py`

## 发送和接收

详情请参考 [packet.hpp](include/rm_serial_driver/packet.hpp)

串口参数：115200 8N1，小端；角度单位 rad，角速度单位 rad/s，浮点均为 float32；
校验为 CRC16（多项式 0xA001，初值 0xFFFF，异或 0xFFFF），低字节在前。

### 下位机 -> 视觉（ReceivePacket，16 字节）

| 偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| 0 | uint8 | header | 固定 `0x5A` |
| 1 | uint8 | flags | bit0 `detect_color`（0=红 1=蓝），bit1 `reset_tracker`，bit2~7 保留 |
| 2 | float | bullet_speed | 弹速，m/s |
| 6 | float | gimbal_yaw | 云台当前 yaw，rad，与视觉 yaw 同向 |
| 10 | float | gimbal_pitch | 云台当前 pitch，rad，抬头为正 |
| 14 | uint16 | checksum | 前 14 字节的 CRC16 |

### 视觉 -> 下位机（SendPacket，22 字节）

| 偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| 0 | uint8 | header | 固定 `0xA5` |
| 1 | uint8 | flags | bit0 `tracking`，bit1~3 `id`，bit4~6 `armors_num`，bit7 `fire` |
| 2 | float | yaw | 目标瞄准角，rad |
| 6 | float | yaw_vel | **yaw 角速度前馈**，rad/s |
| 10 | float | pitch | 弹道解算后的 pitch，rad |
| 14 | float | pitch_vel | **pitch 角速度前馈**，rad/s |
| 18 | uint8 | end | 固定 `0x0D` |
| 19 | uint8 | newline | 固定 `0x0A` |
| 20 | uint16 | checksum | 前 20 字节的 CRC16 |

> ⚠️ 相比旧协议，发送帧从 14 字节变为 22 字节（新增 `yaw_vel`、`pitch_vel` 两个 float）。
> 下位机固件必须同步修改 `SendPacket` 结构体和长度，否则 CRC 与解析都会失效。
> 视觉侧改完需要 `colcon build --packages-select rm_serial_driver` 重新编译。

下位机侧对应的结构体（与 [packet.hpp](include/rm_serial_driver/packet.hpp) 一一对应）：

```c
typedef struct __attribute__((packed)) {
    uint8_t  header;     // 0xA5
    uint8_t  flags;      // bit0 tracking | bit1-3 id | bit4-6 armors_num | bit7 fire
    float    yaw;        // rad
    float    yaw_vel;    // rad/s   角速度前馈
    float    pitch;      // rad
    float    pitch_vel;  // rad/s   角速度前馈
    uint8_t  end;        // 0x0D
    uint8_t  newline;    // 0x0A
    uint16_t checksum;   // 前 20 字节的 CRC16，低字节在前
} VisionToMcu_t;         // sizeof == 22
```

`yaw_vel` / `pitch_vel` 是视觉用目标运动模型（平移 + 自旋）对时间求导得到的
**瞄准点视线角速度**，与 `yaw` / `pitch` 同向。下位机可以乘以前馈系数直接叠加到
速度环给定：

```c
yaw_target_rate   = yaw_pid_out   + K_FF_YAW   * packet.yaw_vel;
pitch_target_rate = pitch_pid_out + K_FF_PITCH * packet.pitch_vel;
```

不使用前馈时忽略这两个字段，角度环行为与旧协议一致。

### 前馈相关参数（`config/serial_driver.yaml`）

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `feedforward_enable` | true | 总开关 |
| `feedforward_yaw_gain` | 1.0 | yaw 前馈增益 |
| `feedforward_pitch_gain` | 1.0 | pitch 前馈增益 |
| `feedforward_smoothing` | 0.5 | EMA 系数，1.0 表示不平滑 |
| `feedforward_max_yaw_rate_deg` | 720.0 | yaw 前馈限幅，deg/s |
| `feedforward_max_pitch_rate_deg` | 360.0 | pitch 前馈限幅，deg/s |

以上参数均可在运行时用 `ros2 param set /rm_serial_driver <参数名> <值>` 调整。

## 电控端的处理

TBD
