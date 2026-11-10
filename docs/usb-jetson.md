# C 板与 Jetson USB 通信观测

本次实现对照用户提供的 `rm_serial_driver` 源码，完成 USB CDC 协议与独立观测接收。接收到的字段不写入旧的 `USB_RxDataNode` 控制入口，不连接执行机构。当前验证范围为本机协议测试和固件编译，尚未进行 C 板与 Jetson 的实机 USB 联调。

## 接线和上位机配置

Jetson 的 USB-A 主机口通过可传数据的 USB-A → Micro-USB 线连接 C 板；USB 3.0 主机口兼容 C 板 USB Full Speed。使用正常应用固件，BOOT0 为 0。

先在 Jetson 查看枚举结果：

```sh
ls -l /dev/ttyACM* /dev/serial/by-id/
```

在实际运行节点加载的 `serial_driver.yaml` 中，将 `device_name` 从 `/dev/ttyUSB0` 改为枚举到的设备，例如 `/dev/ttyACM0`，或可用的固定设备路径。需要对该设备有读写权限。启动文件通过 ROS 包的 share 目录读取配置，修改源码目录后应按工作区构建/安装方式更新配置，避免继续加载旧的安装副本。

```yaml
/rm_serial_driver:
  ros__parameters:
    device_name: /dev/ttyACM0
    baud_rate: 115200
    flow_control: none
    parity: none
    stop_bits: "1"
    fire_control_enable: false  # 通信观测阶段
```

这是现有配置中需要核对的字段，不必删除其他参数。CDC 的 115200 是主机串口配置值，不代表 USB 的物理传输速率。固件支持读写 line coding。

## 数据布局

多字节浮点数是 IEEE754 float32、小端；CRC 是高字节在前。CRC 参数：反射多项式 `0xA001`、初值 `0xFFFF`、最终异或 `0xFFFF`。它与项目裁判系统的 CRC 算法不同。

Jetson → C 板，固定 14 字节：

| 偏移 | 长度 | 内容 |
|---|---:|---|
| 0 | 1 | `0xA5` |
| 1 | 1 | 原始标志；bit0 tracking，bit1–3 id，bit4–6 armors_num，bit7 保留为原始观测数据 |
| 2 | 4 | yaw，rad，保持上位机坐标定义 |
| 6 | 4 | pitch，rad，保持上位机坐标定义 |
| 10 | 2 | `0x0D 0x0A` |
| 12 | 2 | 对前 12 字节计算的 CRC，高字节在前 |

C 板 → Jetson，固定 16 字节：

| 偏移 | 长度 | 内容 |
|---|---:|---|
| 0 | 1 | `0x5A` |
| 1 | 1 | bit0 detect_color；bit1 reset_tracker；其余为 0 |
| 2 | 4 | bullet_speed，目前填 0，表示本阶段未提供实测值 |
| 6 | 4 | 下位机当前 `gimbal_yaw_motor.absolute_angle`，rad |
| 10 | 4 | 下位机当前 `gimbal_pitch_motor.absolute_angle`，rad |
| 14 | 2 | 对前 14 字节计算的 CRC，高字节在前 |

反馈角度采用下位机已有姿态变量；两端坐标系的零点和正方向尚未通过实机确认，不能把协议收通等同于坐标对齐。上位机源码会对不可用弹速使用其 fallback 参数，收到 0 不代表它会停止计算。

颜色保留原有映射：机器人 ID=3 时发送 1，ID=103 时发送 0；其他 ID 保留上次值，上电默认 0。reset_tracker 固定为 0。

## 可调参数与 Watch 变量

参数位于 `32_control/USER/task/usb_jetson.h`：

```c
#define USB_JETSON_TX_PERIOD_MS   10U
#define USB_JETSON_RX_TIMEOUT_MS 150U
```

USB 任务每约 5 ms 调度一次，发送周期实际受任务调度影响；10 ms 为默认间隔。发送忙时跳过本次，下一周期发送最新反馈，不堆积旧反馈。

| Watch 变量 | 用途 |
|---|---|
| `usb_jetson_rx.yaw` / `.pitch` | 最近有效帧的原始角度，rad |
| `usb_jetson_rx.flags` / `.tracking` / `.id` / `.armors_num` | 最近有效帧的标志字段 |
| `usb_jetson_rx.online` | 150 ms 内收到有效且数值有限的完整帧时为 1；与 tracking 独立 |
| `usb_jetson_rx.last_rx_ms` | 最近有效帧被 USB 任务处理的 HAL tick |
| `usb_jetson_debug.valid_frames` | 已接受帧数 |
| `usb_jetson_debug.crc_errors` / `.tail_errors` / `.nonfinite_errors` | 错误候选帧、固定尾错误、NaN/Inf 拒收计数 |
| `usb_jetson_debug.tx_frames` / `.tx_busy` / `.tx_unavailable` | 已提交发送、忙跳过、未配置等失败次数 |
| `cdc_link_debug.rx_bytes` | USB 回调收到的总字节数 |
| `cdc_link_debug.rx_overflows` / `.rx_dropped_bytes` | 队列溢出次数及丢弃字节数 |
| `cdc_link_debug.tx_completed` | USB IN 传输完成次数，不等同于 Jetson 应用校验成功 |
| `OutputAUTOData` | 本机最近一次准备发送的反馈字段 |

超时后保留最后数值供排查，`online` 清零，因此不要仅凭角度数值变化判断连接状态。Watch 结构为单任务写入，运行中逐字段读取不保证同一时刻快照。

接收队列容量 512 字节；USB 回调只做有界拷贝。溢出和 USB 类重新初始化/反初始化会清空队列、改变 epoch，让任务丢弃旧的半帧。每次任务循环最多处理 512 字节。USB 文本接口 `usb_printf` 只累计 `text_suppressed`，避免破坏二进制流。USART1 原有通信逻辑保留。

## 验证记录

在仓库根目录运行：

```powershell
& ./tests/usb_jetson/run.ps1
```

三组测试均通过：

- 协议：参考帧、全部单处分包位置、多帧合并、负数浮点、固定标记嵌入载荷、CRC/尾部损坏及错位恢复、NaN、超时和 tick 回绕。
- CDC：发送复制及忙状态保护、未配置与空指针、line coding、接收队列回绕/容量边界/溢出、重连清理。
- 任务集成：真实任务函数解析到独立观测结构、原控制数据保持不变、发送周期、反馈字节、文本抑制、重连和超时。

`tests/usb_jetson/fixtures.h` 由所提供的上位机 `packet.hpp` 和 `src/crc.cpp` 实际编译生成。生成器为同目录 `generate_fixture.cpp`；正常测试只依赖已保存的参考字节，不依赖 Downloads 目录。

Keil 工程 `32_control/MDK-ARM/U_RM_CM.uvprojx` 已加入 `usb_jetson.c`。编译结果为 0 错误、10 个原有警告，已生成 `32_control/MDK-ARM/U_RM_CM/U_RM_CM.hex`，没有烧录。USB 任务栈调整为 256 words；仍需实机核对枚举、持续收发和热插拔。
