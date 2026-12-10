# Jetson 前馈通信与云台控制适配

> 2026-12-10 修正：角度语义和 CRC 接收兼容性以用户指定的
> `C:\Users\ggg\Downloads\driver\driver\vision_protocol.{c,h}` 为正确依据。
> 上一版将 yaw/pitch 解释为绝对角的说明已作废。

## 协议（以正确 driver 为语义与兼容性依据）

视觉 → 下位机共 22 字节，无转义；所有 float 为 IEEE754 float32 小端。

| 偏移 | 字段 | 单位/固定值 |
|---|---|---|
| 0 | header | A5 |
| 1 | flags | bit0 tracking，bit1–3 id，bit4–6 armors_num，bit7 fire |
| 2–5 | yaw | 相对当前朝向的误差角 rad，左正 |
| 6–9 | yaw_vel | 角速度前馈 rad/s |
| 10–13 | pitch | 相对当前俯仰的误差角 rad，抬头为正 |
| 14–17 | pitch_vel | 角速度前馈 rad/s，与 pitch 同向 |
| 18–19 | 帧尾 | 0D 0A |
| 20–21 | CRC16 | 接收兼容高字节在前和低字节在前 |

下位机 → 视觉保持 16 字节：5A、flags、弹速 float、yaw float、pitch float、CRC16。
CRC 覆盖前 14 字节；22 字节指令的 CRC 覆盖前 20 字节，包括帧头和帧尾。
算法为反射多项式 0xA001、初值 FFFF、结果异或 FFFF。
**接收 CRC 兼容两种字节序；反馈发送 CRC 固定高字节在前，float 仍为小端。**
Jetson 的 packet.hpp/README 注释写了低字节在前，但 src/crc.cpp 的 Append/Verify 实际均为高字节在前。
CRC 算法与正确 driver 的 rm_crc16.c 一致；没有改动 driver 或 Jetson 源码。
ASCII `123456789` 校验值 B4C8，对应线上字节 `B4 C8`。

## 控制接入

- 右拨杆上档且两轴处于绝对角控制时接收新鲜、tracking=1 的视觉指令；启动、校准和停机优先。
- yaw/pitch 为相对误差。按最新实机反馈，两轴视觉输入与本车控制坐标都反向：每个新帧将“当前测量姿态 - 本帧误差”捕获为控制目标；同一帧不会在 1ms 循环中反复累加。
- yaw_vel/pitch_vel 同样先反向再进入限速与前馈控制；误差和速度必须使用相同方向变换。usb_jetson_rx 保留收到的原始数值。
- 进入自瞄时先保持测量姿态，再平滑跟踪误差修正目标；视觉误差为零时不会再转向 IMU 零位。固定 IMU 零位偏差不需要人为加减 45°。
- 保留角度目标限速、限加速度和机械限位；固定目标附近增加制动速度约束，避免原限速器持续越过目标。
- pitch 串级 PID（以及备选 yaw PID）：速度给定 = 角度 PID 输出 + 限幅后的速度前馈，求和后按角度 PID 的 max_out 限制，再进入速度 PID。
- 当前 yaw SMC：使用显式参考速度作为 dref，差分它得到 ddref；不再把目标角差分重复叠加进去。
- SMC 手动/波形模式保留原来的目标角差分。显式速度/角度差分模式互切时清除微分历史，避免加速度尖峰。
- 前馈在机械 pitch 上下限、yaw 超前量上限处抑制向外输出；150ms 超时、目标丢失、遥控掉线、退出模式时立即清零。
- 按正确 driver 的数值范围，四个字段任意 NaN/Inf 或绝对值 >= 1e6 均拒绝整帧。保留 yaw 的 fmodf 归一化，避免循环归一化失控。
- fire 位仅保留在原始 flags 中；本修改没有接入自动开火。

## 调节位置

`USER/task/gimbal_task.h`：

| 宏 | 默认值 | 含义 |
|---|---|---|
| AUTO_AIM_YAW_INPUT_SIGN | -1.0f | yaw 误差和前馈统一的方向映射 |
| AUTO_AIM_PITCH_INPUT_SIGN | -1.0f | pitch 误差和前馈统一的方向映射 |
| AUTO_AIM_YAW_FF_GAIN | 1.0f | yaw 前馈增益，0 可关闭 |
| AUTO_AIM_PITCH_FF_GAIN | 1.0f | pitch 前馈增益，0 可关闭 |
| AUTO_AIM_YAW_TARGET_RATE_RAD_S | 3.0f | yaw 目标和前馈速度上限 |
| AUTO_AIM_YAW_TARGET_ACCEL_RAD_S2 | 30.0f | yaw 目标和前馈加速度上限 |
| AUTO_AIM_PITCH_TARGET_RATE_RAD_S | 1.0f | pitch 目标和前馈速度上限 |
| AUTO_AIM_PITCH_TARGET_ACCEL_RAD_S2 | 10.0f | pitch 目标和前馈加速度上限 |

上位机源配置本身也包含前馈增益和平滑；下位机系数作用于已经处理过的线上角速度。

## CRC 调试与验证

Keil Watch 可观察：

- `usb_jetson_rx.yaw/yaw_vel/pitch/pitch_vel`、`online`、`tracking`、`frame_seq`。
- `usb_jetson_debug.valid_frames/crc_errors/tail_errors/nonfinite_errors`；最后一个计数也包含正确 driver 所拦截的有限异常大值。
- `usb_jetson_debug.rx_crc_received/rx_crc_computed`：最近完整候选帧收到值（按高字节在前解读）和计算值。
- `usb_jetson_debug.rx_crc_order`：0 未匹配，1 高字节在前，2 低字节在前；`rx_crc_low_first_frames` 统计有效低字节在前帧。
- `usb_jetson_debug.rx_last_ok/rx_last_frame[22]`：最近候选完整帧的结果和原始字节。
- `usb_jetson_debug.tx_crc/tx_last_frame[16]`：最近编码的反馈候选帧。USB BUSY 时该候选未发出，应结合 tx_frames/tx_busy 和发送完成计数查看。
- `usb_jetson_debug.tx_frames/tx_busy/tx_unavailable` 及 `cdc_link_debug` 链路计数。
- 两轴 `vision_rate_feedforward/vision_rate_active` 和 `motor_gyro_set`。
- SMC 的 `dref/ddref` 为 deg/s、deg/s²；外部输入仍为 rad/s。

本机使用完整 GCC/G++ 工具链执行：

```powershell
python tests/test_working_driver.py
python tests/run_jetson_protocol.py
python tests/test_jetson_gimbal.py
python tests/test_usb_feedback.py
python tests/test_switch_modes.py
python tests/test_smc_follow.py
```

可通过 CC/CXX 指定编译器，JETSON_SRC 指定上位机 src 路径，DRIVER_REFERENCE 指定正确 driver 文件夹。
协议测试实际编译上位机 packet.hpp、crc.cpp 与下位机 usb_jetson.c，不依赖 ROS。
正确 driver 对比测试实际编译 vision_protocol.c 和 rm_crc16.c，只替代外设接口；接收数值、兼容规则及相同输入的反馈字节逐项对比。
USB 测试执行实际 usb_send_auto 和 CDC_Transmit_FS，模拟传输完成/忙状态，确认栈数据被复制到常驻缓冲，忙时不会覆盖在途帧。
控制测试执行实际控制函数、PID、角度归一化、SMC，并替代硬件时钟/掉线状态等外设输入。
覆盖协议字节向量、全部拆包点、粘包、噪声、逐字节损坏、CRC 字节序、非有限值、旧协议拒绝、
超时/时钟回绕、限位、增益关闭、相对误差目标、45°非零姿态零误差保持、轨迹制动、SMC 模式切换及原有拨杆/波形回归。

Keil 目标为 `MDK-ARM/U_RM_CM.uvprojx` 的 `U_RM_CM`。生成 hex；未烧录。
主机交叉验证证明此次字节布局和 CRC 与所给 src 一致，但没有复现此前持续发生的上位机反馈 CRC 报错。
若实机仍报错，应同时记录上述计数和原始 16 字节反馈，核对实际运行的 Jetson 程序与 src 是否同步。
控制效果和方向仍需实机联调。参考使用 USART1 UART，当前工程保留原 USB CDC 链路；不能将 USART1 调试文本线当作本工程视觉二进制口。
当前反馈内容仍使用工程既有姿态和弹速 0（上位机自行回退）；本次只修复误差语义和 CRC 接收兼容性，没有更改弹速来源。
正确 driver 的反馈序列化和当前编码器在相同输入下完全一致；不能据主机测试断言此前上位机 CRC 报错已在实机消失。
若新固件仍出现上位机 CRC error，应比较主机实际收到的原始 16 字节与 tx_last_frame；若下位机 crc_errors 增长，检查 rx_last_frame、rx_crc_order 和 rx_crc_received/rx_crc_computed。
