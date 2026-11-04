# 4340P 云台通信配置

当前电机配置由用户于 2026-11-04 确认：CAN ID 为 `0x09`，Master ID 为 `0x00`。
控制器仍使用 CAN2、1 Mbps、标准 CAN 数据帧、MIT 纯前馈力矩。

| 项目 | 当前值 |
| --- | --- |
| 命令发送 ID | `DM_GIMBAL_PITCH_CAN_ID = 0x09` |
| 反馈接收 ID | `DM_GIMBAL_PITCH_MASTER_ID = 0x00` |
| 反馈数据 D[0] 低四位 | 电机 ID `9` |
| D[0] 高四位 | 0=失能；1=使能；0xD=通信超时 |
| 控制模式 | 电机调试助手需设为 MIT |
| MIT 映射范围 | P_MAX=12.5 rad，V_MAX=30 rad/s，T_MAX=10 Nm；必须与电机侧参数一致 |

发送首次力矩前先发送 `FF FF FF FF FF FF FF FC` 使能，之后持续发送 MIT 力矩帧。
持续收到正常使能反馈（D[0]=0x19）时继续发力矩，不重复使能。
未收到使能反馈或反馈中断达到 100 ms 时，控制调用会每 100 ms 重发使能。
HAL 发送成功仅表示进入发送邮箱；CAN2 上其他节点也能 ACK，因此不能据此确认 4340P 在线。
收到失能反馈（D[0]=0x09）后，下次控制重新发送使能。
收到通信超时（D[0]=0xD9）后，依次发送 `... FB` 清错、`... FC` 使能、MIT 力矩。
清错发送失败时保留待恢复状态，下个控制周期重试；其他故障不自动发送清错命令。
上述命令均发送到 CAN2/0x09，反馈从 CAN2/0x00 接收。

参考 8009P 测试工程的 MIT 帧和超时清错方式，但不采用它的 CAN1/0x01 地址及
P=3.14、V=45、T=54 映射值。4340P 手册第 13、14、16 页分别说明反馈、MIT 帧和管理命令。
MIT 映射范围与云台力矩上限是不同参数，不要用改变 T_MAX 的方式调整实际输出上限。

上机核对：确认 CAN2 接线和电机侧 MIT/1 Mbps 配置，观察 `0x09` 发包及 `0x00` 回包。
正常使能反馈的首字节应为 `0x19`；手动改变 pitch 位置时，
`gimbal_control.gimbal_pitch_motor.gimbal_motor_measure->ecd` 应随位置变化。
主机测试和 Keil 编译只能验证软件，不能代替实机通信、方向与闭环验证。

## 本次排查与 Watch 观察

用户确认其他 CAN2 电机工作正常，4340P 为常红灯、MIT 模式、1 Mbps。
代码中 CAN2 对应 PB5 RX/PB6 TX，发送到 0x09，接收 0x00。
修正了首次配置 CAN1 滤波器时共享 `SlaveStartFilterBank` 未初始化的问题，
现在两次配置均明确分界为 14、滤波器分别为 0/14，掩码为零。
这属于确定的初始化缺陷，但不能据此认定它导致了“只有 4340P 不通”。

在 Keil Watch 中加入全局变量 `can2_debug`，运行数秒后观察：

| 字段 | 含义与判断 |
| --- | --- |
| `init_done` | 应为 1；表示初始化调用完成，不代表全部成功 |
| `filter_status/start_status/notification_status` | 均应为 0，即 HAL_OK |
| `control_cycles/control_tick` | 应持续更新；否则云台任务未进入循环或已停止 |
| `pitch_control_calls` | 应持续增长；否则流程没有调用 pitch 力矩发送 |
| `tx_queued/tx_failed/last_tx_status` | 4340P 命令入队成功/失败次数及最近一次结果；入队不等于电机应答 |
| `enable_queued` | 无反馈且持续调用力矩控制时，每秒约增加 10；正常反馈后应停止定时增长 |
| `raw_rx_count/raw_rx_id/raw_rx_data` | CAN2 全部接收帧计数及最后一帧；包含摩擦轮反馈，不能用于确认 4340P 在线；ID 字段为标准 ID |
| `master_rx_count/master_rx_data` | 收到 CAN2、标准数据帧、ID=0x00、DLC=8 的次数及最后数据 |
| `feedback_count/feedback_rejected` | 4340P 驱动接受/拒绝的反馈次数；低四位电机 ID 必须为 9 |
| `motor_state/feedback_tick` | 最近有效反馈状态及时间；状态 1 表示使能，0 表示失能，0xD 表示通信超时 |
| `hal_error/esr/tsr/free_mailboxes` | CAN2 错误、硬件状态与空闲邮箱数，用于检查发送阻塞；HAL 错误可能保留历史记录 |

若 `enable_queued` 持续增长而 `master_rx_count=0`，说明控制器在不断尝试发送，
但软件未收到预期的 0x00 回包；仍需用总线抓包确认 0x09 是否实际出现，以及电机是否使用其他反馈 ID。
若 `master_rx_count` 增长但 `feedback_count=0`，检查 `master_rx_data[0]` 低四位是否为 9。
这些 Watch 字段由任务和中断分别刷新，不是同一时刻的原子快照。

回归入口：`tests/dm_pitch/run.ps1`、`tests/can/run.ps1`、`tests/can_init/run.ps1`、`tests/dm_motor/run.ps1`。
