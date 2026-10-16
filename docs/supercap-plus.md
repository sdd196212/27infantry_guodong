# 群星 RM2025 Plus 接入（2026-10-13）

协议及示例来源：桂林理工大学群星战队，《RM2025超级电容模组Plus使用手册》，https://bbs.robomaster.com/article/715177?source=4 。原文章标注CC BY 4.0。本实现独立编写，参考其字节布局、功率倍率及使用流程，未移植其功率控制库。

## 行为和配置

用户确认CAN1，按住Shift给现有正常预算增加50W，松开立即撤销。保留现有Shift速度档位处理、CAN电机ID、方向和运动学。配置位于USER/task/supercap.h：

| 宏 | 默认 | 含义 |
|---|---|---|
| SUPERCAP_ENABLE | 1 | 是否发送使能；为0时仍周期发送失能帧 |
| SUPERCAP_BOOST_ENABLE | 1 | 是否允许额外电机功率预算 |
| SUPERCAP_BOOST_W | 50.0f | 额外模型预算，单位W |
| SUPERCAP_TX_ID / SUPERCAP_RX_ID | 0x001 / 0x100 | 必须与板端配置相同 |
| SUPERCAP_TX_PERIOD_MS | 10 | 正常100Hz发送 |
| SUPERCAP_RX_TIMEOUT_MS | 100 | 超过100ms无有效反馈撤销额外预算 |
| SUPERCAP_TX_TIMEOUT_MS | 100 | 控制命令或调用过期撤销额外预算 |
| SUPERCAP_ENABLE_SETTLE_MS | 20 | 首次使能后等待板端刷新 |

上电未收到裁判状态、裁判状态过期、真实功率上限为0时发送失能。功率字段只有一字节，上限超过255W时失能，字段钳制255而非截断回绕。正常使能不依赖设备available，否则设备可能无法恢复。松开Shift仍保持使能，允许板端自动充电/功率分配。

心跳在底盘启动等待和RAW模式也发送；RAW或遥控离线不申请额外预算。电机故障仍由原功率控制器清零电流。设备available=0、接收过期、提交CAN邮箱失败、裁判状态/缓冲失效或上限为0，均不增加预算。

120W裁判上限、50J缓冲：正常预算108W，Shift为158W。120W/0J：正常86.4W，Shift为136.4W。发给超电的DATA[2]始终为120。松开Shift只撤销软件额外预算，并不直接命令板端禁止所有瞬时放电。

## 通信

CAN1使用现有1Mbps配置。TX为标准数据帧0x001、DLC8：
`[使能,0,裁判功率上限,0,0,0,0,0]`。预留字节全零，Plus不使用Lite充电参数。周期发送非阻塞，命令变化立即尝试；失败下一周期重试，不忙等。

RX仅接受CAN1标准数据帧0x100、DLC8；短帧、HAL读取失败、错误总线/帧类型不更新反馈。data[0]只能0或1，data[2]只能0..100；状态码原样保留，以可用标志判定额外预算。

| 字节 | 读取含义 |
|---|---|
| 0 | 可用标志 |
| 1 | 原始状态码 |
| 2 | 电量百分比 |
| 3 | 电机侧实测功率，乘2后存uint16_t，单位W |
| 4 | 电池电压乘0.1，单位V |
| 5 | 裁判输入侧功率，单位W |
| 6..7 | 忽略 |

CAN中断仅解码，任务读取使用短临界区，与CAN IRQ优先级6兼容。时间差使用uint32_t支持tick回绕。

## 功率与UI含义

保留现有四轮模型限流，没有用实测瞬时功率替换模型或进行RLS标定。反馈功率已解码供Watch和后续闭环标定使用，不代表模型已经校准。UI的PWR仍是EST模型估计/裁判上限；超电启用时超过100%是可能的，不等于裁判输入侧超限。本次未新增超电UI元素。

## Keil Watch及验收

- supercap_debug.feedback.online / available：在线、可用状态。
- supercap_debug.feedback.energy_percent：电量。
- supercap_debug.feedback.motor_power_w / chassis_power_w：电机侧和输入侧反馈功率。
- supercap_debug.feedback.battery_voltage_v / state / age_ms：电压、状态、反馈年龄。
- supercap_debug.command_enable / command_limit_w：发送命令。
- supercap_debug.tx_ok_count / tx_fail_count：邮箱提交成功/失败，不是设备应答次数。
- supercap_debug.boost_requested / boost_w：Shift请求和实际额外预算。
- chassis_power_debug.supercap_boost_w / budget_w：限流器本周期采用的额外/总预算。

先确认反馈更新、电压合理、发送失败计数不持续增长。Shift按住且设备在线可用时boost_w=50，松开为0；拔掉超电CAN超过100ms应回基础预算。零上限/裁判失联不能被默认值覆盖。编译及主机测试不能替代带载测量，需对照板端输入功率及裁判缓冲变化验证实机。

## 软件验证

tests/supercap/run.ps1、tests/can/run.ps1、tests/power/run.ps1、tests/shoot/run.ps1、tests/ui/run.ps1、tests/referee/run.ps1全部通过。覆盖换算、CAN路由、发送节奏/失败、可用与过期、释放加速、真实零上限、超量程和tick回绕。

隔离副本Keil全量Rebuild：0错误、17警告，已包含supercap.c并成功生成AXF和HEX。
