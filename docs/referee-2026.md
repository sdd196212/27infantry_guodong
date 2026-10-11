# 2026 V2.0.0 裁判遥测接入

依据《RoboMaster 2026 机甲大师高校系列赛通信协议 V2.0.0（20260626）》表 1-12、1-13、1-17（文档页码 13–14、16–17；PDF 页序 14–15、17–18）。本次仅迁移 `0x0201 / 0x0202 / 0x0207`，其余历史命令尚未全面核对新版协议。

## 能获取什么

| 命令 | 载荷长度 | 目标字段及偏移 | 更新方式 |
| --- | --- | --- | --- |
| `0x0201` | 17 字节 | 冷却值 6、热量上限 8、底盘功率上限 W 10、初速度上限 float 12、电源位 16 | 10 Hz |
| `0x0202` | 14 字节 | 缓冲能量 J 8、17mm 热量 10、42mm 热量 12 | 10 Hz |
| `0x0207` | 7 字节 | 弹丸类型 0、发射机构编号 1、频率 Hz 2、实测初速度 float 3 | 发射后事件上报 |

**不能直接获取底盘实时功率。** 新版 `0x0202` 的前 8 字节均为保留位，不再是旧版电压、电流、功率。功率上限（W）和缓冲能量（J）仍可读取，但均不能当作实时功率。如果需要实时功率，必须另外接入具备功率反馈的超级电容/测量模块；当前没有假设额外模块协议。

旧工程三种载荷分别是 13、16、6 字节，会拒绝新版帧或发生字段错位。现在按新版长度严格接收，并增加编译期大小/关键偏移检查。蓝方机器人枚举修正为 101～107。

## 已接入现有任务

`referee_usart_task` 保持 USART6 RX DMA 双缓冲 → FIFO → 任务解包流程。中断只搬运字节；任务通过 `referee_receive_bytes()` 校验帧头 CRC8、帧长、完整帧 CRC16，再更新遥测。支持半帧、连续多帧及错误前缀后的重新同步。最大帧长沿用 128 字节，超长帧不处理；三个目标帧长度仅为 26、23、16 字节。

接收任务与读取接口通过短临界区保证快照一致性。不要在中断里调用解析接口，不要由多个任务同时向同一解码器输入字节。`init_referee_struct_data()` 在接收启动前调用，清空缓存和半帧状态。

## 业务读取接口

包含 `referee.h`，调用：

```c
referee_telemetry_t telemetry;
referee_get_telemetry(&telemetry);

if (telemetry.status_valid) {
    // telemetry.chassis_power_limit_w：底盘功率上限，W
    // telemetry.heat_limit：热量上限
    // telemetry.cooling_per_second：每秒冷却值
    // telemetry.speed_limit_mps：允许的初速度上限，m/s
}
if (telemetry.heat_valid) {
    // telemetry.buffer_energy_j：缓冲能量，J
    // telemetry.heat_17mm：本步兵使用的 17mm 热量
    // telemetry.heat_42mm：42mm 热量
}
if (telemetry.shot_available) {
    // telemetry.initial_speed_mps：最近一次有效实测初速度，m/s
    // telemetry.shot_age_ms：距离这次测速接收已过多少毫秒
    // telemetry.shooter_number：1 为 17mm；3 为 42mm
    // telemetry.launching_frequency_hz：发射频率，Hz
}
```

- `status_valid`：收到过状态包，且最后一次更新不超过 1000ms。
- `heat_valid`：收到过能量/热量包，且最后一次更新不超过 500ms。比较热量与上限时应同时检查 `status_valid`。
- 周期数据过期只撤销有效标志，保留旧值供诊断；业务不能忽略标志直接当作实时数据。
- `shot_available`：收到过合法机构编号、非负有限速度的测速包。测速按事件更新，停止发射后保留最后值，不因超过 500ms 就归零。`shot_age_ms` 表示接收年龄，不是裁判系统提供的弹丸发射时间戳。
- 从未接收的数据年龄为 `UINT32_MAX`。更换机器人 ID 后清空热量和测速缓存；同一 ID 断线时测速仍作为历史值保留。
- 裁判遥测的 `power_valid` 恒为 0，`chassis_power_w` 为 NaN。绘图任务另行读取底盘限流后的模型估计，以 `EST` 标记显示估计功率/裁判上限；该显示不会更改裁判遥测的实测功率有效性。
- 旧 `get_chassis_power_and_buffer()` 保留签名，功率输出为 NaN、缓冲输出为最后值。旧热量/功率上限 getter 保留，但没有有效标志，新逻辑使用快照接口。

如串口输出 float，整型字段需要显式转为 `double` 才能用 `%f`；不要把调试文本发送到裁判系统 USART6。示例仅用于已有独立调试串口，并应低频打印：

```c
printf("limit=%uW buffer=%uJ heat=%u speed=%.2fm/s age=%lums\r\n",
       (unsigned)telemetry.chassis_power_limit_w,
       (unsigned)telemetry.buffer_energy_j,
       (unsigned)telemetry.heat_17mm,
       (double)telemetry.initial_speed_mps,
       (unsigned long)telemetry.shot_age_ms);
```

## 验证与实机检查

`tests/referee/run.ps1` 使用独立字节数组和真实 CRC 实现验证新版偏移、所有状态帧切分点、连包、旧长度拒收、CRC 错误、缓存边界、有效期、测速保留、身份切换和 tick 回绕。`tests/ui/run.ps1` 验证 UI 热量有效且功率不可用时的快照，以及原有绘图和串口发送行为。

上电连接裁判系统后，在调试器观察 `robot_state`、`power_heat_data_t`、`shoot_data_t` 或读取快照。未发射时 `shot_available=0` 是正常现象；发射后的有效 `0x0207` 才提供初速度。电脑测试和 Keil 编译不能替代真实 USART6 收包与操作手客户端验证。


## 2026-10-08 USART6 接收驱动修复与排障

已复现的缺陷：原驱动只在 IDLE 中断中交付当前 DMA 缓冲区，未启用/处理 DMA 传输完成中断。DMA 收满 512 字节时硬件自动切换 CT，若随后再收到 3 字节才出现 IDLE，原代码只交付最后 3 字节，漏掉前 512 字节。单次小包测试无法覆盖这一问题。

现在由任务轮询 DMA2_Stream1 的 `CT/NDTR` 写入位置，逐段复制到 FIFO；DMA 满缓冲中断只清标志并计数，USART6 IDLE 中断只清标志并计数，不再在中断中修改 NDTR/CT。这样短帧即使没有 IDLE 中断也会在任务下一次 10ms 周期被取走，同时避免两个中断同时搬运数据造成重复或漏收。初始化清除旧标志并复位轮询游标。当前版本参考正常通信工程，不启用 UART EIE；UART ORE/FE/NE/PE 在 IDLE 中记录和清除，不重置 DMA。仅 DMA 错误或 DMA EN/DMAR 意外关闭时重启接收，详见末节。需要重启时会放弃当前未完成的 DMA 数据，后续由 CRC 同步；不能保证已经损坏的帧不丢失。

RX 初始化不再更改 TX DMA 状态，避免接收恢复打断 UI 发送。已关闭 `shoot_control_loop()` 中原先每周期执行的 printf；该函数运行在高优先级 gimbal_task 中，`main.c` 的 fputc 通过 USART1 阻塞逐字节发送，原实现可能卡住云台任务并阻塞普通优先级裁判任务。需要调试时定义 `SHOOT_DEBUG_PRINT=1` 仅作短时验证，正式运行保持默认 0。

### 下载后在 Keil Watch 观察

| 变量 | 含义与定位方法 |
| --- | --- |
| `referee_task_handle` | 应非 NULL，否则裁判任务未创建成功 |
| `referee_rx_debug.started` | 应为 1，说明裁判任务已执行接收初始化 |
| `referee_rx_debug.task_loops` | 应持续增长；停住则检查任务调度、异常或栈 |
| `referee_rx_debug.rx_bytes` | DMA 中已被驱动取出尝试入队的字节数；增长表明驱动拿到了数据，不保证有效帧 |
| `referee_rx_debug.idle_events` / `dma_full_events` | 分别为空闲事件与收满事件；短帧场景 full 可以一直为 0 |
| `referee_rx_debug.uart_error_events` / `last_uart_error` | UART 错误事件数及最后错误位，ORE=0x08、FE=0x02、NE=0x04、PE=0x01 |
| `referee_rx_debug.dma_error_events` / `last_dma_error` | DMA 错误事件数及 DMA2 Stream1 的最后错误位 |
| `referee_rx_debug.restart_count` | 接收错误或意外停止后的重启次数；若持续快速增加，进一步检查错误位 |
| `referee_rx_debug.fifo_drop_bytes` | FIFO 满后丢掉的字节数，正常应为 0；增长需检查任务是否及时运行 |
| `referee_parser_debug.input_bytes` | 真正进入任务解包器的字节数；接收计数增长而它不增长说明任务未及时消费 FIFO |
| `referee_parser_debug.valid_frames` | 整帧 CRC8/CRC16 验证通过数，包括未使用命令 |
| `referee_parser_debug.crc8_errors` / `crc16_errors` | 候选帧校验失败次数；增长不代表 GPIO 完全没收到信号 |
| `referee_parser_debug.target_length_errors` | 0x0201/0x0202/0x0207 长度不符次数；增长时核对裁判固件实际协议版本 |
| `referee_parser_debug.last_cmd_id` / `last_payload_length` | 最近完整且 CRC 通过的命令与载荷长度，可用于核对串口内容 |
| `referee_parser_debug.status_frames` / `heat_frames` / `shot_frames` | 三类目标数据实际接受次数；停射时 shot 不增长属于正常 |
| `robot_state.robot_id` | 已解析出的机器人身份；未获得新鲜且合法的步兵 ID 时 UI 会主动不发送 |

若 `started=1`、`task_loops` 增长而 `rx_bytes=0`，观察 `huart6.hdmarx->Instance->NDTR` 是否从 512 变化，以及 DMA2 Stream1 的 EN/DBM/CT。NDTR 变化而 `rx_bytes` 不增长，检查任务是否真正调用轮询函数；NDTR 不变化时检查 DMA 外设请求、实际使用的串口和波形参数。`idle_events` 和 `dma_full_events` 只是辅助计数，不能单独作为收包条件。

调试串口与裁判串口分别为：USART1 TX=PA9（printf），USART6 TX=PG14/RX=PG9（裁判/UI）。向裁判串口发送普通文本不会更新裁判数据，必须使用带合法帧头、CRC8、CRC16 的协议帧。若 CRC 正常但目标长度错误，不要删除长度校验；先确认实际裁判固件是否使用所提供的 2026 V2.0.0。

### 软件验证范围

执行 `tests/referee/run.ps1` 会运行协议与驱动测试。驱动测试编译真实的 user_usart/referee_task/FIFO/CRC/referee 实现，仅用寄存器模型替代 STM32 硬件；覆盖满缓冲、两种中断顺序、无 IDLE 的满块、UART/DMA 错误恢复、FIFO 满、DMA 意外停止和最终遥测更新。它不能替代实际中断时序、DMA 总线访问及接线端波形验证。Keil 全量编译通过并不代表已经在板上确认通信恢复。

## 2026-10-09 单独 NE 不再重启 DMA（排查历史，已由末节替代）

实机截图中 `uart_error_events=restart_count=0x61C`、`last_uart_error=0x04`，而 `rx_bytes=8`；用户确认错误计数持续增长。NE 是 USART 噪声检测标志。原驱动对每次 NE 重新设置 NDTR/CT 并复位交付游标，会丢掉任务尚未取出的整段数据。它是软件额外丢包的原因，但不能据此断言 NE 本身由软件产生。

当前处理：单独 NE 仍累计错误计数并执行 SR/DR 清标志序列，但不重置 DMA 或轮询游标；数据继续走原来的 CRC8/CRC16 校验。NE 与 ORE/FE/PE 同时出现仍执行原有重启策略。没有关闭噪声检测，也没有放宽协议校验。清标志和继续 DMA 不能保证挽回噪声损坏的字节；需要后续合法帧重新同步。

回归测试模拟每个字节都伴随 NE，包含中途轮询和 NE/IDLE 同时出现，验证完整帧只交付一次；另验证损坏帧被 CRC16 拒绝、后续正常帧可以解析，以及 NE 伴随其他错误仍恢复接收。测试在修复前因未解析到完整帧失败，修复后通过。寄存器模型不能模拟真实波形、采样或 SR/DR 与 DMA 的总线竞争。

重新编译下载后，连续运行并比较计数增量：单独 NE 下 `uart_error_events` 可以继续增长，`restart_count` 不应随之增长；`rx_bytes`、`input_bytes` 应开始增长，`valid_frames` 增长才说明收到协议有效帧。若只有字节数增长而有效帧仍为 0，需继续核实实际时钟、输入波形和原始数据；不能宣布通信已修好。若重启仍增长，检查最新错误是否已包含 ORE/FE/PE 或 DMA 错误。

## 2026-10-09 对照正常通信工程：UART 错误在 IDLE 中清除

参考路径：`C:/Users/ggg/Desktop/hero.zip/最终版/最终版_上裁判系统_初速度闭环`。已核实其 `MDK-ARM/U_RM_CM.uvprojx` 引用根目录 `Src` 和 `USER`，没有使用 `code` 或 `cmake` 内的副本。参考工程只读，未修改。

| 项目 | 对比结果 |
| --- | --- |
| USART6 格式 | 两者均为 115200、8N1、16 倍采样 |
| 引脚 | 两者均为 PG9 RX、PG14 TX、AF8 |
| 时钟 | 两者均配置 HSE 12MHz、PLLM=6、PLLN=168、PLLP=2、APB2=HCLK/2 |
| RX DMA | 两者均为 DMA2 Stream1 Channel5，地址递增、字节宽度、双缓冲 |
| FIFO、CRC、系统时钟源码 | 规范化换行后相同 |
| UART 错误处理 | 参考工程不启用 EIE，只在 IDLE 中读 SR/DR；本工程此前额外启用 EIE，并在 ORE/FE/PE 时重置 DMA |

最新实机截图仍有大量串口错误和重启，且没有有效帧。对比能确认软件处理方式不同，不能仅据此证明现场噪声的来源。修复将 UART 中断策略与参考工程对齐：初始化明确关闭 EIE，任务不再开启 EIE；无 IDLE 时不读 DR，IDLE 时记录当时的错误位并按 SR/DR 顺序清除，不重置 NDTR、CT 或交付游标。这样不会因尾部错误把前面已收到的完整帧一起丢弃。

现有任务轮询、DMA 满缓冲处理和 2026 协议解包保留，未整体覆盖为旧代码。DMA 错误及 EN/DMAR 意外关闭的恢复仍保留。CRC 不通过的数据仍丢弃。若 ORE 导致接收暂停，需等 IDLE 清除错误后继续；此次策略依赖裁判串口帧间空闲，连续无间隙且发生 ORE 的流不是本次实机验证结论。

回归用例先在原版本复现“合法帧后出现尾部错误，整个合法帧被重启丢弃”，修改后通过；还验证无 IDLE 不清接收标志、IDLE 清错不丢已有数据、多个错误同时出现不重置 DMA、坏帧拒收后恢复、DMA 错误和意外停止仍恢复。寄存器模型不能证明实机采样或清标志时序无误，必须重新下载验证。

下载后首先看 `huart6.Instance->CR3 & 1` 应为 0（EIE 关闭，DMAR 仍为 1）；随后看 `restart_count` 是否停止持续增加，以及 `valid_frames` 是否增长。`uart_error_events` 现在统计的是 IDLE 时观察到错误的次数，不能与之前逐次错误中断的数值直接比较。`last_uart_error` 仍只保存最近一次错误。若重启仍增加，剩余路径为 DMA 错误或 EN/DMAR 意外关闭；若字节持续增加但有效帧为 0，需获取原始字节流继续定位。
