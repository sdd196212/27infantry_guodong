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
- `power_valid` 恒为 0，`chassis_power_w` 为 NaN。UI 功率条显示灰色空条，热量条照常工作。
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
