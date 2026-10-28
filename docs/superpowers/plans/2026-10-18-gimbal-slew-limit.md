# 云台输出斜率限制（移植 YAW_LQR torque_slew）

**目标：** 把 `YAW_LQR_Controller/yaw_auto_lqr_eso_controller.c` 里的力矩斜率限制移植到
`27infantry_guodong` 云台输出上，pitch 达妙力矩和 yaw 6020 电流各用一个独立限幅器。

## 原实现

`YawAutoLqrEso_Calc()` 末尾：

```c
max_delta = torque_slew_rate_nm_s * dt_s;
tau_cmd = clamp(tau_cmd, tau_cmd_last_nm - max_delta, tau_cmd_last_nm + max_delta);
tau_cmd_last_nm = tau_cmd;
```

即每周期命令最多变化 `rate * dt`，`rate <= 0` 或 `dt <= 0` 时不限制。

## 新模块

`32_control/USER/algorithm/slew_rate_limiter.c/.h`：

```c
typedef struct
{
  fp32 last;     // 上一周期输出
  fp32 max_rate; // 每秒最大变化量，<=0 不限制
  fp32 dt_s;     // 控制周期，单位 s
} slew_rate_limiter_t;

void slew_rate_limiter_init(slew_rate_limiter_t *limiter, fp32 max_rate, fp32 dt_s);
void slew_rate_limiter_reset(slew_rate_limiter_t *limiter, fp32 value);
fp32 slew_rate_limiter_update(slew_rate_limiter_t *limiter, fp32 target);
```

- `last` 初始为 0，第一个周期从 0 开始爬升。
- 目标为 NaN/Inf 时保持上一周期输出，不污染限制器。
- `max_rate <= 0` 或 `dt_s <= 0` 时直接透传目标值（等价于关闭限制）。

## 接入点

`gimbal_task.c` 在每次下发前调用：

| 输出 | 限制器 | 单位 | 默认斜率 |
| --- | --- | --- | --- |
| pitch 达妙力矩 | `pitch_torque_slew` | Nm/s | 100 Nm/s |
| yaw 6020 电流 | `yaw_current_slew` | 6020 电流单位/s | 300000 |

对应宏在 `gimbal_task.h`：

```c
#define GIMBAL_PITCH_TORQUE_SLEW_ENABLE 1
#define GIMBAL_PITCH_TORQUE_SLEW_RATE_NM_S 100.0f
#define GIMBAL_YAW_CURRENT_SLEW_ENABLE 1
#define GIMBAL_YAW_CURRENT_SLEW_RATE 300000.0f
```

- 周期取 `GIMBAL_CONTROL_TIME`（1ms），即 pitch 每周期最多变化 0.1Nm，
  yaw 每周期最多变化 300 个电流单位。
- 遥控器掉线、输出强制归零时调用 `slew_rate_limiter_reset(..., 0)`，
  恢复后从 0 开始重新爬升，避免恢复瞬间阶跃。
- 校准步的 ±0.8Nm 同样经过斜率限制（0.8Nm 约 8ms 到位），不影响堵转判断。

## 调参建议

- pitch：100 Nm/s 约 15ms 到 1.5Nm 满力矩。响应偏慢就调大，
  机械冲击/抖动明显就调小。
- yaw：300000 单位/s 约 100ms 到满量程 30000。竞技响应优先可以调到
  600000~1000000（约 30~50ms 满量程）。
- 单独关闭某个轴：把对应 `*_SLEW_ENABLE` 置 0，或把 rate 改成 0。
- 注意这里限制的是“每周期变化量”，如果控制周期变化（`GIMBAL_CONTROL_TIME`）
  需要同步调整 rate。

## 测试

- 新增 `tests/slew_rate`：每周期最大变化量、到达保持、反向、关闭限制、reset、
  NaN/Inf 保护、空指针透传。
- 原有主机测试（dm_pitch、can、shoot、referee、power、supercap、imu_axis、ui、dm_motor）
  保持通过。
