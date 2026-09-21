# Shoot State Machine Implementation Plan

**Goal:** 实现已确认的 RoboMaster 四态与微动开关计数，保留 CAN/PID 接口。

**Architecture:** `shoot_state` 为主状态，`fire_mode` 为键鼠子状态；先命令仲裁再生成电机目标。单发周期使用消抖微动开关确认，角度仅留作兼容诊断。每次周期进入时重置堵转/计数资格，状态0直接零电流，状态1零速制动。

**Tech Stack:** C99，STM32 HAL/FreeRTOS，MinGW 主机测试，Keil ARMCC 5。

## 约束

- 公共函数签名和电机 CAN ID/方向不变。
- 主状态优先级 0 > 1 > 2 > 3，STOP 接受之后的新启动指令。
- 不更改底盘/云台行为，不恢复暂停前的发弹任务。

## 任务与验证顺序

- [ ] 在 `tests/shoot/test_shoot.c` 添加 CAN 电机反馈适配器及行为测试。先用已有字段和 CAN 输出断言观察失败（右杆下档 Q 不得启动、右键第三次有效松开后零速、按下开关仍允许拨弹）。
- [ ] 在 `shoot.h` 加入明确数值的 `shoot_state_e`、`shoot_fire_mode_e`、剩余计数/超时诊断和时间常量，保留旧接口。
- [ ] 在 `shoot.c` 实现优先级、边沿输入、消抖、计数及反转抑制。停止/失联清除所有任务；静止时不得保留积分驱动力。
- [ ] 运行 `tests/shoot/run.ps1`，失败时只修复相应分支；保留检测任务回归。
- [ ] 运行原 CAN 测试。复制 `32_control` 到当前工作区临时目录，运行 `UV4.exe -r ... -t U_RM_CM -o ... -j0`；保存新 HEX 和日志。
- [ ] 更新测试 README，`git diff --check`，检查实际源码及接口引用，记录硬件验证限制。

源码改动在已授权工程内完成；本轮不要求提交或推送。
