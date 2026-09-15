# Copilot Instructions for rm2025-infantry/32_control

## 项目架构概览
- 本项目为嵌入式控制系统，主要面向 STM32F407 微控制器，采用 C 语言开发。
- 主要功能模块分布在 `USER/`、`U_RM_CM/`、`RTE/` 等目录，涉及底层驱动、中间件、任务调度、外设控制等。
- 各模块通过头文件和全局结构体进行数据交互，常见的 FreeRTOS 任务和事件机制用于多线程调度。

## 关键开发流程
- **编译/烧录**：通常通过 Keil MDK 工具链（`.uvprojx` 工程文件），或运行批处理脚本（如 `U_RM_CM.BAT`）。
- **调试**：使用 JLink 相关配置（如 `JLinkSettings.ini`、`JLinkLog.txt`），配合 Keil 或 JLink 工具进行在线调试。
- **启动文件**：`startup_stm32f407xx.s` 为启动汇编，初始化 MCU。

## 项目约定与模式
- 所有硬件相关代码集中在 `USER/` 目录，按功能模块（如 `buzzer.c`、`can.c`、`led.c`）拆分。
- 任务调度与中间件实现多采用 FreeRTOS 相关 API（如 `cmsis_os.c`、`croutine.c`、`event_groups.c`）。
- 头文件命名与源文件保持一致，接口函数多以模块名为前缀（如 `buzzer_init()`、`can_receive()`）。
- 重要结构体和全局变量集中定义在 `USER/common.h` 或各自模块头文件。
- 外部依赖如传感器驱动（`bmi088_driver.c`、`ist8310_driver.c`）有独立中间件层。

## 典型数据流与交互
- 各任务通过队列、事件组、信号量等 FreeRTOS 机制进行通信。
- 传感器数据采集后经中间件处理，最终由主控任务（如 `main.c`、`chassis_task.c`）调度。
- CAN 通信、串口通信等外设由专用模块负责，数据通过回调或中断方式传递。

## 重要文件/目录参考
- `USER/`：主要功能模块与硬件驱动
- `U_RM_CM/`：编译生成的中间文件
- `RTE/`：Keil RTE 配置相关
- `startup_stm32f407xx.s`：MCU 启动代码
- `U_RM_CM.uvprojx`：Keil 工程文件
- `U_RM_CM.BAT`：批处理脚本，常用于自动化编译/烧录

## 示例模式
- 新增硬件模块时，建议仿照 `USER/led.c`、`USER/buzzer.c` 的结构，包含初始化、控制、状态查询等接口。
- 任务创建与调度参考 `USER/main.c`、`USER/chassis_task.c`，采用 FreeRTOS API。

---
如需补充特殊约定、构建流程或模块说明，请在此文件继续完善。
