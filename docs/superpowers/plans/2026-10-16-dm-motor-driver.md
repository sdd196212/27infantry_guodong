# 达妙 4340P/8009P 驱动实现计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在 STM32F407 经典 CAN 工程中提供可测试、可复用的 DM-J4340P-2EC 与 DM-J8009P-2EC 驱动。

**Architecture:** 以 `dm_motor_t` 保存型号、CAN ID、范围和反馈；纯编码/解码函数负责协议字段，HAL 包装函数负责标准 CAN 发送。驱动不注册接收回调，由调用方在现有回调中显式调用反馈解码。

**Tech Stack:** C99、STM32 HAL bxCAN、Keil ARMCC、MinGW 主机测试。

## Global Constraints

- 标准 CAN，8 字节 MIT 控制/反馈帧，1 Mbps。
- MIT 字段位宽固定为位置 16 位、速度 12 位、Kp 12 位、Kd 12 位、力矩 12 位。
- 默认映射范围为位置 ±12.5、速度 ±30、Kp 0…500、Kd 0…5、力矩 ±10；发送前裁剪。
- 不修改现有 `CAN_receive.c` 的回调路由和控制任务行为。

---

### Task 1: Add pure codec API and tests

**Files:**
- Create: `tests/dm_motor/stubs/stm32f4xx_hal.h`
- Create: `tests/dm_motor/test_dm_motor.c`
- Create: `tests/dm_motor/run.ps1`
- Create: `32_control/USER/Mydrivers/dm_motor.h`

**Interfaces:**
- Produces `dm_motor_model_t`, `dm_motor_limits_t`, `dm_motor_feedback_t`, `dm_motor_t` and pure conversion/codec declarations for Task 2.

- [ ] **Step 1: Write the failing test**

  Add assertions for default model limits, clipping, conversion endpoints, MIT packing at zero, special command payloads, feedback decoding, short-frame rejection, and HAL send failure.

- [ ] **Step 2: Run test to verify it fails**

  Run `powershell -ExecutionPolicy Bypass -File tests/dm_motor/run.ps1`.
  Expected: compilation fails because `dm_motor.h` and the implementation do not exist.

- [ ] **Step 3: Write the minimal public declarations**

  Define `DM_MOTOR_4340P`, `DM_MOTOR_8009P`, mode offsets `0x000/0x100/0x200`, a limits struct, feedback struct, motor instance struct and function prototypes. Keep HAL declarations behind the target header include so host tests can provide a stub.

- [ ] **Step 4: Run the test to verify it still fails for missing implementation**

  Run the same command and expect linker failures for the declared functions.

### Task 2: Implement codec and bxCAN transport

**Files:**
- Modify: `32_control/USER/Mydrivers/dm_motor.h`
- Create: `32_control/USER/Mydrivers/dm_motor.c`

**Interfaces:**
- Consumes the declarations and test vectors from Task 1.
- Produces working `dm_motor_init`, `dm_motor_set_limits`, `dm_motor_get_limits`, `dm_motor_enable`, `dm_motor_disable`, `dm_motor_save_zero`, `dm_motor_mit_control`, `dm_motor_position_speed_control`, `dm_motor_speed_control`, `dm_motor_decode_feedback`, `dm_float_to_uint`, and `dm_uint_to_float`.

- [ ] **Step 1: Implement model defaults and safe conversion helpers**

  Use a model switch for the two documented defaults, clamp floating inputs before conversion, reject invalid bit widths and invalid limits, and map endpoints to `[0, (1<<bits)-1]`.

- [ ] **Step 2: Implement feedback decoder**

  Require exactly 8 bytes, parse ID/error and packed 16/12/12 fields, decode with the instance limits, and store MOS/rotor temperatures.

- [ ] **Step 3: Implement transmit frame builders**

  Build MIT, position-speed, speed, enable, disable and save-zero payloads with standard IDs, `CAN_ID_STD`, `CAN_RTR_DATA`, correct DLC, and `HAL_CAN_AddTxMessage` status propagation.

- [ ] **Step 4: Run focused tests**

  Run `powershell -ExecutionPolicy Bypass -File tests/dm_motor/run.ps1`.
  Expected: all codec, payload, feedback and error-path assertions pass with `-Wall -Wextra -Werror`.

### Task 3: Integrate source into Keil project and run regressions

**Files:**
- Modify: `32_control/MDK-ARM/U_RM_CM.uvprojx`
- Modify: `tests/dm_motor/run.ps1` if compiler include paths need correction.

**Interfaces:**
- Consumes the complete driver from Task 2.
- Produces a Keil project source entry under the dedicated `Mydrivers` group without changing generated HAL files.

- [ ] **Step 1: Add `dm_motor.c` to the `Mydrivers` group**

  Insert a source entry with `FilePath>../USER/Mydrivers/dm_motor.c</FilePath>` in the dedicated Mydrivers group.

- [ ] **Step 2: Validate project references and existing tests**

  Parse the XML and verify the file exists; run the new driver test and existing `tests/can/run.ps1`, `tests/power/run.ps1`, `tests/shoot/run.ps1`, `tests/referee/run.ps1`, `tests/ui/run.ps1`, and `tests/supercap/run.ps1`.

- [ ] **Step 3: Review the final diff**

  Run `git diff --check` and inspect the changed file list, keeping unrelated existing working-tree changes untouched.
