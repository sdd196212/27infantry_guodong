> SUPERSEDED FOR ANGLE SEMANTICS AND RX CRC ORDER: the user supplied the working
> Downloads/driver implementation after hardware testing. Current behavior uses
> relative yaw/pitch errors and accepts both CRC byte orders. See
> ../../jetson-feedforward.md (spec/plan text below is historical).

# Jetson Feedforward Implementation Plan

> **For agentic workers:** Execute inline, task by task; the user authorized implementation in this chat. No available executing-plans skill is installed.

**Goal:** Receive the current Jetson 22-byte command and use both velocity feedforwards safely.

**Architecture:** Keep the existing stream receiver and gimbal mode gates. Publish all four floats coherently, apply limited feedforward to PID and explicit SMC reference velocity, and retain manual controller behavior.

**Tech Stack:** STM32F407, ARMCC5/Keil, C99 host GCC and C++17 Jetson protocol harness, Python stdlib.

## Global Constraints

- Commands 22 bytes; feedback 16 bytes; float32 little endian; CRC HIGH BYTE FIRST.
- CRC 0xA001, init FFFF, xorout FFFF; exclude only the two CRC bytes.
- Absolute angles rad; corresponding velocities rad/s; same coordinates as feedback.
- Timeout 150 ms; preserve right-up gate and calibration/startup priority.
- Yaw target limits 3 rad/s, 30 rad/s2; pitch 1 rad/s, 10 rad/s2.
- No changes to Jetson reference source; no hardware flashing.

---

### Task 1: Protocol and CRC interoperability

Files: USER/task/usb_jetson.{c,h}, tests/test_jetson_protocol.cpp, tests/run_jetson_protocol.py.
Interface: usb_jetson_receive(data,length,now_ms), published yaw/yaw_vel/pitch/pitch_vel; unchanged feedback encoder.

- [x] Write test using real Jetson SendPacket/Append_CRC16_Check_Sum and MCU receiver; assert valid_frames becomes 1 for the captured literal 22-byte command.
- [x] Compile host test and observe rejection by old 14-byte parser.
- [x] Set RX_SIZE=22, parse offsets 2/6/10/14, check tail18/19 and CRC20/21; reject nonfinite fields before publication and retain stream recovery.
- [x] Assert every split boundary, concatenated frames, corrupted CRC/tail, NaN/infinity in each float, timeout/reset, feedback accepted by real Jetson CRC, and B4 C8 check vector.

### Task 2: Absolute targets and PID feedforward

Files: USER/task/gimbal_task.{c,h}, tests/test_jetson_gimbal.py, tests/test_switch_modes.py.
Interface: per-motor vision_rate_feedforward (rad/s), vision_rate_active; existing gimbal_jetson_control and PID control functions.

- [x] Replace obsolete relative-error fixtures with absolute angle fixtures and add real PID output assertions; observe failure on nonzero current attitude and missing feedforward.
- [x] Set desired targets directly from published absolute angles; retain angle target limiter. Slew feedforward toward gain*velocity with existing per-axis speed/acceleration bounds.
- [x] Clear active/rate fields at start of target selection and on failed gate; inhibit outward feedforward at pitch/yaw limits. Add feedforward before speed PID and clamp total speed.
- [x] Verify first-cycle 0.00003/0.00001 rad target steps, positive pitch, persistent targets, wraparound, gain0, saturation, timeout, lost tracking, reset, and all switch modes.

### Task 3: SMC reference velocity

Files: USER/task/smc_controller.{c,h}, USER/task/gimbal_task.c, tests/test_smc_follow.{c,py}.
Interface: smc_yaw_controller_tick_rate_rad(controller,angle,speed,target,target_rate,dt_s).

- [x] Write explicit-rate test: moving target with 0.2 rad/s explicit reference must use exactly 0.2 rad/s as dref, and nonzero speed error at zero position error must produce control.
- [x] Observe failing tests before implementation, then add common SMC calculation with explicit or differentiated reference velocity; preserve existing manual API.
- [x] Route active vision reference to new API and reset derivative history when reference mode changes. Preserve current limits and invalid-period reset.
- [x] Verify ddref, rad-to-degree conversion, deadband behavior, manual waveform integration, and transitions without acceleration kicks.

### Task 4: Firmware verification and delivery

Files: docs/jetson-feedforward.md; user-facing outputs report/patch.

- [x] Run protocol, gimbal, switch-mode and SMC regressions with complete CLion GCC toolchain.
- [x] Build MDK-ARM/U_RM_CM.uvprojx target U_RM_CM using installed Keil; inspect build diagnostics and fix introduced errors.
- [x] Review git diff, check whitespace, preserve preexisting changes, document protocol offsets/CRC discrepancy, tuning macros and remaining hardware verification.
- [x] Export change report and patch to chat outputs and summarize evidence without claiming hardware validation.

## Verification result

All four host regression commands passed (seven reported PASS groups). The complete Keil build passed with 0 errors and 9 warnings in unchanged files; the final incremental build after bounded yaw normalization passed with 0 errors and 0 warnings. The current HEX is exported to the chat outputs. No hardware flashing or runtime alignment test was performed.

The fixed-target convergence test exposed missing braking in the existing slew limiter; sqrt(2*a*distance) now bounds requested speed. A test using the real loop wrapper exposed a hang on a huge finite yaw; fmodf bounds the input before wrapping. Both failures were reproduced before their fixes.
