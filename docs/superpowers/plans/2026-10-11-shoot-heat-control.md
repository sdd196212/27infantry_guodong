# Shoot Heat Control Implementation Plan

> **For agentic workers:** Implement task-by-task with tests first.

**Goal:** Add referee-driven muzzle heat control to the existing shooting state machine.

**Architecture:** A pure `shoot_heat_control` module computes permission, phase, and positive trigger speed from a referee snapshot and monotonic millisecond time. `shoot.c` remains responsible for input arbitration, micro-switch counting, motor direction, and CAN output.

**Tech Stack:** C99-compatible embedded C, existing host PowerShell test runners, Keil ARMCC-compatible headers.

## Global Constraints

- Preserve existing shoot states, CAN IDs, motor directions, friction control, and jam reversal.
- Never treat stale referee telemetry as permission for high-rate firing.
- Do not divide by zero or allow NaN/negative outputs.

### Task 1: Pure heat controller

**Files:** Create `32_control/USER/task/shoot_heat_control.h`, `32_control/USER/task/shoot_heat_control.c`; create `tests/shoot/test_heat_control.c`; modify `tests/shoot/run.ps1`.

- [ ] Write failing tests for valid telemetry, stale/zero-limit blocking, high-rate then stable phase, zero cooling, and speed limits.
- [ ] Run the heat test and confirm expected failures because the module is absent.
- [ ] Implement the snapshot/config/output structs and deterministic update/reset functions.
- [ ] Run the focused test and then the full shoot runner.

### Task 2: Integrate with shoot state machine

**Files:** Modify `32_control/USER/task/shoot.h` and `32_control/USER/task/shoot.c`; modify `tests/shoot/test_shoot.c` if needed.

- [ ] Add configurable heat constants and controller state to `shoot_control_t`.
- [ ] Feed `referee_get_telemetry()` into the controller before selecting trigger speed.
- [ ] Reset heat control when entering stop/powerless or when no fire request exists.
- [ ] Preserve single/burst completion and reverse behavior while gating new trigger activation.
- [ ] Add integration assertions and run shoot tests.

### Task 3: Full validation

- [ ] Run power, UI, referee, and shoot test runners.
- [ ] Check diff for generated Keil files and compile the isolated Keil project if the toolchain is available.
