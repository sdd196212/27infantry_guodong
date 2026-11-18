# Yaw SMC controller design

**Goal:** Add a selectable sliding-mode controller for the yaw absolute-angle gyro mode while preserving the existing PID cascade as the default.

## Scope

The feature applies only to `GIMBAL_MOTOR_GYRO` on yaw. Encoder mode, RAW mode, pitch control, remote mode selection, CAN sign handling, and the existing angle target generation remain unchanged. The switch is compile-time in `gimbal_task.h`; runtime input does not select the algorithm.

## Controller boundary

The current yaw absolute-angle path computes a speed target with the outer angle PID, then computes current with the inner speed PID. SMC replaces both stages for yaw gyro mode and writes its current output to `current_set` and `given_current`. The existing `YAW_TURN` conversion and `CAN_cmd_gimbal()` final current clamp remain the only output-direction and hardware-limit layers.

The upstream implementation is C++ and expects degrees and degrees per second. The STM32 project uses C/ARMCC and stores angle and gyro feedback in radians and radians per second, so the port is a C module. The adapter converts radian inputs to degrees before calculation and converts the target back only at the call boundary; SMC output remains in the source current unit.

## State and safety

The C module owns `ref`, previous reference, and previous derivative state. `smc_yaw_reset()` clears all state and output. It is called on initialization, when leaving yaw gyro mode, when switching algorithms, and when the DBUS/motor path is unavailable. The controller validates finite inputs and clamps output to `SMC_YAW_U_MAX` before the existing `int16_t` CAN path.

The reference implementation's `C=20`, `K=120`, `J=0.8`, `epsilon=0.5`, `error_eps=0.001`, and `u_max=25000` are exposed as macros. A macro `GIMBAL_YAW_CONTROL_ALGORITHM` defaults to `GIMBAL_YAW_CONTROL_PID`; selecting `GIMBAL_YAW_CONTROL_SMC` enables the new path.

## Verification

Native tests exercise zero error, sign of position and damping terms, saturation, finite-input rejection, reset behavior, and the selected control path. The Keil build must complete with zero errors. No hardware flashing is part of this change.
