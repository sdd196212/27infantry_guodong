# USB Jetson observation link implementation plan

**Goal:** Implement the user-approved USB CDC transport and independent receive observation, without connecting host commands to actuators.
**Architecture:** A hardware-independent codec in `32_control/USER/task/usb_jetson.c/.h` handles fixed 14-byte RX and 16-byte TX. CDC owns a bounded byte queue and the in-flight TX copy. The existing USB task drains the queue, publishes diagnostics, and schedules feedback.
**Tech stack:** C99, STM32F407 USB CDC, FreeRTOS, ARMCC/Keil; native GCC tests.

## Constraints
- Preserve unrelated working-tree edits and separate UART1 behavior.
- RX floats are little-endian IEEE754; CRC16-USB is serialized high byte first.
- No received command updates the legacy auto-control structure. No automatic firing connection.
- Feedback is bench telemetry: native controller yaw/pitch in radians; speed is zero (unavailable). Coordinate alignment is not asserted.
- No firmware flashing. No Jetson source writes outside the workspace.

## Execution
- [x] Add native protocol tests using fixtures emitted by the supplied host packet/CRC code. Check all split positions, coalescing, corruption recovery, embedded markers, nonfinite values, timeout and tick wrap. Run before implementation to verify the missing behavior.
- [x] Implement `usb_jetson_init`, `usb_jetson_receive`, `usb_jetson_poll`, `usb_jetson_reset_stream`, `usb_jetson_encode_feedback` and independent `usb_jetson_rx` / `usb_jetson_debug` observables. Run codec tests.
- [x] Add CDC tests through real interface callbacks with only USB hardware/library calls stubbed. Exercise queue wrap/overflow, lifecycle reset, TX ownership/busy/unconfigured/null handling, and line coding.
- [x] Replace CDC receive accumulation with a bounded queue, stream generation, and `CDC_Read_FS`. Copy TX buffers under a short interrupt critical section. Implement line coding storage. Run CDC tests.
- [x] Integrate in `usb_task.c/.h`; keep USB text output suppressed; schedule at 10 ms; preserve UART1. Register the codec in `MDK-ARM/U_RM_CM.uvprojx`. Increase USB stack to 256 words for headroom.
- [x] Run native tests and full Keil build; inspect diffs. Write connection and watch-variable instructions in `docs/usb-jetson.md` including device-path configuration and unverified hardware limits.
