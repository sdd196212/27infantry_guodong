# CAN host tests

These tests compile the production CAN_receive.c with a minimal HAL boundary adapter. They verify bus routing, literal CAN frame IDs, signed current serialization, reserved slot clearing, zero-current commands and feedback mapping for all nine motors. They do not test physical CAN wiring, arbitration or timing.

From the repository root in PowerShell, use a complete MinGW GCC installation (or replace the compiler path):

```powershell
& ./tests/can/run.ps1
```

The gimbal protocol keeps its existing DLC of 6 and slots: yaw at bytes 0-1 on CAN1, pitch at bytes 2-3 on CAN2. Other slots are zero. Friction/trigger payload order is preserved exactly; this change only moves that frame to CAN2.

The runner also compiles supercap.c and verifies Plus CAN1 TX0x001/RX0x100, payload scaling, rejection of wrong buses/frame types/lengths and HAL failures. Run tests/supercap/run.ps1 for heartbeat and timeout behavior, and tests/power/run.ps1 for extra-budget integration.

Since the pitch axis moved to a Damiao DM-J4340P, the runner also checks that an 8-byte standard frame with ID 0x22 on CAN2 is forwarded to `dm_gimbal_pitch_feedback()` and refreshes `PITCH_GIMBAL_MOTOR_TOE`, while the same ID on CAN1 or a non-8-byte frame is ignored. The motor side of that path is covered by tests/dm_pitch.

Verified 2026-09-18: old implementation fails 13 assertions; updated implementation passes all tests. Keil ARMCC 5 full rebuild passes with 0 errors and 21 warnings, identical to the original warning set.
