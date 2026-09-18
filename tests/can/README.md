# CAN host tests

These tests compile the production CAN_receive.c with a minimal HAL boundary adapter. They verify bus routing, literal CAN frame IDs, signed current serialization, reserved slot clearing, zero-current commands and feedback mapping for all nine motors. They do not test physical CAN wiring, arbitration or timing.

From the repository root in PowerShell, use a complete MinGW GCC installation (or replace the compiler path):

```powershell
$canTestExe = Join-Path $env:TEMP '27infantry-can-tests.exe'
& 'D:\clion\CLion 2025.2.4\bin\mingw\bin\gcc.exe' -std=c99 -Wall -Wextra -Werror -I tests/can/stubs -I 32_control/USER/task tests/can/test_can.c 32_control/USER/task/CAN_receive.c -o $canTestExe
if ($LASTEXITCODE -ne 0) { throw 'CAN test compilation failed' }
& $canTestExe
if ($LASTEXITCODE -ne 0) { throw 'CAN tests failed' }
```

The gimbal protocol keeps its existing DLC of 6 and slots: yaw at bytes 0-1 on CAN1, pitch at bytes 2-3 on CAN2. Other slots are zero. Friction/trigger payload order is preserved exactly; this change only moves that frame to CAN2.

Verified 2026-09-18: old implementation fails 13 assertions; updated implementation passes all tests. Keil ARMCC 5 full rebuild passes with 0 errors and 21 warnings, identical to the original warning set.
