# Shooting startup/stop regression tests

Compile the actual shoot.c, CAN_receive.c, pid.c, detect_task.c and freertos.c with host-side GPIO, CAN and RTOS adapters. The RTOS adapter records real thread registration and runs the real detector loop with a synthetic clock. CAN serialization and PID calculations remain production code.

Coverage: startup/STOP zero-current output; residual PID integral cleared; manual enable still produces drive current; remote loss exits firing mode; stopped outputs remain zero when motor feedback is absent; detector thread is registered; missing remote stays offline; valid periodic feedback brings devices online using their indexed thresholds.

From the repository root in PowerShell:

```powershell
$shootTestExe = Join-Path $env:TEMP '27infantry-shoot-tests.exe'
& 'D:\clion\CLion 2025.2.4\bin\mingw\bin\gcc.exe' -std=c99 -Wall -Wextra -Werror -Wno-unused-function -Wno-unused-parameter -D__packed= -D__weak= -I tests/shoot/stubs -I 32_control/USER/task -I 32_control/USER/algorithm -I 32_control/USER tests/shoot/test_shoot.c 32_control/USER/task/shoot.c 32_control/USER/task/CAN_receive.c 32_control/USER/algorithm/pid.c 32_control/USER/task/detect_task.c 32_control/Src/freertos.c -lm -o $shootTestExe
if ($LASTEXITCODE -ne 0) { throw 'Shoot test compilation failed' }
& $shootTestExe
if ($LASTEXITCODE -ne 0) { throw 'Shoot tests failed' }
```

The two suppressed warnings are existing unused production functions/RTOS parameters. Peripheral register details and real scheduler timing are not simulated. Hardware validation remains necessary.

Before repair, STOP produced (-16000, -16000, -4); missing remote reported online because no detector task existed. After repair, STOP produces (0, 0, 0), detector registration is present and remote absence reports an error. Full Keil build passes: 0 errors, 21 existing warnings.
