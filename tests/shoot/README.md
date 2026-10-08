# Shooting state-machine and startup/stop regression tests

Compile the actual shoot.c, CAN_receive.c, pid.c, detect_task.c and freertos.c with host-side GPIO, CAN and RTOS adapters. The RTOS adapter records real thread registration and runs the real detector loop with a synthetic clock. CAN serialization and PID calculations remain production code.

Coverage: four-state transitions; Q/E and mouse edge handling; single, three-round and continuous firing; debounced loaded/released switch counting; stall reverse suppression; staying active beyond 70 seconds without switch events; stopping on new commands or remote loss; startup/STOP output safety; and detector registration.

2026-09-23: removed the automatic 3000 ms stop from keyboard/mouse mode. Single and three-round requests now wait for real switch cycles even after a long delay. Continuous/debug modes remain active without switch events. Recovery pulses and explicit stops still work. Legacy timeout fields are retained for compatibility and are no longer set by the controller.

2026-09-23 RPM cleanup: targets and CAN feedback now use motor rotor RPM (before any gearbox). Fixed targets are +6493.354/-6493.354 RPM for the friction wheels and -1375.099 RPM for the feeder; recovery reverses the feeder target. Regression tests compare CAN currents against the original scaled-unit PID over startup saturation, changing feedback, and STOP braking (at most one current-command count difference). Stall boundary tests check 343/344 RPM and the original 700/600 ms recovery timing. Redundant speed bounds/scaling are removed; PID current limits remain.

Burst speed update: `TRIGGER_BURST_SPEED_RPM` sets three-round forward feeding to -3000 RPM. Normal feeding/debug use `TRIGGER_SPEED_RPM`; recovery always uses its opposite, then restores the burst target. Tests cover three switch cycles, recovery and subsequent single/continuous/debug speeds. RPM equivalence tests use the current configured gains and targets so deliberate tuning does not invalidate the unit-conversion regression.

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
