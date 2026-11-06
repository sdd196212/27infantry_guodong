$ErrorActionPreference = 'Stop'
$shootRoot = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$shootCurrentExe = Join-Path $env:TEMP '27infantry-shoot-current-tests.exe'
$shootHeatExe = Join-Path $env:TEMP '27infantry-shoot-current-heat-tests.exe'
$shootCompiler = 'D:\clion\CLion 2025.2.4\bin\mingw\bin\gcc.exe'
Push-Location $shootRoot
try {
  & $shootCompiler -std=c99 -Wall -Wextra -Werror -Wno-unused-function -Wno-unused-parameter -DSHOOT_DEBUG_PRINT=0 -D__packed= -D__weak= -I tests/shoot/stubs -I 32_control/USER/task -I 32_control/USER/algorithm -I 32_control/USER -I 32_control/USER/Mydrivers tests/shoot/test_current_count.c 32_control/USER/task/shoot.c 32_control/USER/task/shoot_heat_control.c 32_control/USER/task/CAN_receive.c 32_control/USER/task/supercap.c 32_control/USER/algorithm/pid.c 32_control/USER/task/detect_task.c -lm -o $shootCurrentExe
  if ($LASTEXITCODE -ne 0) { throw 'Current-count test compilation failed' }
  & $shootCurrentExe
  if ($LASTEXITCODE -ne 0) { throw 'Current-count tests failed' }
  & $shootCompiler -std=c99 -Wall -Wextra -Werror -I 32_control/USER/task tests/shoot/test_heat_control.c 32_control/USER/task/shoot_heat_control.c -lm -o $shootHeatExe
  if ($LASTEXITCODE -ne 0) { throw 'Heat test compilation failed' }
  & $shootHeatExe
  if ($LASTEXITCODE -ne 0) { throw 'Heat tests failed' }
} finally { Pop-Location }
