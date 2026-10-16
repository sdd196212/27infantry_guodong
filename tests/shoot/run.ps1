$ErrorActionPreference = 'Stop'
$shootRoot = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$shootTestExe = Join-Path $env:TEMP '27infantry-shoot-state-tests.exe'
Push-Location $shootRoot
try {
  $heatTestExe = Join-Path $env:TEMP '27infantry-shoot-heat-tests.exe'
  & 'D:\clion\CLion 2025.2.4\bin\mingw\bin\gcc.exe' -std=c99 -Wall -Wextra -Werror -I 32_control/USER/task tests/shoot/test_heat_control.c 32_control/USER/task/shoot_heat_control.c -lm -o $heatTestExe
  if ($LASTEXITCODE -ne 0) { throw 'Shoot heat test compilation failed' }
  & $heatTestExe
  if ($LASTEXITCODE -ne 0) { throw 'Shoot heat tests failed' }
  & 'D:\clion\CLion 2025.2.4\bin\mingw\bin\gcc.exe' -std=c99 -Wall -Wextra -Werror -Wno-unused-function -Wno-unused-parameter -D__packed= -D__weak= -I tests/shoot/stubs -I 32_control/USER/task -I 32_control/USER/algorithm -I 32_control/USER tests/shoot/test_shoot.c 32_control/USER/task/shoot.c 32_control/USER/task/shoot_heat_control.c 32_control/USER/task/CAN_receive.c 32_control/USER/task/supercap.c 32_control/USER/algorithm/pid.c 32_control/USER/task/detect_task.c 32_control/Src/freertos.c -lm -o $shootTestExe
  if ($LASTEXITCODE -ne 0) { throw 'Shoot test compilation failed' }
  & $shootTestExe
  if ($LASTEXITCODE -ne 0) { throw 'Shoot tests failed' }
} finally { Pop-Location }
