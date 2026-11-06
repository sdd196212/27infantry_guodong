$ErrorActionPreference = 'Stop'
$chassisRoot = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$chassisExe = Join-Path $env:TEMP '27infantry-chassis-spin-tests.exe'
Push-Location $chassisRoot
try {
  & 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe' -std=c99 -Wall -Wextra -Werror -Wno-old-style-declaration -Wno-unused-function -Wno-unused-parameter -Wno-unused-but-set-variable -D__packed= -include tests/chassis/stubs/arm_math.h -I tests/chassis/stubs -I 32_control/USER/task -I 32_control/USER/algorithm -I 32_control/USER tests/chassis/test_spin.c 32_control/USER/task/chassis_behaviour.c 32_control/USER/algorithm/user_lib.c 32_control/USER/algorithm/pid.c -lm -o $chassisExe
  if ($LASTEXITCODE -ne 0) { throw 'Chassis spin test compilation failed' }
  & $chassisExe
  if ($LASTEXITCODE -ne 0) { throw 'Chassis spin tests failed' }
} finally { Pop-Location }
