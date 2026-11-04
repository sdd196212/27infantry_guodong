$ErrorActionPreference='Stop'
$canInitRoot=(Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$canInitExe=Join-Path $env:TEMP '27infantry-can-init-tests.exe'
Push-Location $canInitRoot
try {
  & 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe' -std=c99 -Wall -Wextra -Werror -ftrivial-auto-var-init=pattern -D__USER_C_H -include tests/can_init/stubs/can.h -I tests/can_init/stubs -I 32_control/USER -I 32_control/USER/task tests/can_init/test_can_init.c 32_control/USER/user_can.c -o $canInitExe
  if($LASTEXITCODE -ne 0) { throw 'CAN initialization compilation failed' }
  & $canInitExe
  if($LASTEXITCODE -ne 0) { throw 'CAN initialization tests failed' }
} finally { Pop-Location }
