$ErrorActionPreference='Stop'
$canRoot=(Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$canExe=Join-Path $env:TEMP '27infantry-can-tests.exe'
Push-Location $canRoot
try {
    & 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe' -std=c99 -Wall -Wextra -Werror -I tests/can/stubs -I tests/ui/stubs -I 32_control/USER/task -I 32_control/USER/Mydrivers tests/can/test_can.c 32_control/USER/task/CAN_receive.c 32_control/USER/task/supercap.c -o $canExe
    if($LASTEXITCODE -ne 0) { throw 'CAN compilation failed' }
    & $canExe
    if($LASTEXITCODE -ne 0) { throw 'CAN tests failed' }
} finally { Pop-Location }
