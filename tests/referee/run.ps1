$ErrorActionPreference = 'Stop'
$refRoot = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$refExe = Join-Path $env:TEMP '27infantry-referee-tests.exe'
Push-Location $refRoot
try {
    & 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe' -std=c99 -Wall -Wextra -Werror -D__packed= -fpack-struct=1 -I tests/ui/stubs -I 32_control/USER/ui -I 32_control/USER/task -I 32_control/USER/algorithm -I 32_control/USER tests/referee/test_protocol.c 32_control/USER/task/referee.c 32_control/USER/algorithm/crc8_crc16.c -lm -o $refExe
    if ($LASTEXITCODE -ne 0) { throw 'Referee tests compilation failed' }
    & $refExe
    if ($LASTEXITCODE -ne 0) { throw 'Referee tests failed' }
    & (Join-Path $PSScriptRoot 'run_rx.ps1')
} finally { Pop-Location }
