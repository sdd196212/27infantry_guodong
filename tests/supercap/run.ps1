$ErrorActionPreference='Stop'
$capRoot=(Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$capExe=Join-Path $env:TEMP '27infantry-supercap-tests.exe'
Push-Location $capRoot
try {
    & 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe' -std=c99 -Wall -Wextra -Werror -I tests/ui/stubs -I 32_control/USER/task tests/supercap/test_supercap.c 32_control/USER/task/supercap.c -lm -o $capExe
    if($LASTEXITCODE -ne 0) { throw 'Supercap compilation failed' }
    & $capExe
    if($LASTEXITCODE -ne 0) { throw 'Supercap tests failed' }
} finally { Pop-Location }
