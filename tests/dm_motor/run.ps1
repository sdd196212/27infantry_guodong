$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$exe=Join-Path $env:TEMP '27infantry-dm-motor-tests.exe'
Push-Location $root
try {
    & 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe' -std=c99 -Wall -Wextra -Werror -I tests/dm_motor/stubs -I 32_control/USER/Mydrivers tests/dm_motor/test_dm_motor.c 32_control/USER/Mydrivers/dm_motor.c -lm -o $exe
    if($LASTEXITCODE -ne 0) { throw 'DM motor compilation failed' }
    & $exe
    if($LASTEXITCODE -ne 0) { throw 'DM motor tests failed' }
} finally { Pop-Location }
