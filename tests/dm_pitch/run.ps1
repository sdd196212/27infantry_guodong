$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$exe=Join-Path $env:TEMP '27infantry-dm-pitch-tests.exe'
Push-Location $root
try {
    & 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe' -std=c99 -Wall -Wextra -Werror -I tests/dm_pitch/stubs -I 32_control/USER/Mydrivers -I 32_control/USER/task tests/dm_pitch/test_dm_pitch.c 32_control/USER/Mydrivers/dm_gimbal_pitch.c 32_control/USER/Mydrivers/dm_motor.c -lm -o $exe
    if($LASTEXITCODE -ne 0) { throw 'DM pitch compilation failed' }
    & $exe
    if($LASTEXITCODE -ne 0) { throw 'DM pitch tests failed' }
} finally { Pop-Location }
