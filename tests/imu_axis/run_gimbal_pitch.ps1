$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$exe=Join-Path $env:TEMP '27infantry-gimbal-pitch-axis-tests.exe'
Push-Location $root
try {
    & 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe' -std=c99 -Wall -Wextra -Werror tests/imu_axis/test_gimbal_pitch_mapping.c -o $exe
    if($LASTEXITCODE -ne 0) { throw 'Gimbal pitch axis test compilation failed' }
    & $exe
    if($LASTEXITCODE -ne 0) { throw 'Gimbal pitch axis test failed' }
} finally { Pop-Location }
