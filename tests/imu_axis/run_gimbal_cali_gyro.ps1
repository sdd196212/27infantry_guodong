$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$exe=Join-Path $env:TEMP '27infantry-gimbal-cali-gyro-tests.exe'
Push-Location $root
try {
    & 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe' -std=c99 -Wall -Wextra -Werror -I 32_control/USER/task tests/imu_axis/test_gimbal_cali_gyro.c -lm -o $exe
    if($LASTEXITCODE -ne 0) { throw 'Gimbal calibration gyro test compilation failed' }
    & $exe
    if($LASTEXITCODE -ne 0) { throw 'Gimbal calibration gyro test failed' }
} finally { Pop-Location }
