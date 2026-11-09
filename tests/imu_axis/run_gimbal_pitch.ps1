$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$testDir=Join-Path $env:TEMP ('27infantry-pitch-feedback-'+[guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $testDir | Out-Null
$exe=Join-Path $testDir 'pitch-feedback-tests.exe'
Push-Location $root
try {
    # Compile actual production function bodies; do not duplicate their logic.
    $source=[IO.File]::ReadAllText((Join-Path $root '32_control/USER/task/gimbal_task.c'))
    $insHeader=[IO.File]::ReadAllText((Join-Path $root '32_control/USER/task/INS_task.h'))
    $definitions=([regex]::Matches($insHeader,'(?m)^#define INS_(?:YAW|PITCH|ROLL|GYRO_[XYZ])_ADDRESS_OFFSET[^\r\n]*') | ForEach-Object {$_.Value}) -join "`n"
    foreach($name in @('motor_ecd_to_angle_change','gimbal_feedback_update')) {
        $pattern='(?ms)^static (?:fp32|void) '+$name+'\([^;{}]*\)\r?\n\{.*?^\}'
        $matches=[regex]::Matches($source,$pattern)
        if($matches.Count -ne 1) { throw "Expected one production definition: $name" }
        $definitions+="`n"+$matches[0].Value
    }
    [IO.File]::WriteAllText((Join-Path $testDir 'gimbal_pitch_feedback_under_test.h'),$definitions,[Text.UTF8Encoding]::new($false))
    & 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe' -std=c99 -Wall -Wextra -Werror -D__packed= -I $testDir -I tests/shoot/stubs -I 32_control/USER/task -I 32_control/USER/algorithm -I 32_control/USER tests/imu_axis/test_gimbal_pitch_mapping.c -lm -o $exe
    if($LASTEXITCODE -ne 0) { throw 'Gimbal pitch feedback test compilation failed' }
    & $exe
    if($LASTEXITCODE -ne 0) { throw 'Gimbal pitch feedback tests failed' }
} finally { Pop-Location }
