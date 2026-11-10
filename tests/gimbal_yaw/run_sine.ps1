$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$testDir=Join-Path $env:TEMP ('27infantry-yaw-sine-'+[guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $testDir | Out-Null
Push-Location $root
try {
    $gimbal=[IO.File]::ReadAllText((Join-Path $root '32_control/USER/task/gimbal_task.c'))
    $lib=[IO.File]::ReadAllText((Join-Path $root '32_control/USER/algorithm/user_lib.c'))
    $definitions=''
    foreach($name in @('loop_fp32_constrain','gimbal_PID_clear','gimbal_angle_increment_limit','gimbal_yaw_target_update','gimbal_absolute_angle_limit','gimbal_yaw_sine_test_control')) {
        $source=if($name -eq 'loop_fp32_constrain') {$lib} else {$gimbal}
        $matches=[regex]::Matches($source,'(?ms)^(?:static )?(?:fp32|void|bool_t) '+$name+'\([^;{}]*\)\r?\n\{.*?^\}')
        if($matches.Count -ne 1) { throw ('Expected one function: '+$name) }
        $definitions+="`n"+$matches[0].Value
    }
    [IO.File]::WriteAllText((Join-Path $testDir 'yaw_sine_under_test.h'),$definitions,[Text.UTF8Encoding]::new($false))
    $exe=Join-Path $testDir 'sine-tests.exe'
    & 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe' -std=c99 -Wall -Wextra -Werror -D__packed= -I $testDir -I tests/shoot/stubs -I 32_control/USER/task -I 32_control/USER/algorithm -I 32_control/USER tests/gimbal_yaw/test_sine.c 32_control/USER/algorithm/pid.c -lm -o $exe
    if($LASTEXITCODE -ne 0) { throw 'Sine test compilation failed' }
    & $exe
    if($LASTEXITCODE -ne 0) { throw 'Sine tests failed' }
} finally { Pop-Location }
