$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$testDir=Join-Path $env:TEMP ('27infantry-yaw-angle-'+[guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $testDir | Out-Null
$exe=Join-Path $testDir 'yaw-angle-tests.exe'
Push-Location $root
try {
    # Compile real function bodies with the production types and constants.
    $gimbal=[IO.File]::ReadAllText((Join-Path $root '32_control/USER/task/gimbal_task.c'))
    $lib=[IO.File]::ReadAllText((Join-Path $root '32_control/USER/algorithm/user_lib.c'))
    $definitions=''
    foreach($item in @(
        @{source=$lib; name='loop_fp32_constrain'},
        @{source=$lib; name='abs_limit'},
        @{source=$gimbal; name='gimbal_PID_calc'},
        @{source=$gimbal; name='gimbal_mode_change_control_transit'},
        @{source=$gimbal; name='gimbal_angle_increment_limit'},
        @{source=$gimbal; name='gimbal_yaw_target_update'},
        @{source=$gimbal; name='gimbal_absolute_angle_limit'},
        @{source=$gimbal; name='gimbal_relative_angle_limit'}
    )) {
        $pattern='(?ms)^(?:static )?(?:fp32|void) '+$item.name+'\([^;{}]*\)\r?\n\{.*?^\}'
        $matches=[regex]::Matches($item.source,$pattern)
        if($matches.Count -ne 1) { throw ('Expected one function: '+$item.name) }
        $definitions+="`n"+$matches[0].Value
    }
    [IO.File]::WriteAllText((Join-Path $testDir 'yaw_angle_under_test.h'),$definitions,[Text.UTF8Encoding]::new($false))
    & 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe' -std=c99 -Wall -Wextra -Werror -D__packed= -I $testDir -I tests/shoot/stubs -I 32_control/USER/task -I 32_control/USER/algorithm -I 32_control/USER tests/gimbal_yaw/test_yaw_angle.c 32_control/USER/task/smc_controller.c -lm -o $exe
    if($LASTEXITCODE -ne 0) { throw 'Yaw angle test compilation failed' }
    & $exe
    if($LASTEXITCODE -ne 0) { throw 'Yaw angle tests failed' }
} finally { Pop-Location }
