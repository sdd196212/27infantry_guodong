$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$out = Join-Path $env:TEMP ('27infantry-yaw-smc-follow-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $out | Out-Null
Push-Location $root
try {
    $gcc = 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe'
    & $gcc -std=c99 -Wall -Wextra -Werror -I 32_control/USER/task `
        tests/gimbal_yaw/test_smc_follow.c 32_control/USER/task/yaw_smc_follow.c `
        -lm -o (Join-Path $out 'smc-follow-tests.exe')
    if ($LASTEXITCODE -ne 0) { throw 'SMC follow test compilation failed' }
    & (Join-Path $out 'smc-follow-tests.exe')
    if ($LASTEXITCODE -ne 0) { throw 'SMC follow tests failed' }
} finally {
    Pop-Location
}
