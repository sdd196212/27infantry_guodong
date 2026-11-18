$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$out = Join-Path $env:TEMP ('27infantry-smc-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $out | Out-Null
Push-Location $root
try {
    $gcc = 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe'
    & $gcc -std=c99 -Wall -Wextra -Werror -I 32_control/USER/task tests/smc/test_smc.c 32_control/USER/task/smc_controller.c -lm -o "$out/smc.exe"
    if ($LASTEXITCODE -ne 0) { throw 'SMC test compilation failed' }
    & "$out/smc.exe"
    if ($LASTEXITCODE -ne 0) { throw 'SMC tests failed' }
} finally { Pop-Location }
