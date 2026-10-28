$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$exe=Join-Path $env:TEMP '27infantry-slew-rate-tests.exe'
Push-Location $root
try {
    & 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe' -std=c99 -Wall -Wextra -Werror -I 32_control/USER/algorithm -I 32_control/USER/task tests/slew_rate/test_slew_rate.c 32_control/USER/algorithm/slew_rate_limiter.c -lm -o $exe
    if($LASTEXITCODE -ne 0) { throw 'Slew rate limiter compilation failed' }
    & $exe
    if($LASTEXITCODE -ne 0) { throw 'Slew rate limiter tests failed' }
} finally { Pop-Location }
