$ErrorActionPreference='Stop'
$powerRoot=(Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$powerExe=Join-Path $env:TEMP '27infantry-power-model-tests.exe'
Push-Location $powerRoot
try {
    & 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe' -std=c99 -Wall -Wextra -Werror -I 32_control/USER/task tests/power/test_model.c 32_control/USER/task/chassis_power_model.c -lm -o $powerExe
    if($LASTEXITCODE -ne 0) { throw 'Power model compilation failed' }
    & $powerExe
    if($LASTEXITCODE -ne 0) { throw 'Power model tests failed' }
    $powerAdapterExe=Join-Path $env:TEMP '27infantry-power-control-tests.exe'
    & 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe' -std=c99 -Wall -Wextra -Werror -D__packed= -include tests/power/stubs/platform.h -I tests/ui/stubs -I 32_control/USER/task -I 32_control/USER/algorithm -I 32_control/USER tests/power/test_control.c 32_control/USER/task/supercap.c 32_control/USER/task/chassis_power_control.c 32_control/USER/task/chassis_power_model.c -lm -o $powerAdapterExe
    if($LASTEXITCODE -ne 0) { throw 'Power adapter compilation failed' }
    & $powerAdapterExe
    if($LASTEXITCODE -ne 0) { throw 'Power adapter tests failed' }
} finally { Pop-Location }
