$ErrorActionPreference='Stop'
$rxRoot=(Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$rxExe=Join-Path $env:TEMP '27infantry-referee-rx-tests.exe'
Push-Location $rxRoot
try {
    & 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe' -std=c99 -Wall -Wextra -Werror -Wno-unused-parameter -Wno-unused-variable -Wno-pointer-to-int-cast -D__USER_C_H -D__packed= -fpack-struct=1 -include tests/referee/stubs/main.h -I tests/referee/stubs -I tests/ui/stubs -I 32_control/USER/ui -I 32_control/USER/task -I 32_control/USER/algorithm -I 32_control/USER tests/referee/test_rx_driver.c 32_control/USER/task/referee_task.c 32_control/USER/user_usart.c 32_control/USER/task/referee.c 32_control/USER/algorithm/fifo.c 32_control/USER/algorithm/crc8_crc16.c -lm -o $rxExe
    if($LASTEXITCODE -ne 0) { throw 'RX driver compilation failed' }
    & $rxExe
    if($LASTEXITCODE -ne 0) { throw 'RX driver tests failed' }
} finally { Pop-Location }
