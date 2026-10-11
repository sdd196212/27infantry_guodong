$ErrorActionPreference = 'Stop'
$uiRoot = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$uiGcc = 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe'
$uiExe = Join-Path $uiRoot 'tests/ui/.ui-tests-heat.exe'
Push-Location $uiRoot
try {
    & $uiGcc -std=c99 -Wall -Wextra -Werror -I 32_control/USER/ui tests/ui/test_ui.c 32_control/USER/ui/ui_interface.c 32_control/USER/ui/ui_g.c 32_control/USER/ui/ui_app.c -lm -o $uiExe
    if ($LASTEXITCODE -ne 0) { throw 'UI test compilation failed' }
    & $uiExe
    if ($LASTEXITCODE -ne 0) { throw 'UI tests failed' }
    $uiPortExe = Join-Path $uiRoot 'tests/ui/.ui-port-tests-heat.exe'
    & $uiGcc -std=c99 -Wall -Wextra -Werror -D__packed= -fpack-struct=1 -I tests/ui/stubs -I 32_control/USER/ui -I 32_control/USER/task -I 32_control/USER/algorithm -I 32_control/USER tests/ui/test_referee_port.c 32_control/USER/task/referee.c 32_control/USER/algorithm/crc8_crc16.c 32_control/USER/ui/ui_port.c 32_control/USER/ui/ui_app.c 32_control/USER/ui/ui_g.c 32_control/USER/ui/ui_interface.c -o $uiPortExe
    if ($LASTEXITCODE -ne 0) { throw 'UI port test compilation failed' }
    & $uiPortExe
    if ($LASTEXITCODE -ne 0) { throw 'UI port tests failed' }
} finally { Pop-Location }
