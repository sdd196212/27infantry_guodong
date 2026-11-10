$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$out = Join-Path $env:TEMP ('27infantry-usb-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $out | Out-Null
Push-Location $root
try {
    if (!(Test-Path '32_control/USER/task/usb_jetson.c')) {
        throw 'FAIL: independent USB protocol implementation is missing'
    }
    $gcc = 'D:/clion/CLion 2025.2.4/bin/mingw/bin/gcc.exe'
    & $gcc -std=c99 -Wall -Wextra -Werror -I 32_control/USER/task tests/usb_jetson/test_protocol.c 32_control/USER/task/usb_jetson.c -o "$out/protocol.exe"
    if ($LASTEXITCODE -ne 0) { throw 'Protocol test compilation failed' }
    & "$out/protocol.exe"
    if ($LASTEXITCODE -ne 0) { throw 'Protocol test failed' }
    & $gcc -std=c99 -Wall -Wextra -Werror -Wno-unused-parameter -I tests/usb_jetson/stubs -I 32_control/Inc tests/usb_jetson/test_cdc.c 32_control/Src/usbd_cdc_if.c -o "$out/cdc.exe"
    if ($LASTEXITCODE -ne 0) { throw 'CDC test compilation failed' }
    & "$out/cdc.exe"
    if ($LASTEXITCODE -ne 0) { throw 'CDC test failed' }
    $source = [IO.File]::ReadAllText((Join-Path $root '32_control/USER/task/usb_task.c'))
    $functions = ''
    foreach ($name in @('cmd', 'usb_send_auto', 'usb_printf', 'usb_rxdata_printf')) {
        $matches = [regex]::Matches($source, '(?ms)^void ' + $name + '\([^;{}]*\)\r?\n\{.*?^\}')
        if ($matches.Count -ne 1) { throw ('Expected one task function: ' + $name) }
        $functions += "`n" + $matches[0].Value
    }
    [IO.File]::WriteAllText((Join-Path $out 'task_under_test.h'), $functions, [Text.UTF8Encoding]::new($false))
    & $gcc -std=c99 -Wall -Wextra -Werror -Wno-unused-parameter -I $out -I tests/usb_jetson/stubs -I 32_control/Inc -I 32_control/USER/task tests/usb_jetson/test_task.c 32_control/USER/task/usb_jetson.c 32_control/Src/usbd_cdc_if.c -o "$out/task.exe"
    if ($LASTEXITCODE -ne 0) { throw 'Task test compilation failed' }
    & "$out/task.exe"
    if ($LASTEXITCODE -ne 0) { throw 'Task test failed' }
} finally { Pop-Location }
