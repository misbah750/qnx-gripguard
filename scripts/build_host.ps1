# Build the Guardian core, host runtime and unit tests on Windows with MinGW g++,
# then run the tests. Usage:  powershell -ExecutionPolicy Bypass -File scripts\build_host.ps1
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$out = Join-Path $root 'build'
New-Item -ItemType Directory -Force $out | Out-Null
$core = 'types','config','protocol','validator','envelope','estimator','governor','state_machine','monitor','guardian','platform','runtime_common'
$srcs = $core | ForEach-Object { Join-Path $root "qnx\src\$_.cpp" }
$flags = @('-std=c++14','-O2','-Wall','-Wextra','-Wno-unused-parameter','-D__USE_MINGW_ANSI_STDIO=1',"-I$root\qnx\include")

& g++ @flags @srcs (Join-Path $root 'qnx\src\main_host.cpp') -o (Join-Path $out 'gg_guardian_host.exe') -lws2_32
if ($LASTEXITCODE -ne 0) { throw 'host runtime build failed' }
& g++ @flags @srcs (Join-Path $root 'qnx\tests\test_main.cpp') -o (Join-Path $out 'gg_tests.exe') -lws2_32
if ($LASTEXITCODE -ne 0) { throw 'unit test build failed' }

Push-Location $out
try {
    & .\gg_tests.exe (Join-Path $root 'test_vectors\protocol_vectors.txt')
    if ($LASTEXITCODE -ne 0) { throw 'unit tests failed' }
} finally { Pop-Location }
