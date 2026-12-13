# 编译并运行主机端测试（Windows / PowerShell + MinGW gcc）
$ErrorActionPreference = "Stop"

$root = Split-Path -Parent $PSScriptRoot
$inc  = Join-Path $root "Core\Inc"
$src  = Join-Path $root "Core\Src"
$out  = Join-Path $PSScriptRoot "bin"
New-Item -ItemType Directory -Force -Path $out | Out-Null

$gcc = "gcc"
if (-not (Get-Command $gcc -ErrorAction SilentlyContinue)) {
    $gcc = "C:\Users\a1376\mingw64\bin\gcc.exe"
}

Write-Host "== building test_bmi088 ==" -ForegroundColor Cyan
& $gcc -std=c11 -O2 -Wall -Wextra -I $inc `
    (Join-Path $PSScriptRoot "test_bmi088.c") `
    (Join-Path $src "bmi088.c") -lm -o (Join-Path $out "test_bmi088.exe")
if ($LASTEXITCODE -ne 0) { throw "build test_bmi088 failed" }

Write-Host "== building test_ahrs ==" -ForegroundColor Cyan
& $gcc -std=c11 -O2 -Wall -Wextra -I $inc `
    (Join-Path $PSScriptRoot "test_ahrs.c") `
    (Join-Path $src "bmi088_ahrs.c") -lm -o (Join-Path $out "test_ahrs.exe")
if ($LASTEXITCODE -ne 0) { throw "build test_ahrs failed" }

Write-Host ""
& (Join-Path $out "test_bmi088.exe")
if ($LASTEXITCODE -ne 0) { throw "test_bmi088 FAILED" }

Write-Host ""
& (Join-Path $out "test_ahrs.exe")
if ($LASTEXITCODE -ne 0) { throw "test_ahrs FAILED" }

Write-Host ""
Write-Host "ALL HOST TESTS PASSED" -ForegroundColor Green
