$ErrorActionPreference = "Stop"

# Ensure portable MinGW-w64 (w64devkit or WinLibs) is in PATH for this shell session
$w64Bin = Join-Path $env:LOCALAPPDATA "Programs\w64devkit\bin"
if ((Test-Path $w64Bin) -and ($env:PATH -notlike "*$w64Bin*")) {
    $env:PATH = "$w64Bin;$env:PATH"
}

$wingetLinks = Join-Path $env:LOCALAPPDATA "Microsoft\WinGet\Links"
if ((Test-Path $wingetLinks) -and ($env:PATH -notlike "*$wingetLinks*")) {
    $env:PATH = "$wingetLinks;$env:PATH"
}

$winlibsBin = Get-ChildItem "$env:LOCALAPPDATA\Microsoft\WinGet\Packages\BrechtSanders.WinLibs*" -Recurse -Filter "gcc.exe" -ErrorAction SilentlyContinue | Select-Object -First 1
if ($winlibsBin) {
    $binDir = $winlibsBin.DirectoryName
    if ($env:PATH -notlike "*$binDir*") {
        $env:PATH = "$binDir;$env:PATH"
    }
}

Write-Host "=== Toolchain Verification ==="
cmake --version
ninja --version
gcc --version | Select-Object -First 2

Write-Host "`n=== Configuring CMake (SIM) ==="
cmake -S . -B build-sim -G Ninja -DVEGAPILOT_TARGET=SIM -DCMAKE_BUILD_TYPE=Release
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "`n=== Building VEGAPILOT Core, SIL DLL & Unit Tests ==="
cmake --build build-sim
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "`n=== Running C Unit Tests (CTest) ==="
ctest --test-dir build-sim --output-on-failure
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "`n=== Running Python Integration & Safety Tests ==="
python -m pytest tests/integration tests/safety -v
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
