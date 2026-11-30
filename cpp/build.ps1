<#
.SYNOPSIS
  Configure, build, and test the Tempo C++ wrapper on Windows (MSVC).

.DESCRIPTION
  Wraps the three CMake steps so you don't have to remember the full cmake path,
  the Visual Studio generator, or the CMake-4 policy flag:

    1. cargo build --release -p tempo-core   (unless -SkipRust)
    2. cmake -S cpp -B cpp/build -G "Visual Studio 17 2022" -A x64
             -DCMAKE_POLICY_VERSION_MINIMUM=3.5
    3. cmake --build cpp/build --config <Config>
    4. ctest --test-dir cpp/build -C <Config> --output-on-failure

  The VS generator drives MSBuild and the installed cl.exe; no Ninja or
  Developer shell is needed. The Rust core is built first because the tests
  load tempo_core.<dll|so> at runtime (CMake copies it next to the test exe).

.PARAMETER Config
  Build configuration: Release (default) or Debug.

.PARAMETER SkipRust
  Skip the `cargo build` step (use an already-built tempo_core).

.PARAMETER Clean
  Delete cpp/build before configuring (fresh configure).

.PARAMETER Wpilib
  Also configure the optional WPILib adapter target (tempo_wpi). Only works
  inside a build that provides the WPILib C++ targets; off by default.

.PARAMETER NoTest
  Build only; skip ctest.

.EXAMPLE
  .\cpp\build.ps1
.EXAMPLE
  .\cpp\build.ps1 -Config Debug -Clean
#>
[CmdletBinding()]
param(
    [ValidateSet('Release', 'Debug')]
    [string]$Config = 'Release',
    [switch]$SkipRust,
    [switch]$Clean,
    [switch]$Wpilib,
    [switch]$NoTest
)

$ErrorActionPreference = 'Stop'

# Repo root = parent of this script's directory (cpp/).
$RepoRoot = Split-Path -Parent $PSScriptRoot
$CppDir   = Join-Path $RepoRoot 'cpp'
$BuildDir = Join-Path $CppDir 'build'

function Resolve-Cmake {
    $cmd = Get-Command cmake -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }
    foreach ($p in @(
            'C:\Program Files\CMake\bin\cmake.exe',
            'C:\Program Files (x86)\CMake\bin\cmake.exe',
            "$env:ProgramFiles\Microsoft Visual Studio\2022\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe")) {
        if (Test-Path $p) { return $p }
    }
    throw "cmake not found. Install it with:  winget install Kitware.CMake"
}

$Cmake = Resolve-Cmake
$CTest = Join-Path (Split-Path -Parent $Cmake) 'ctest.exe'
Write-Host "==> cmake: $Cmake" -ForegroundColor Cyan

# 1. Build the Rust core (release) so the tests can load it at runtime.
if (-not $SkipRust) {
    Write-Host "==> cargo build --release -p tempo-core" -ForegroundColor Cyan
    Push-Location (Join-Path $RepoRoot 'rust')
    try { cargo build --release -p tempo-core; if ($LASTEXITCODE -ne 0) { throw "cargo build failed" } }
    finally { Pop-Location }
}

# 2. Configure.
if ($Clean -and (Test-Path $BuildDir)) {
    Write-Host "==> removing $BuildDir" -ForegroundColor Cyan
    Remove-Item -Recurse -Force $BuildDir
}
$wpilibFlag = if ($Wpilib) { 'ON' } else { 'OFF' }
$configureArgs = @(
    '-S', $CppDir, '-B', $BuildDir,
    '-G', 'Visual Studio 17 2022', '-A', 'x64',
    '-DCMAKE_POLICY_VERSION_MINIMUM=3.5',    # nlohmann/json declares an old policy min; required on CMake 4.x
    "-DTEMPO_BUILD_WPILIB=$wpilibFlag"
)
Write-Host "==> cmake configure ($Config)" -ForegroundColor Cyan
& $Cmake @configureArgs
if ($LASTEXITCODE -ne 0) { throw "cmake configure failed" }

# 3. Build.
Write-Host "==> cmake build ($Config)" -ForegroundColor Cyan
& $Cmake --build $BuildDir --config $Config
if ($LASTEXITCODE -ne 0) { throw "cmake build failed" }

# 4. Test.
if (-not $NoTest) {
    Write-Host "==> ctest ($Config)" -ForegroundColor Cyan
    & $CTest --test-dir $BuildDir -C $Config --output-on-failure
    if ($LASTEXITCODE -ne 0) { throw "ctest failed" }
}

Write-Host "==> done." -ForegroundColor Green
