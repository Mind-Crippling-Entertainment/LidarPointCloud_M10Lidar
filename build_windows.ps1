<#
.SYNOPSIS
    Configure, build, and test M10LidarPointCloud on Windows (MSVC + Ninja/CMake).
    If PCL is not already installed, automatically fetches the latest vcpkg and builds
    PCL (with VTK visualization) from source.

.EXAMPLE
    powershell -ExecutionPolicy Bypass -File .\build_windows.ps1
    powershell -ExecutionPolicy Bypass -File .\build_windows.ps1 -BuildType Debug -Clean
    powershell -ExecutionPolicy Bypass -File .\build_windows.ps1 -PclRoot "C:\Program Files\PCL 1.15.1"
#>

[CmdletBinding()]
param(
    [string]$BuildDir = "",

    [ValidateSet("Release", "Debug")]
    [string]$BuildType = "Release",

    [switch]$Clean,

    [switch]$NoTest,

    [int]$Jobs = 0,

    [string]$PclRoot = "",

    [string]$VcpkgRoot = ""
)

$ErrorActionPreference = "Stop"

$ScriptDir = if ($PSScriptRoot) { $PSScriptRoot } else { Split-Path -Parent $MyInvocation.MyCommand.Path }
if (-not $BuildDir) {
    $BuildDir = Join-Path $ScriptDir "build"
}
if ($Jobs -le 0) {
    $Jobs = if ($env:NUMBER_OF_PROCESSORS) { [int]$env:NUMBER_OF_PROCESSORS } else { 4 }
}

# 1. Locate Visual Studio installation (vswhere first, then common paths)
$vsInstallDir = $null
$vswhere = Join-Path ${env:ProgramFiles(x86)} "Microsoft Visual Studio\Installer\vswhere.exe"
if (Test-Path $vswhere) {
    $vsInstallDir = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath 2>$null |
        Select-Object -First 1
}

if (-not $vsInstallDir) {
    $fallbackCandidates = @(
        "C:\Program Files\Microsoft Visual Studio\18\Community",
        "C:\Program Files\Microsoft Visual Studio\18\Professional",
        "C:\Program Files\Microsoft Visual Studio\18\Enterprise",
        "C:\Program Files\Microsoft Visual Studio\18\BuildTools",
        "C:\Program Files\Microsoft Visual Studio\2022\Community",
        "C:\Program Files\Microsoft Visual Studio\2022\Professional",
        "C:\Program Files\Microsoft Visual Studio\2022\Enterprise",
        "C:\Program Files\Microsoft Visual Studio\2022\BuildTools",
        "C:\Program Files (x86)\Microsoft Visual Studio\2019\Community",
        "C:\Program Files (x86)\Microsoft Visual Studio\2019\BuildTools"
    )
    $vsInstallDir = $fallbackCandidates | Where-Object { Test-Path (Join-Path $_ "VC\Auxiliary\Build\vcvars64.bat") } | Select-Object -First 1
}

if (-not $vsInstallDir) {
    Write-Error "Could not locate Visual Studio with C++ x64 build tools (vcvars64.bat)."
    exit 1
}

$vcvars64 = Join-Path $vsInstallDir "VC\Auxiliary\Build\vcvars64.bat"
if (-not (Test-Path $vcvars64)) {
    Write-Error "Found Visual Studio at '$vsInstallDir', but '$vcvars64' does not exist."
    exit 1
}

Write-Host "==> Using Visual Studio: $vsInstallDir" -ForegroundColor Cyan

# Import vcvars64 environment into this PowerShell process
$envOutput = cmd /c "`"$vcvars64`" >nul 2>&1 && set"
if ($LASTEXITCODE -ne 0) {
    Write-Error "Failed to initialize MSVC environment via '$vcvars64'."
    exit $LASTEXITCODE
}
foreach ($line in $envOutput) {
    if ($line -match '^([^=]+)=(.*)$') {
        [System.Environment]::SetEnvironmentVariable($matches[1], $matches[2], "Process")
    }
}

# 2. Locate CMake, CTest, and Ninja
$vsCmakeBin = Join-Path $vsInstallDir "Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin"
$vsNinjaExe = Join-Path $vsInstallDir "Common7\IDE\CommonExtensions\Microsoft\CMake\Ninja\ninja.exe"

$cmakeExe = (Get-Command cmake -ErrorAction SilentlyContinue | Select-Object -ExpandProperty Source -First 1)
if (-not $cmakeExe -and (Test-Path (Join-Path $vsCmakeBin "cmake.exe"))) {
    $cmakeExe = Join-Path $vsCmakeBin "cmake.exe"
}
if (-not $cmakeExe) {
    Write-Error "cmake.exe not found on PATH or inside Visual Studio."
    exit 1
}

$ctestExe = Join-Path (Split-Path $cmakeExe -Parent) "ctest.exe"
if (-not (Test-Path $ctestExe)) {
    $ctestExe = (Get-Command ctest -ErrorAction SilentlyContinue | Select-Object -ExpandProperty Source -First 1)
}

$ninjaExe = (Get-Command ninja -ErrorAction SilentlyContinue | Select-Object -ExpandProperty Source -First 1)
if (-not $ninjaExe -and (Test-Path $vsNinjaExe)) {
    $ninjaExe = $vsNinjaExe
}

# 3. Resolve PCL_ROOT / PCL_DIR, or auto-fetch & build latest PCL from source via vcpkg
$pclDir = $null
$vcpkgToolchain = $null

function Find-PclConfigDir([string]$BaseDir) {
    if (-not $BaseDir -or -not (Test-Path $BaseDir)) { return $null }
    $candidates = @(
        (Join-Path $BaseDir "cmake"),
        $BaseDir,
        (Join-Path $BaseDir "share\pcl")
    )
    foreach ($dir in $candidates) {
        if ((Test-Path (Join-Path $dir "PCLConfig.cmake")) -or (Test-Path (Join-Path $dir "pcl-config.cmake"))) {
            return $dir
        }
    }
    return $null
}

function Test-VcpkgPclVisualization([string]$VpRoot) {
    if (-not $VpRoot -or -not (Test-Path $VpRoot)) { return $false }
    $tc = Join-Path $VpRoot "scripts\buildsystems\vcpkg.cmake"
    $vpPclCfg = Join-Path $VpRoot "installed\x64-windows\share\pcl\PCLConfig.cmake"
    $vpVisHdr = Join-Path $VpRoot "installed\x64-windows\include\pcl\visualization\pcl_visualizer.h"
    return ((Test-Path $tc) -and (Test-Path $vpPclCfg) -and (Test-Path $vpVisHdr))
}

if ($PclRoot) {
    $env:PCL_ROOT = $PclRoot
    $pclDir = Find-PclConfigDir $PclRoot
    if (-not $pclDir) {
        Write-Error "PCLConfig.cmake was not found under -PclRoot '$PclRoot'."
        exit 1
    }
} else {
    # Check User/Machine registry env vars in case PCL was installed without restarting the shell
    if (-not $env:PCL_ROOT) {
        foreach ($scope in @("User", "Machine")) {
            $regPcl = [System.Environment]::GetEnvironmentVariable("PCL_ROOT", $scope)
            if ($regPcl -and (Test-Path $regPcl)) {
                $env:PCL_ROOT = $regPcl
                break
            }
        }
    }

    if ($env:PCL_ROOT) {
        $pclDir = Find-PclConfigDir $env:PCL_ROOT
    }

    if (-not $pclDir) {
        $searchRoots = @("C:\Program Files", "C:\", "D:\", "C:\Program Files (x86)")
        foreach ($root in $searchRoots) {
            if (-not (Test-Path $root)) { continue }
            $matches = Get-ChildItem -Path $root -Directory -Filter "PCL*" -ErrorAction SilentlyContinue |
                Sort-Object Name -Descending
            foreach ($m in $matches) {
                $found = Find-PclConfigDir $m.FullName
                if ($found) {
                    $env:PCL_ROOT = $m.FullName
                    $pclDir = $found
                    Write-Host "==> Auto-detected PCL_ROOT: $($env:PCL_ROOT)" -ForegroundColor Cyan
                    break
                }
            }
            if ($pclDir) { break }
        }
    }

    # Check existing vcpkg installs for PCL with visualization
    if (-not $pclDir) {
        $vcpkgCandidates = @(
            $VcpkgRoot,
            (Join-Path $ScriptDir ".vcpkg"),
            $env:VCPKG_ROOT,
            "C:\vcpkg",
            "C:\Dev\vcpkg",
            (Join-Path $env:USERPROFILE "vcpkg")
        ) | Where-Object { $_ -and (Test-Path $_) } | Select-Object -Unique

        foreach ($vp in $vcpkgCandidates) {
            if (Test-VcpkgPclVisualization $vp) {
                $vcpkgToolchain = Join-Path $vp "scripts\buildsystems\vcpkg.cmake"
                Write-Host "==> Auto-detected PCL (with visualization) via vcpkg: $vp" -ForegroundColor Cyan
                break
            }
        }
    }

    # Not found anywhere -> grab latest vcpkg and build latest PCL (with VTK visualization) from source
    if (-not $pclDir -and -not $vcpkgToolchain) {
        $gitExe = (Get-Command git -ErrorAction SilentlyContinue | Select-Object -ExpandProperty Source -First 1)
        if (-not $gitExe) {
            Write-Error "git is required to fetch vcpkg and build PCL from source, but 'git' was not found on PATH."
            exit 1
        }

        $targetVcpkg = if ($VcpkgRoot) {
            $VcpkgRoot
        } else {
            Join-Path $ScriptDir ".vcpkg"
        }

        if (-not (Test-Path (Join-Path $targetVcpkg ".git"))) {
            Write-Host "==> PCL not found. Cloning latest vcpkg into $targetVcpkg..." -ForegroundColor Yellow
            & $gitExe clone --depth 1 https://github.com/microsoft/vcpkg.git $targetVcpkg
            if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        } else {
            Write-Host "==> Updating vcpkg in $targetVcpkg..." -ForegroundColor Cyan
            & $gitExe -C $targetVcpkg pull --ff-only
            if ($LASTEXITCODE -ne 0) {
                Write-Warning "git pull in $targetVcpkg failed; continuing with existing vcpkg checkout."
            }
        }

        $env:VCPKG_ROOT = $targetVcpkg
        $vcpkgExe = Join-Path $targetVcpkg "vcpkg.exe"
        if (-not (Test-Path $vcpkgExe)) {
            Write-Host "==> Bootstrapping vcpkg..." -ForegroundColor Cyan
            & (Join-Path $targetVcpkg "bootstrap-vcpkg.bat") -disableMetrics
            if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        }

        Write-Host "==> Fetching and building latest PCL (pcl[visualization]:x64-windows) from source..." -ForegroundColor Yellow
        Write-Host "    (First-time build compiles PCL, VTK, Boost, Eigen, FLANN, and Qhull and may take a while.)" -ForegroundColor DarkYellow
        & $vcpkgExe install "pcl[visualization]:x64-windows"
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

        $vcpkgToolchain = Join-Path $targetVcpkg "scripts\buildsystems\vcpkg.cmake"
        if (-not (Test-Path $vcpkgToolchain)) {
            Write-Error "vcpkg build completed, but toolchain file '$vcpkgToolchain' was not found."
            exit 1
        }
    }
}

# 4. Optional clean
if ($Clean -and (Test-Path $BuildDir)) {
    Write-Host "==> Cleaning $BuildDir..." -ForegroundColor Yellow
    Remove-Item -Recurse -Force $BuildDir
}

# 5. Configure CMake
$cmakeConfigureArgs = @(
    "-S", $ScriptDir,
    "-B", $BuildDir,
    "-DCMAKE_BUILD_TYPE=$BuildType"
)
if ($pclDir) {
    $cmakeConfigureArgs += @("-DPCL_DIR=$pclDir")
}
if ($vcpkgToolchain) {
    $cmakeConfigureArgs += @("-DCMAKE_TOOLCHAIN_FILE=$vcpkgToolchain")
}
if ($ninjaExe) {
    $cmakeConfigureArgs += @("-G", "Ninja", "-DCMAKE_MAKE_PROGRAM=$ninjaExe")
}

Write-Host "==> Configuring CMake ($BuildType) in $BuildDir..." -ForegroundColor Cyan
& $cmakeExe @cmakeConfigureArgs
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

# 6. Build
Write-Host "==> Building with $Jobs job(s)..." -ForegroundColor Cyan
& $cmakeExe --build $BuildDir --config $BuildType --parallel $Jobs
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

# 7. Run unit tests
if (-not $NoTest) {
    Write-Host "==> Running unit tests..." -ForegroundColor Cyan
    if ($ctestExe) {
        & $ctestExe --test-dir $BuildDir -C $BuildType --output-on-failure
        if ($LASTEXITCODE -ne 0) {
            exit $LASTEXITCODE
        }
    } else {
        $testExe = Join-Path $BuildDir "test_m10_protocol.exe"
        if (Test-Path $testExe) {
            & $testExe
            if ($LASTEXITCODE -ne 0) {
                exit $LASTEXITCODE
            }
        }
    }
}

Write-Host ""
Write-Host "Build complete!" -ForegroundColor Green
Write-Host "  Viewer binary : $(Join-Path $BuildDir 'm10_lidar_viewer.exe')"
Write-Host "  Test binary   : $(Join-Path $BuildDir 'test_m10_protocol.exe')"
Write-Host ""
Write-Host "Run (Wi-Fi UDP default 10.10.1.2:5000):"
Write-Host "  $(Join-Path $BuildDir 'm10_lidar_viewer.exe')"
Write-Host "Or preview with simulated M10 LiDAR stream:"
Write-Host "  $(Join-Path $BuildDir 'm10_lidar_viewer.exe') --simulate --mode slam2d"
