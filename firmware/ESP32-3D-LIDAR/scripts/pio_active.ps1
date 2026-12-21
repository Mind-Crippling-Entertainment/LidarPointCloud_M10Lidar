param(
    [Parameter(Mandatory = $true)]
    [string]$File,

    [ValidateSet("build", "upload", "upload-monitor")]
    [string]$Target = "upload",

    [switch]$ForcePair,

    [switch]$SkipMacSync,

    [switch]$DryRun
)

$ErrorActionPreference = "Stop"

# Normalize path separators for matching
$normalized = $File.Replace('\', '/').TrimStart('./')

$envMap = @{
    "src/ESP32 Now/sender.cpp"   = "espnow-sender"
    "src/ESP32 Now/receiver.cpp" = "espnow-receiver"
    "src/ESP32 WiFi/main.cpp"    = "esp32-wifi"
}

$selectedEnv = $null
foreach ($key in $envMap.Keys) {
    if ($normalized.Equals($key, [System.StringComparison]::OrdinalIgnoreCase) -or
        $normalized.EndsWith("/$key", [System.StringComparison]::OrdinalIgnoreCase)) {
        $selectedEnv = $envMap[$key]
        break
    }
}

if (-not $selectedEnv) {
    Write-Error @"
Active file '$File' is not a recognized firmware sketch.
Open one of these files and run the task again:
  - src/ESP32 Now/sender.cpp   (env: espnow-sender)
  - src/ESP32 Now/receiver.cpp (env: espnow-receiver)
  - src/ESP32 WiFi/main.cpp    (env: esp32-wifi)
"@
    exit 1
}

$pioArgs = @("run", "-e", $selectedEnv)
switch ($Target) {
    "upload"         { $pioArgs += @("-t", "upload") }
    "upload-monitor" { $pioArgs += @("-t", "upload", "-t", "monitor") }
}

Write-Host "Selected file: $File -> PlatformIO env: $selectedEnv" -ForegroundColor Cyan

if ($DryRun) {
    Write-Host "DryRun: pio $($pioArgs -join ' ')"
    exit 0
}

$pioCmd = Get-Command pio -ErrorAction SilentlyContinue
if ($pioCmd) {
    $pioExe = $pioCmd.Source
} else {
    $candidates = @(
        (Join-Path $env:USERPROFILE ".platformio\penv\Scripts\pio.exe"),
        (Join-Path $env:USERPROFILE ".platformio\penv\Scripts\platformio.exe")
    )
    $pioExe = $candidates | Where-Object { Test-Path $_ } | Select-Object -First 1
}

if (-not $pioExe) {
    Write-Error "PlatformIO CLI ('pio') was not found on PATH or in '$env:USERPROFILE\.platformio\penv\Scripts'."
    exit 1
}

$prevForce = $env:ESPNOW_FORCE_PAIR
$prevSkip = $env:ESPNOW_SKIP_MAC_SYNC
try {
    if ($ForcePair) { $env:ESPNOW_FORCE_PAIR = "1" }
    if ($SkipMacSync) { $env:ESPNOW_SKIP_MAC_SYNC = "1" }
    & $pioExe @pioArgs
    $exitCode = $LASTEXITCODE
} finally {
    $env:ESPNOW_FORCE_PAIR = $prevForce
    $env:ESPNOW_SKIP_MAC_SYNC = $prevSkip
}
exit $exitCode
