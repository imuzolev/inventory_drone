<#
.SYNOPSIS
Единый запуск 3D-симуляции inventory_drone из Windows PowerShell с живым 4-камерным окном и записью видео.

.EXAMPLE
.\sim\watch_s2.ps1
    Запускает полный проход 3 секций стеллажа «змейкой» (GPS-denied, MTF-01 + TF-Luna, QR-only,
    посадка по ArUco, экспорт Excel .xlsx) с живым окном Windows (ONBOARD DV20, 3RD PERSON,
    DOWNWARD ARUCO, TOP VIEW) и записью MP4 в sim/out/s3_<stamp>/videos/.

.EXAMPLE
.\sim\watch_s2.ps1 -S2Single
    Запускает односекционный тест S2 (ветер + защита < 1.0 м).

.EXAMPLE
.\sim\watch_s2.ps1 -S1
    Запускает базовый этап S1 (ALT_HOLD).

.EXAMPLE
.\sim\watch_s2.ps1 -GazeboGui
    Запускает 3D-окно Gazebo Harmonic через WSLg.
#>

param(
    [switch]$S1,
    [switch]$S2Single,
    [switch]$GazeboGui,
    [int]$PreviewPort = 5610
)

$ErrorActionPreference = "Stop"
$RepoWin = Split-Path -Parent $PSScriptRoot
$RepoWsl = "/mnt/c/CORTEXIS/inventory_drone"
$Scenario = if ($S1) {
    "sim/scenarios/run_s1_shelf.py"
} elseif ($S2Single) {
    "sim/scenarios/run_s2_gps_denied.py"
} else {
    "sim/scenarios/run_s3_warehouse.py"
}

Write-Host "[watch_s2] Cleaning any stale WSL sim processes..." -ForegroundColor DarkGray
wsl -e bash -c "pkill -f 'arducopter|gz sim|gz_cam_bridge|gz_sensors_bridge|gz_aruco_bridge|gz_video_recorder|fpv_handoff|barcode_reader' 2>/dev/null || true" | Out-Null

if ($GazeboGui) {
    Write-Host "[watch_s2] Starting Gazebo 3D GUI (WSLg) + $Scenario ..." -ForegroundColor Cyan
    wsl -e bash -c "cd $RepoWsl && export DISPLAY=`${DISPLAY:-:0} && python3 -u $Scenario"
    exit $LASTEXITCODE
}

$Layout = if ($S1 -or $S2Single) { "single" } else { "corridor" }

Write-Host "[watch_s2] Opening native Windows 4-view window (port $PreviewPort, layout $Layout)..." -ForegroundColor Cyan
$viewer = Start-Process -FilePath "pyw" -ArgumentList @(
    "-3",
    (Join-Path $RepoWin "sim\bridges\live_viewer.py"),
    "--host", "127.0.0.1",
    "--port", "$PreviewPort",
    "--layout", "$Layout",
    "--wait-timeout", "120",
    "--linger-sec", "15"
) -WorkingDirectory $RepoWin -WindowStyle Normal -PassThru

try {
    Write-Host "[watch_s2] Running $Scenario with 4-camera MP4 recording + live stream..." -ForegroundColor Green
    wsl -e bash -c "cd $RepoWsl && python3 -u $Scenario --headless --record-video --preview-port $PreviewPort"
    $rc = $LASTEXITCODE
} finally {
    if ($viewer -and -not $viewer.HasExited) {
        Start-Sleep -Seconds 2
    }
}

exit $rc
