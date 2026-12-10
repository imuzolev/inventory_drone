<#
.SYNOPSIS
Единый запуск 3D-симуляции инвентаризации в Unreal Engine 5.2 (`factory.umap`) + ArduCopter SITL.

.EXAMPLE
.\sim\ue5\watch_ue5.ps1 -ProbeOnly
    Запускает UE 5.2 `factory.umap`, определяет координаты жёлтых стеллажей и сохраняет `factory_layout.json`.

.EXAMPLE
.\sim\ue5\watch_ue5.ps1
    Запускает UE 5.2 `factory.umap`, спавнит 96 QR + ArUco, поднимает ArduCopter SITL + `fpv_handoff.py` +
    2x `barcode_reader.py` + живое 4-камерное окно Windows и запись MP4 + Excel `.xlsx`.
#>

param(
    [string]$UeDir = "",
    [string]$Map = "factory",
    [string]$OriginNed = "0.0,0.0,0.0",
    [double]$YawOffsetDeg = 0.0,
    [int]$PreviewPort = 5610,
    [switch]$ProbeOnly,
    [switch]$NoSpawn,
    [switch]$NoViewer
)

$ErrorActionPreference = "Stop"
$RepoWin = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$RepoWsl = "/mnt/c/CORTEXIS/inventory_drone"
$UprojectWin = Join-Path $RepoWin "ue5\Blocks\Blocks.uproject"
$SettingsTemplate = Join-Path $RepoWin "sim\ue5\settings_inventory.json"
$SettingsRuntime = Join-Path $RepoWin "ue5\Blocks\settings_inventory_runtime.json"
$LogDir = Join-Path $RepoWin "ue5\logs"
New-Item -ItemType Directory -Force -Path $LogDir | Out-Null

# 1. Автопоиск UnrealEditor.exe (UE 5.2)
$Candidates = @()
if ($UeDir) { $Candidates += (Join-Path $UeDir "Engine\Binaries\Win64\UnrealEditor.exe") }
$Candidates += @(
    "C:\Program Files\Epic Games\UE_5.2\Engine\Binaries\Win64\UnrealEditor.exe",
    "D:\Program Files\Epic Games\UE_5.2\Engine\Binaries\Win64\UnrealEditor.exe",
    "D:\Epic Games\UE_5.2\Engine\Binaries\Win64\UnrealEditor.exe",
    "C:\Games\UE_5.2\Engine\Binaries\Win64\UnrealEditor.exe"
)
$UeExe = $Candidates | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $UeExe) {
    Write-Host "[watch_ue5] Unreal Engine 5.2 не найден!" -ForegroundColor Red
    Write-Host "  Установите UE 5.2 через Epic Games Launcher (Library -> '+' -> 5.2.1)" -ForegroundColor Yellow
    Write-Host "  или передайте путь вручную: .\sim\ue5\watch_ue5.ps1 -UeDir 'D:\UE_5.2'" -ForegroundColor Yellow
    exit 2
}
if (-not (Test-Path $UprojectWin)) {
    Write-Host "[watch_ue5] Не найден проект: $UprojectWin" -ForegroundColor Red
    exit 2
}

# 2. Зачистка зависших процессов
Write-Host "[watch_ue5] Stopping stale UE5 / SITL / relay processes..." -ForegroundColor DarkGray
Get-Process -ErrorAction SilentlyContinue | Where-Object { $_.Name -match 'UnrealEditor|BlocksEditor' } | Stop-Process -Force -ErrorAction SilentlyContinue
Get-CimInstance Win32_Process -Filter "Name like '%python%'" -ErrorAction SilentlyContinue |
    Where-Object { $_.CommandLine -match 'servo_tcp2udp\.py' } |
    ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue }
wsl -d Ubuntu-22.04 -u imuzolev -- bash -c "pkill -f 'arducopter|servo_udp2tcp|ue5_bridge|fpv_handoff|barcode_reader' 2>/dev/null || true" | Out-Null

# 3. Определение IP WSL и патч UdpIp в runtime settings.json
$WslIp = (wsl -d Ubuntu-22.04 -u imuzolev -- hostname -I 2>$null).Trim().Split(" ")[0]
if (-not $WslIp) { $WslIp = "127.0.0.1" }
$cfgText = Get-Content $SettingsTemplate -Raw -Encoding UTF8
$cfgText = [regex]::Replace($cfgText, '("UdpIp":\s*")[^"]*(")', "`${1}$WslIp`${2}")
[System.IO.File]::WriteAllText($SettingsRuntime, $cfgText, (New-Object System.Text.UTF8Encoding($false)))
Write-Host "[watch_ue5] AirSim UdpIp -> $WslIp ($SettingsRuntime)" -ForegroundColor Cyan

# 4. Запуск Windows-половины servo-релея (TCP 9101 -> UDP 9012)
$relayWin = Start-Process -FilePath "py" -ArgumentList @(
    "-3",
    (Join-Path $RepoWin "sim\ue5\servo_tcp2udp.py"),
    "--tcp-port", "9101",
    "--udp-port", "9012"
) -WorkingDirectory $RepoWin -WindowStyle Hidden -PassThru

# 5. Запуск UE 5.2 в режиме -game (без тяжёлого Editor UI, сразу карта склада factory.umap)
$UeLog = Join-Path $LogDir "ue5_inventory_game.log"
Write-Host "[watch_ue5] Starting UE 5.2 ($Map) -> $UeExe" -ForegroundColor Green
$ueProc = Start-Process -FilePath $UeExe -ArgumentList @(
    "`"$UprojectWin`"",
    $Map,
    "-game",
    "-settings=`"$SettingsRuntime`"",
    "-windowed",
    "-ResX=1280",
    "-ResY=720",
    "-nosplash",
    "-log",
    "-abslog=`"$UeLog`""
) -WorkingDirectory (Split-Path -Parent $UprojectWin) -PassThru

$viewer = $null
if (-not $ProbeOnly -and -not $NoViewer) {
    Write-Host "[watch_ue5] Opening native Windows 4-view window (port $PreviewPort)..." -ForegroundColor Cyan
    $viewer = Start-Process -FilePath "pyw" -ArgumentList @(
        "-3",
        (Join-Path $RepoWin "sim\bridges\live_viewer.py"),
        "--host", "127.0.0.1",
        "--port", "$PreviewPort",
        "--layout", "corridor",
        "--wait-timeout", "120",
        "--linger-sec", "15"
    ) -WorkingDirectory $RepoWin -WindowStyle Normal -PassThru
}

$rc = 0
try {
    $extra = "--origin-ned $OriginNed --yaw-offset-deg $YawOffsetDeg --preview-port $PreviewPort --record-video"
    if ($ProbeOnly) { $extra += " --probe-only" }
    if ($NoSpawn) { $extra += " --no-spawn" }
    Write-Host "[watch_ue5] Launching WSL orchestrator (run_ue5_warehouse.py)..." -ForegroundColor Green
    wsl -d Ubuntu-22.04 -u imuzolev -- bash -c "cd $RepoWsl && python3 -u sim/ue5/run_ue5_warehouse.py $extra"
    $rc = $LASTEXITCODE
} finally {
    if ($relayWin -and -not $relayWin.HasExited) {
        Stop-Process -Id $relayWin.Id -Force -ErrorAction SilentlyContinue
    }
    if ($ueProc -and -not $ueProc.HasExited) {
        Stop-Process -Id $ueProc.Id -Force -ErrorAction SilentlyContinue
    }
}

exit $rc
