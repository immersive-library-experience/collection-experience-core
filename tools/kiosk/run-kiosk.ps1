<#
.SYNOPSIS
  Runs the CollectionKit Explorer as a kiosk: fullscreen on one monitor, restarted when it dies.

.DESCRIPTION
  A watchdog loop around the Explorer. The Explorer itself (with --kiosk) hides the cursor,
  keeps the display awake, exits with code 2 on an unhandled exception instead of showing a
  dialog, and writes explorer-crash.log next to the profile; this script logs every start and
  exit to kiosk.log and starts it again after a short pause (longer after repeated failures).
  Exit code 0 (Esc from the opening cloud) ends the loop — that is the operator's way out.

.EXAMPLE
  powershell -ExecutionPolicy Bypass -File tools/kiosk/run-kiosk.ps1 -Profile profiles/tijdbeeld/profile.json -Monitor 1

  Put that command in a shortcut in shell:startup for an unattended machine.
#>
param(
    [Parameter(Mandatory = $true)] [string] $Profile,
    [int] $Monitor = 0,
    [double] $UiScale = 0,
    [int] $OscPort = 0,
    [string] $Explorer = "",
    [string] $Telemetry = "",
    [switch] $Build,
    # draw on the CPU (the Explorer's --cpu) instead of the GPU surface
    [switch] $Cpu
)

$ErrorActionPreference = "Continue"
$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$log = Join-Path (Split-Path -Parent (Resolve-Path $Profile)) "kiosk.log"

if ($Explorer -eq "") {
    $Explorer = Join-Path $root "src/CollectionKit.Explorer/bin/Release/net10.0-windows/CollectionKit.Explorer.exe"
    if ($Build -or -not (Test-Path $Explorer)) {
        Write-Host "building the Explorer (Release)..."
        dotnet build (Join-Path $root "src/CollectionKit.Explorer") -c Release -v q --nologo
        if ($LASTEXITCODE -ne 0) { throw "build failed" }
    }
}

$profileDir = Split-Path -Parent (Resolve-Path $Profile)
# Telemetry (docs/monitoring-contract.md): the Explorer writes usage/heartbeat/alarm JSONL here,
# this script adds the exit alarms, and the monitor uploader (when monitor.json sits next to the
# profile and Python is available) ships it all to the Monitor service
if ($Telemetry -eq "") { $Telemetry = Join-Path $profileDir "telemetry" }
New-Item -ItemType Directory -Force $Telemetry | Out-Null
$monitorConfig = Join-Path $profileDir "monitor.json"
if (Test-Path $monitorConfig) {
    $python = Get-Command python -ErrorAction SilentlyContinue
    $uploader = Join-Path $root "tools/monitor/uploader.py"
    $already = Get-CimInstance Win32_Process | Where-Object { $_.Name -like 'python*' -and $_.CommandLine -like '*uploader.py*' }
    if ($python -and (Test-Path $uploader) -and -not $already) {
        Start-Process -FilePath $python.Source -ArgumentList @($uploader, "--config", $monitorConfig) -WorkingDirectory $root -WindowStyle Minimized
        Add-Content $log "$((Get-Date).ToString('s')) uploader started ($monitorConfig)"
    }
}
# Lidar touch plane (src/CollectionKit.Lidar): when the profile has a lidar.<installation>.json (42,
# etalage), the service runs as its own process beside the Explorer. Which installation this machine
# is stands in <profile>ctive.install; the service resolves it (no marker: the only one there is,
# or etalage with a warning). It reconnects by itself; here it only has to exist.
$lidarConfig = Get-ChildItem $profileDir -Filter "lidar.*.json" -ErrorAction SilentlyContinue |
    Where-Object { $_.Name -match '^lidar\.[A-Za-z0-9_-]+\.json$' -and $_.Name -notmatch '^lidar\.(mask|reference)\.json$' } |
    Select-Object -First 1
if ($lidarConfig) {
    $lidarExe = Join-Path $root "src/CollectionKit.Lidar/bin/Release/net10.0/CollectionKit.Lidar.exe"
    if (-not (Test-Path $lidarExe)) {
        & dotnet build (Join-Path $root "src/CollectionKit.Lidar") -c Release -v q --nologo | Out-Null
    }
    $lidarRuns = Get-Process -Name "CollectionKit.Lidar" -ErrorAction SilentlyContinue
    if ((Test-Path $lidarExe) -and -not $lidarRuns) {
        $lidarLog = Join-Path $profileDir "lidar.log"
        Start-Process -FilePath $lidarExe -ArgumentList @("--profile", $profileDir) -WorkingDirectory $root `
            -RedirectStandardOutput $lidarLog -RedirectStandardError (Join-Path $profileDir "lidar.err") -WindowStyle Hidden
        $install = Join-Path $profileDir "active.install"
        $which = if (Test-Path $install) { (Get-Content $install | Where-Object { $_.Trim() -and -not $_.Trim().StartsWith("#") } | Select-Object -First 1).Trim() } else { "no active.install: see lidar.log" }
        Add-Content $log "$((Get-Date).ToString('s')) lidar service started (installation: $which)"
    } elseif (-not (Test-Path $lidarExe)) {
        Add-Content $log "$((Get-Date).ToString('s')) a lidar installation config found but the lidar service did not build: touch through the glass is OFF"
    }
}
# Radar presence (sensors/sensor-service, collectionkit_sensors.radar_service): when the profile has a
# radar.<installation>.json, two or more LD2450s give who stands where in front of the window, as
# /person/* and /engage/* on the Explorer's OSC port. Same installation rules as the lidar
# (active.install); it finds the radars by their own ID and reconnects by itself.
$radarConfig = Get-ChildItem $profileDir -Filter "radar.*.json" -ErrorAction SilentlyContinue |
    Where-Object { $_.Name -match '^radar\.[A-Za-z0-9_-]+\.json$' } | Select-Object -First 1
if ($radarConfig) {
    $sensorDir = Join-Path $root "sensors/sensor-service"
    $radarPython = Join-Path $sensorDir ".venv/Scripts/python.exe"
    $radarRuns = Get-CimInstance Win32_Process | Where-Object { $_.Name -like 'python*' -and $_.CommandLine -like '*radar_service*' }
    if ((Test-Path $radarPython) -and -not $radarRuns) {
        Start-Process -FilePath $radarPython -ArgumentList @("-m", "collectionkit_sensors.radar_service", "--profile", $profileDir, "--telemetry", $Telemetry) `
            -WorkingDirectory $sensorDir -RedirectStandardOutput (Join-Path $profileDir "radar.log") `
            -RedirectStandardError (Join-Path $profileDir "radar.err") -WindowStyle Hidden
        Add-Content $log "$((Get-Date).ToString('s')) radar service started (see radar.log; live view http://localhost:7411/)"
    } elseif (-not (Test-Path $radarPython)) {
        Add-Content $log "$((Get-Date).ToString('s')) a radar installation config found but sensors/sensor-service has no .venv (run its run.ps1 once): presence is OFF"
    }
}
# Mid-360 (sensors/sensor-service, collectionkit_sensors.mid360_service): when the profile has a
# mid360.<installation>.json, one Livox Mid-360 above the window gives who stands where and the
# engaged visitor's arm gestures (/hand/0/*, /intent/*). It also sends presence unless its config
# says "presence": false; set that when the radars stay. Same installation rules as the lidar.
$midConfig = Get-ChildItem $profileDir -Filter "mid360.*.json" -ErrorAction SilentlyContinue |
    Where-Object { $_.Name -match '^mid360\.[A-Za-z0-9_-]+\.json$' } | Select-Object -First 1
if ($midConfig) {
    $sensorDir = Join-Path $root "sensors/sensor-service"
    $midPython = Join-Path $sensorDir ".venv/Scripts/python.exe"
    $midRuns = Get-CimInstance Win32_Process | Where-Object { $_.Name -like 'python*' -and $_.CommandLine -like '*mid360_service*' }
    if ((Test-Path $midPython) -and -not $midRuns) {
        Start-Process -FilePath $midPython -ArgumentList @("-m", "collectionkit_sensors.mid360_service", "--profile", $profileDir, "--telemetry", $Telemetry) `
            -WorkingDirectory $sensorDir -RedirectStandardOutput (Join-Path $profileDir "mid360.log") `
            -RedirectStandardError (Join-Path $profileDir "mid360.err") -WindowStyle Hidden
        Add-Content $log "$((Get-Date).ToString('s')) Mid-360 service started (see mid360.log; live view http://localhost:7413/)"
    } elseif (-not (Test-Path $midPython)) {
        Add-Content $log "$((Get-Date).ToString('s')) a Mid-360 installation config found but sensors/sensor-service has no .venv (run its run.ps1 once): arm gestures are OFF"
    }
}
function Write-Alarm([string] $event, [hashtable] $data) {
    $row = [ordered]@{ schema = 1; ts = (Get-Date).ToString("yyyy-MM-dd'T'HH:mm:sszzz"); instance = "kiosk"; kind = "alarm"; event = $event; data = $data }
    Add-Content (Join-Path $Telemetry ("alarms-" + (Get-Date).ToString("yyyyMMdd") + ".jsonl")) ($row | ConvertTo-Json -Compress -Depth 4)
}

$arguments = @("--profile", (Resolve-Path $Profile), "--kiosk", "--monitor", $Monitor, "--telemetry", $Telemetry)
if ($UiScale -gt 0) { $arguments += @("--ui-scale", $UiScale) }
if ($OscPort -gt 0) { $arguments += @("--osc-port", $OscPort) }
if ($Cpu) { $arguments += "--cpu" }

$failures = 0
while ($true) {
    $started = Get-Date
    Add-Content $log "$($started.ToString('s')) start  $Explorer $($arguments -join ' ')"
    $process = Start-Process -FilePath $Explorer -ArgumentList $arguments -WorkingDirectory $root -PassThru -Wait
    $code = $process.ExitCode
    $uptime = [int]((Get-Date) - $started).TotalSeconds
    Add-Content $log "$((Get-Date).ToString('s')) exit   code $code after ${uptime}s"
    if ($code -eq 0) { break }
    Write-Alarm "explorer_exit" @{ instance = "explorer"; code = $code; uptime_s = $uptime }
    # A crash within a minute of starting counts as repeated; back off so a broken bundle
    # doesn't spin the machine, but keep trying — the sync process may fix it
    if ($uptime -lt 60) { $failures++ } else { $failures = 0 }
    $pause = [Math]::Min(60, 3 * [Math]::Pow(2, [Math]::Min($failures, 4)))
    Start-Sleep -Seconds $pause
}
