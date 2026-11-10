# Which lidar installation is this machine? Shows it, or sets it.
#
#   tools/kiosk/set-install.ps1 -Profile profiles/beeldengeluid            shows the current one and what there is
#   tools/kiosk/set-install.ps1 -Profile profiles/beeldengeluid -Install 42
#
# A profile keeps one lidar config per installation, lidar.<installation>.json (42 = the desk set-up,
# etalage = the shop window), tracked in git like the env.<name>.json files of the TU Delft wall.
# <profile>\active.install says which one THIS machine uses; it is not tracked. The lidar service
# reads it at its start (--profile), so restart the service after a change.
param(
    [Parameter(Mandatory = $true)] [string] $Profile,
    [string] $Install = ""
)

$profileDir = (Resolve-Path $Profile).Path
$marker = Join-Path $profileDir "active.install"
# lidar.<name>.json, radar.<name>.json (the radar presence service) and mid360.<name>.json (the Mid-360
# service) share the installation names
$available = Get-ChildItem $profileDir -Filter "*.json" |
    Where-Object { $_.Name -match '^(lidar|radar|mid360)\.([A-Za-z0-9_-]+)\.json$' -and $Matches[2] -notin @("mask", "reference") } |
    ForEach-Object { $_.Name -replace '^(lidar|radar|mid360)\.', '' -replace '\.json$', '' } | Sort-Object -Unique

if (-not $available) { Write-Error "no lidar.<installation>.json, radar.<installation>.json or mid360.<installation>.json in $profileDir"; exit 2 }

if ($Install -eq "") {
    $current = if (Test-Path $marker) { (Get-Content $marker | Where-Object { $_.Trim() -and -not $_.Trim().StartsWith("#") } | Select-Object -First 1) } else { $null }
    if ($current) { "this machine: $($current.Trim())" } else { "this machine does not say (no active.install): the service takes the only installation, or etalage" }
    "installations of this profile: $($available -join ', ')"
    exit 0
}

$match = $available | Where-Object { $_ -ieq $Install } | Select-Object -First 1
if (-not $match) { Write-Error "there is no lidar.$Install.json, radar.$Install.json or mid360.$Install.json in $profileDir (installations here: $($available -join ', '))"; exit 2 }

Set-Content -Path $marker -Encoding utf8 -Value @(
    "# Which installation this machine is: lidar.<name>.json / radar.<name>.json / mid360.<name>.json in this folder. Not tracked.",
    $match
)
"this machine is now: $match  (restart the lidar, radar and Mid-360 services)"
