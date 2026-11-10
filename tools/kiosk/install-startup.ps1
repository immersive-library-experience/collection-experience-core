<#
.SYNOPSIS
  Puts the kiosk watchdog in the current user's Startup folder (or removes it again).

.DESCRIPTION
  Creates "CollectionKit kiosk.lnk" in shell:startup that runs tools/kiosk/run-kiosk.ps1 with
  the given profile, monitor and ui-scale, hidden, so an unattended machine comes up on the
  wall after every login. Pair it with Windows auto-login on the demo account. Run once, as
  that user; -Remove deletes the shortcut.

.EXAMPLE
  powershell -ExecutionPolicy Bypass -File tools/kiosk/install-startup.ps1 -Profile profiles/tijdbeeld/profile.json -Monitor 0 -UiScale 1.5
  powershell -ExecutionPolicy Bypass -File tools/kiosk/install-startup.ps1 -Remove
#>
param(
    [string] $Profile = "",
    [int] $Monitor = 0,
    [double] $UiScale = 0,
    [int] $OscPort = 0,
    [switch] $Remove
)

$link = Join-Path ([Environment]::GetFolderPath("Startup")) "CollectionKit kiosk.lnk"
if ($Remove) {
    if (Test-Path $link) { Remove-Item $link; "removed $link" } else { "nothing to remove at $link" }
    exit 0
}
if ($Profile -eq "") { throw "-Profile is required (or use -Remove)" }

$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$script = Join-Path $PSScriptRoot "run-kiosk.ps1"
$profilePath = (Resolve-Path $Profile).Path
$arguments = "-NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File `"$script`" -Profile `"$profilePath`" -Monitor $Monitor"
if ($UiScale -gt 0) { $arguments += " -UiScale $UiScale" }
if ($OscPort -gt 0) { $arguments += " -OscPort $OscPort" }

$shell = New-Object -ComObject WScript.Shell
$shortcut = $shell.CreateShortcut($link)
$shortcut.TargetPath = (Get-Command powershell.exe).Source
$shortcut.Arguments = $arguments
$shortcut.WorkingDirectory = $root
$shortcut.Description = "CollectionKit Explorer kiosk (watchdog)"
$shortcut.Save()
"installed $link"
"  powershell $arguments"
