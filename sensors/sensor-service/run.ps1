# Start the sensor-service from the repo (creates the venv on first run).
param([Parameter(ValueFromRemainingArguments = $true)] $Args)
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
if (-not (Test-Path "$here\.venv\Scripts\python.exe")) {
    python -m venv "$here\.venv"
    & "$here\.venv\Scripts\python.exe" -m pip install -r "$here\requirements.txt"
}
& "$here\.venv\Scripts\python.exe" -m collectionkit_sensors @Args
