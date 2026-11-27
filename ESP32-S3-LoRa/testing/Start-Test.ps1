param(
    [string]$Port = "",
    [int]$HttpPort = 8780,
    [switch]$ShowNmea,
    [switch]$NoBrowser
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$RepoRoot = Split-Path -Parent (Split-Path -Parent $Root)
$SharedServer = Join-Path $RepoRoot "ESP32-S3-no-LoRa\testing\server.py"

$RepoVenv = Join-Path $RepoRoot ".venv\Scripts\python.exe"
$LocalVenv = Join-Path $Root ".venv\Scripts\python.exe"
$SharedVenv = Join-Path $RepoRoot "ESP32-S3-no-LoRa\testing\.venv\Scripts\python.exe"

if (Test-Path $RepoVenv) { $Python = $RepoVenv }
elseif (Test-Path $LocalVenv) { $Python = $LocalVenv }
elseif (Test-Path $SharedVenv) { $Python = $SharedVenv }
else { $Python = "python" }

$ArgsList = @(
    "-u",
    $SharedServer,
    "--http-port", "$HttpPort"
)
if ($Port) { $ArgsList += @("--port", $Port) }
if ($ShowNmea) { $ArgsList += "--show-nmea" }

if (-not $NoBrowser) {
    Start-Process "http://127.0.0.1:$HttpPort"
}

& $Python @ArgsList
