param(
    [string]$Port = "",
    [int]$HttpPort = 8780,
    [switch]$ShowNmea,
    [switch]$NoBrowser
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$RepoRoot = Split-Path -Parent (Split-Path -Parent $Root)
$RepoVenv = Join-Path $RepoRoot ".venv\Scripts\python.exe"
$LocalVenv = Join-Path $Root ".venv\Scripts\python.exe"
$LegacyVenv = Join-Path $RepoRoot "wifi_monitor\.venv\Scripts\python.exe"

if (Test-Path $RepoVenv) { $Python = $RepoVenv }
elseif (Test-Path $LocalVenv) { $Python = $LocalVenv }
elseif (Test-Path $LegacyVenv) { $Python = $LegacyVenv }
else { $Python = "python" }

$ArgsList = @(
    "-u",
    (Join-Path $Root "server.py"),
    "--http-port", "$HttpPort"
)
if ($Port) { $ArgsList += @("--port", $Port) }
if ($ShowNmea) { $ArgsList += "--show-nmea" }

if (-not $NoBrowser) {
    Start-Process "http://127.0.0.1:$HttpPort"
}

& $Python @ArgsList
