param(
    [string]$Port = "",
    [int]$HttpPort = 8780,
    [switch]$ShowNmea,
    [switch]$NoBrowser
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$LocalVenv = Join-Path $Root ".venv\Scripts\python.exe"
$LegacyVenv = Join-Path (Split-Path -Parent (Split-Path -Parent $Root)) "wifi_monitor\.venv\Scripts\python.exe"

if (Test-Path $LocalVenv) { $Python = $LocalVenv }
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
