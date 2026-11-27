param(
    [string]$Port = "",
    [switch]$CompileOnly
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$ArduinoCli = "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
$Sketch = Join-Path $Root "firmware\Esp32S3GnssRfTest"
$BuildDir = Join-Path $Root "build"
$Fqbn = "esp32:esp32:XIAO_ESP32S3:CDCOnBoot=default,USBMode=hwcdc,PSRAM=opi"

if (-not (Test-Path $ArduinoCli)) {
    throw "arduino-cli not found at $ArduinoCli"
}

Write-Host "Compiling Esp32S3GnssRfTest for Seeed XIAO ESP32-S3..." -ForegroundColor Cyan
& $ArduinoCli compile --fqbn $Fqbn --build-path $BuildDir $Sketch
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

if ($CompileOnly) {
    Write-Host "Compile succeeded (--CompileOnly set)." -ForegroundColor Green
    exit 0
}

if (-not $Port) {
    $boards = & $ArduinoCli board list --format json | ConvertFrom-Json
    foreach ($entry in $boards.detected_ports) {
        $addr = $entry.port.address
        $vid = $entry.port.properties.vid
        if ($vid -eq "0x303A" -or $vid -eq "303A") {
            $Port = $addr
            break
        }
    }
}

if (-not $Port) {
    Write-Host "Could not auto-detect XIAO ESP32-S3 port. Available ports:" -ForegroundColor Yellow
    & $ArduinoCli board list
    throw "Plug in the XIAO ESP32-S3 and rerun with: .\Flash-Firmware.ps1 -Port COMx"
}

Write-Host "Uploading to $Port..." -ForegroundColor Cyan
& $ArduinoCli upload --port $Port --fqbn $Fqbn --input-dir $BuildDir $Sketch
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
Write-Host "Upload complete! Run .\Start-Test.ps1 -Port $Port to open the console & web dashboard." -ForegroundColor Green
