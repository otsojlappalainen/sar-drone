param(
    [string]$Port = "",
    [switch]$CompileOnly,
    [switch]$SkipCompile
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$ArduinoCli = "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
$Sketch = Join-Path $Root "firmware\Esp32S3LoRaGnssRfTest"
$BuildDir = Join-Path $Root "build"
$Fqbn = "esp32:esp32:XIAO_ESP32S3:CDCOnBoot=default,USBMode=hwcdc,PSRAM=opi"

if (-not (Test-Path $ArduinoCli)) {
    $cmd = Get-Command arduino-cli -ErrorAction SilentlyContinue
    if ($cmd) { $ArduinoCli = $cmd.Source }
    else { throw "arduino-cli not found at $ArduinoCli or in PATH" }
}

if (-not $SkipCompile) {
    Write-Host "Compiling Esp32S3LoRaGnssRfTest for Seeed XIAO ESP32-S3 + Wio-SX1262..." -ForegroundColor Cyan
    & $ArduinoCli compile --fqbn $Fqbn --build-path $BuildDir $Sketch
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

if ($CompileOnly) {
    Write-Host "Compile succeeded (--CompileOnly set)." -ForegroundColor Green
    exit 0
}

if (-not $Port) {
    $boards = & $ArduinoCli board list --format json | ConvertFrom-Json
    foreach ($entry in $boards.detected_ports) {
        $addr = $entry.port.address
        $vid = ($entry.port.properties.vid -replace '^0x', '').ToUpper()
        if ($vid -in @("303A", "2886")) {
            $Port = $addr
            break
        }
    }
}

if (-not $Port) {
    $wmi = Get-CimInstance Win32_SerialPort -ErrorAction SilentlyContinue | Where-Object {
        $_.PNPDeviceID -match "VID_303A|VID_2886"
    } | Select-Object -First 1
    if ($wmi) { $Port = $wmi.DeviceID }
}

if (-not $Port) {
    Write-Host "Could not auto-detect XIAO ESP32-S3 port. Available ports:" -ForegroundColor Yellow
    & $ArduinoCli board list
    throw "Plug in the XIAO ESP32-S3 + Wio-SX1262 and rerun with: .\Flash-Firmware.ps1 -Port COMx"
}

Write-Host "Uploading to $Port..." -ForegroundColor Cyan
& $ArduinoCli upload --port $Port --fqbn $Fqbn --input-dir $BuildDir $Sketch
if ($LASTEXITCODE -ne 0) {
    Write-Host "Tip: If switching from factory Meshtastic/TinyUSB firmware, hold BOOT, tap RESET, release BOOT, then rerun." -ForegroundColor Yellow
    exit $LASTEXITCODE
}
Write-Host "Upload complete! Run .\Start-Test.ps1 to open the shared console & web dashboard." -ForegroundColor Green
