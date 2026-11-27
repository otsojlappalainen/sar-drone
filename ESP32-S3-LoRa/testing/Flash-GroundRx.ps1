param(
    [string]$Port = "",
    [switch]$CompileOnly,
    [switch]$SkipCompile
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$ArduinoCli = "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
$Sketch = Join-Path $Root "firmware\Esp32S3LoRaGroundRx"
$BuildDir = Join-Path $Root "build_ground"
$Fqbn = "esp32:esp32:XIAO_ESP32S3:CDCOnBoot=default,USBMode=hwcdc,PSRAM=opi"

if (-not (Test-Path $ArduinoCli)) {
    $cmd = Get-Command arduino-cli -ErrorAction SilentlyContinue
    if ($cmd) { $ArduinoCli = $cmd.Source }
    else { throw "arduino-cli not found at $ArduinoCli or in PATH" }
}

if (-not $SkipCompile) {
    Write-Host "Compiling Esp32S3LoRaGroundRx for Seeed XIAO ESP32-S3 + Wio-SX1262..." -ForegroundColor Cyan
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
        if ($vid -in @("2886", "303A")) {
            $Port = $addr
            break
        }
    }
}

if (-not $Port) {
    throw "No XIAO ESP32-S3 port found. Pass -Port COMx explicitly."
}

$existingPorts = @(Get-CimInstance Win32_SerialPort -ErrorAction SilentlyContinue | Select-Object -ExpandProperty DeviceID)
Write-Host "Uploading Ground Receiver firmware to $Port..." -ForegroundColor Cyan
& $ArduinoCli upload --port $Port --fqbn $Fqbn --input-dir $BuildDir $Sketch
if ($LASTEXITCODE -ne 0) {
    Write-Host "Checking if 1200-baud touch switched COM port to ROM bootloader (VID 303A)..." -ForegroundColor Yellow
    Start-Sleep -Seconds 2
    $newPort = (Get-CimInstance Win32_SerialPort -ErrorAction SilentlyContinue | Where-Object {
        $_.PNPDeviceID -match "VID_303A" -and ($existingPorts -notcontains $_.DeviceID)
    } | Select-Object -First 1).DeviceID
    if ($newPort) {
        Write-Host "Retrying upload on newly-enumerated bootloader port $newPort..." -ForegroundColor Cyan
        & $ArduinoCli upload --port $newPort --fqbn $Fqbn --input-dir $BuildDir $Sketch
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    } else {
        Write-Host "No new bootloader port appeared. Hold BOOT, tap RESET, release BOOT on the Ground board and rerun." -ForegroundColor Yellow
        exit $LASTEXITCODE
    }
}
Write-Host "Ground Receiver upload complete!" -ForegroundColor Green
