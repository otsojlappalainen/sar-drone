# SAR Drone (ESP32-S3, no LoRa)

Search-and-rescue drone payload prototype using a **Seeed Studio XIAO ESP32-S3** (external 2.4 GHz antenna) and a **Waveshare LC76G GNSS** module.

## Contents
- [`ESP32-S3-no-LoRa/testing/`](ESP32-S3-no-LoRa/testing/) — Bench test firmware (passive 2.4 GHz Wi-Fi + CSI + BLE + GNSS NMEA), wiring diagram, shared USB console logger, and local web monitor.
- [`ESP32-S3-LoRa/testing/`](ESP32-S3-LoRa/testing/) — 2-board **Seeed XIAO ESP32-S3 + Wio-SX1262** LoRa Drone & Ground Receiver firmware (`868.1 MHz` full `G`/`S`/`W`/`B` telemetry streaming into the shared web monitor with packet-loss tracking and RSSI/SNR plot).
- [`Reviewed_2026-10-31_R2/`](Reviewed_2026-10-31_R2/) — Latest reviewed KiCad schematics (unrouted placement drafts, not ready to fabricate).
- [`SAR_XIAO_Carrier_Wired/`](SAR_XIAO_Carrier_Wired/) — Readable wired XIAO carrier schematic.

## Quick Setup (Bench Test)
1. **Wire XIAO ESP32-S3 ↔ Waveshare LC76G** (see [`wiring_diagram.png`](ESP32-S3-no-LoRa/testing/wiring_diagram.png)):
   - `LC76G VCC` → `XIAO 3V3`
   - `LC76G GND` → `XIAO GND`
   - `LC76G TX` → `XIAO D7 (GPIO44 / RX)`
   - `LC76G RX` → `XIAO D6 (GPIO43 / TX)`
   - *(Do not trust Waveshare wire colors — verify against the PCB silkscreen.)*
2. **Install dependencies:**
   - Arduino IDE / `arduino-cli` with **ESP32 Arduino core** (`esp32:esp32:XIAO_ESP32S3`) and **NimBLE-Arduino** (v2.x)
   - Python 3 + `pip install -r ESP32-S3-no-LoRa/testing/requirements.txt`
3. **Flash & run:**
   ```powershell
   cd ESP32-S3-no-LoRa\testing
   .\Flash-Firmware.ps1
   .\Start-Test.ps1
   ```
   Opens the live monitor at `http://127.0.0.1:8780`.
