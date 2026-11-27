# ESP32-S3 + Wio-SX1262 LoRa — Drone & Ground Receiver Bench Test (v2.1)

> **Not final product.** Bench test / debug harness for two **Seeed Studio XIAO ESP32-S3 & Wio-SX1262 Kits**, sharing the web monitor (`server.py` + `dashboard.html`) with `ESP32-S3-no-LoRa/testing/`.

## Architecture (2-Board Wireless Setup)
- **Drone Node (`firmware/Esp32S3LoRaGnssRfTest/`):** Runs passive 2.4 GHz Wi-Fi + CSI + BLE scanning + GNSS UART (`9600` / `115200` auto-baud) and streams compact telemetry frames over **868.1 MHz LoRa** (`SF8`, `BW 125 kHz`, `CR 4/5`, `+14 dBm`, `900 ms` cadence):
  - `G` — GNSS fix, coordinates, altitude, speed, HDOP, UTC time, and top 12 satellite SNR bars
  - `S` — Real 85-bin (`2400–2484 MHz`, 1 MHz / 1 dBm) CSI + Wi-Fi spectrum
  - `W` / `B` — Round-robin batches of detected Wi-Fi and BLE devices with fingerprints (`W-xxxx` / `B-xxxx`)
- **Ground Receiver (`firmware/Esp32S3LoRaGroundRx/`):** Listens on 868.1 MHz LoRa, decodes `G`/`S`/`W`/`B` frames, and emits the exact same JSONL protocol over USB into the shared web dashboard — including live **packet loss tracking** and a **LoRa RSSI/SNR signal-strength plot**.

## Hardware Pinout (XIAO ESP32-S3 + Wio-SX1262 B2B)

| Subsystem | Signal | ESP32-S3 GPIO | Notes |
| :--- | :--- | :--- | :--- |
| **Wio-SX1262 (B2B)** | `SCK` / `MISO` / `MOSI` | `GPIO7` (`D8`) / `GPIO8` (`D9`) / `GPIO9` (`D10`) | Shared SPI bus |
| **Wio-SX1262 (B2B)** | `CS` / `DIO1` / `BUSY` / `RST` | `GPIO41` / `GPIO39` / `GPIO40` / `GPIO42` | 1.8 V TCXO via DIO3 |
| **Wio-SX1262 (B2B)** | `RF_SW` (`RXEN`) | `GPIO38` | TX switch handled by `DIO2` |
| **GNSS (L76K / LC76G)** | `TX` → ESP RX / `RX` ← ESP TX | `D7` (`GPIO44`) / `D6` (`GPIO43`) | `3V3` / `GND`, auto-detects `9600` & `115200` baud |

## Flash & Run

```powershell
cd C:\sar_drone\ESP32-S3-LoRa\testing

# 1. Flash Drone node (with GNSS attached)
powershell -ExecutionPolicy Bypass -File .\Flash-Firmware.ps1 -Port COM4

# 2. Flash Ground Receiver node
powershell -ExecutionPolicy Bypass -File .\Flash-GroundRx.ps1 -Port COM6

# 3. Start shared web console on Ground Receiver
powershell -ExecutionPolicy Bypass -File .\Start-Test.ps1 -Port COM6
```

Opens the shared live monitor at **http://127.0.0.1:8780** with the **LoRa (Wio-SX1262)** panel, packet-loss counter, and RSSI/SNR history chart enabled automatically.
