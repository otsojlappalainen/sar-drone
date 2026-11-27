# ESP32-S3 (no LoRa) — GNSS + Wi-Fi / BLE / CSI Bench Test (v2.0)

> **Not final product.** Bench test / debug harness for verifying the **Seeed Studio XIAO ESP32-S3** + **Waveshare LC76G GNSS** over USB, including live 2.4 GHz spectrum, passive BLE + Wi-Fi scanning, and moving-receiver localization.

---

## 1. Wiring (Seeed XIAO ESP32-S3 ↔ Waveshare LC76G)

See [`wiring_diagram.png`](wiring_diagram.png).

> **CRITICAL WAVESHARE CABLE WARNING:** On Waveshare's bundled 8-pin cable, **red is often NOT VCC and black is often NOT GND**. Always trace each wire back to the white silkscreen labels (`VCC`, `GND`, `TX`, `RX`) on the LC76G PCB!

| Waveshare LC76G Pin (PCB silkscreen) | XIAO ESP32-S3 Pin | Notes |
| :--- | :--- | :--- |
| **1: VCC** | **3V3** | Keeps UART logic safely at 3.3V |
| **2: GND** | **GND** | Common ground |
| **3: TX** | **D7** (`GPIO44` / RX) | Crossed: GNSS TX → ESP RX |
| **4: RX** | **D6** (`GPIO43` / TX) | Crossed: GNSS RX ← ESP TX |
| **5–8: PPS, RST, SDA, SCL** | *(leave unconnected)* | Tape/insulate loose ends |

---

## 2. What v2.0 Captures
- **Passive BLE scanning (`NimBLE-Arduino` 2.5):** Captures nearby phones, smartwatches, earbuds, and beacons (RSSI, Company ID / vendor name, Apple Continuity device type, advertised TX power, and structural payload fingerprint `B-xxxx` to survive 15-minute MAC rotations).
- **Passive Wi-Fi + CSI + Probe IE Fingerprinting:** Hops Ch 1–13 (`2400–2484 MHz`), hashes 802.11 Probe Request capability tags into `W-xxxx` fingerprints, and filters out adjacent-channel RSSI bleed using each transmitter's true primary channel.
- **GNSS (`Waveshare LC76G` @ `115200` baud):** Full multi-constellation NMEA parsing (GPS, Galileo, GLONASS, BeiDou, QZSS).
- **Live Localization (Differential-RSSI Bayesian Grid):** Click any row in the **Nearby Signals** table (or enable **Forest Mode** to pool all unknown BLE + Wi-Fi probes) and move >10 m to triangulate the target on the map.
- **Full Raw Logging:** Every raw JSON telemetry record (RF, CSI, BLE, Wi-Fi, GNSS, NMEA) is saved to `logs/session_*.jsonl`.

---

## 3. Flash & Run

```powershell
cd C:\study\sar_drone\ESP32-S3-no-LoRa\testing
powershell -ExecutionPolicy Bypass -File .\Flash-Firmware.ps1 -Port COM6
powershell -ExecutionPolicy Bypass -File .\Start-Test.ps1 -Port COM6
```

Opens **http://127.0.0.1:8780**.
