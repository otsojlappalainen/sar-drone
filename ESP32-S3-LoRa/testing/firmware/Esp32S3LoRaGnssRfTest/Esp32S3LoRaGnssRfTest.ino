#include <Arduino.h>
#include <NimBLEDevice.h>
#include <RadioLib.h>
#include <SPI.h>
#include <esp_event.h>
#include <esp_mac.h>
#include <esp_netif.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// =============================================================================
// SAR Drone Test Bench v2.1 (ESP32-S3 + Wio-SX1262 LoRa) — NOT FINAL PRODUCT
// Board:  Seeed Studio XIAO ESP32-S3 + Wio-SX1262 B2B Kit (native USB HWCDC)
// LoRa:   SX1262 via B2B SPI (SCK=7, MISO=8, MOSI=9, CS=41, DIO1=39, BUSY=40,
//         RST=42, RF_SW/RXEN=38, DIO2=RF_SW TX, 1.8V TCXO)
// GNSS:   Optional Waveshare LC76G over UART1 (D7/GPIO44 = RX, D6/GPIO43 = TX)
// RF:     Passive 2.4 GHz Wi-Fi (promiscuous + CSI + Probe IE fingerprint +
//         primary-channel bleed filtering) + Passive BLE (NimBLE 2.x)
// =============================================================================

constexpr int GNSS_RX_PIN = D7;
constexpr int GNSS_TX_PIN = D6;
constexpr uint32_t DEFAULT_GNSS_BAUD = 9600;     // Auto-detects 9600 (L76K) or 115200 (LC76G)

// ---- Wio-SX1262 B2B pins on Seeed XIAO ESP32-S3 ----
constexpr int LORA_SCK_PIN  = 7;   // D8
constexpr int LORA_MISO_PIN = 8;   // D9
constexpr int LORA_MOSI_PIN = 9;   // D10
constexpr int LORA_CS_PIN   = 41;
constexpr int LORA_DIO1_PIN = 39;
constexpr int LORA_BUSY_PIN = 40;
constexpr int LORA_RST_PIN  = 42;
constexpr int LORA_RXEN_PIN = 38;  // RF switch RX enable (DIO2 drives TX)

constexpr uint8_t LAST_CHANNEL = 13;
uint32_t dwellMs = 110;                         // ~1.43 s per full 13-ch sweep (adjustable via DWELL <ms>)
constexpr int SPEC_MIN_MHZ = 2400;
constexpr int SPEC_MAX_MHZ = 2484;
constexpr int SPEC_BINS = SPEC_MAX_MHZ - SPEC_MIN_MHZ + 1;
constexpr int8_t NO_SIGNAL_DBM = -127;

constexpr size_t MAX_WIFI_DEVICES = 96;
constexpr size_t MAX_BLE_DEVICES = 96;
constexpr size_t MAX_SATS = 48;
constexpr size_t PKT_QUEUE_LEN = 256;
constexpr size_t CSI_QUEUE_LEN = 16;
constexpr size_t BLE_QUEUE_LEN = 64;

constexpr uint8_t EV_BEACON  = 1 << 0;
constexpr uint8_t EV_FROM_DS = 1 << 1;
constexpr uint8_t EV_TO_DS   = 1 << 2;
constexpr uint8_t EV_PROBE   = 1 << 3;
constexpr uint8_t EV_ASSOC   = 1 << 4;
constexpr uint8_t EV_DIRECT  = 1 << 5;

HardwareSerial GnssSerial(1);
SX1262 loraRadio = new Module(LORA_CS_PIN, LORA_DIO1_PIN, LORA_RST_PIN, LORA_BUSY_PIN);

// ---- LoRa state ----
enum LoraRunMode : uint8_t {
  LORA_MODE_ERR = 0,
  LORA_MODE_IDLE = 1,
  LORA_MODE_RX = 2,
  LORA_MODE_TX = 3
};

struct LoraState {
  bool enabled = false;
  int16_t initCode = RADIOLIB_ERR_UNKNOWN;
  LoraRunMode mode = LORA_MODE_ERR;
  float freqMhz = 868.1f;         // EU868 (Finland) default
  float bwKhz = 125.0f;
  uint8_t sf = 8;
  uint8_t cr = 5;                 // 4/5 (fast SAR telemetry + multi-km link budget)
  uint8_t syncWord = RADIOLIB_SX126X_SYNC_WORD_PRIVATE;
  int8_t powerDbm = 14;           // EU868 standard limit
  bool beaconEnabled = true;      // Auto-stream G/S/W/B telemetry frames to Ground RX
  uint32_t beaconIntervalMs = 900;
  uint32_t lastBeaconMs = 0;
  uint8_t streamPhase = 0;        // 0=G, 1=S, 2=W, 3=B, 4=W, 5=B
  uint8_t wifiPage = 0;
  uint8_t blePage = 0;
  uint32_t streamSeq = 0;
  uint32_t txStartMs = 0;
  uint32_t txCount = 0;
  uint32_t rxCount = 0;
  uint32_t rxErrors = 0;
  float instRssiDbm = NAN;
  float lastRxRssi = NAN;
  float lastRxSnr = NAN;
  float lastRxFreqErr = NAN;
  char pendingTxPayload[240] = "";
};

LoraState lora;
volatile bool loraIrqFlag = false;
char nodeTag[7] = "000000";

// ---- Wi-Fi promiscuous packet queue item ----
struct PktObs {
  uint8_t mac[6];
  uint8_t bssid[6];
  int8_t rssi;
  int8_t noiseFloor;
  uint8_t channel;       // channel radio was tuned to
  uint8_t dsChannel;     // advertised primary channel from DS IE (0 if absent)
  uint8_t type;          // 0=mgmt, 1=ctrl, 2=data
  uint8_t subtype;       // 4=probe req, 5=probe resp, 8=beacon
  uint8_t evidence;      // EV_* role bitmask
  uint16_t seqNum;       // 12-bit 802.11 sequence number
  uint32_t ieHash;       // Probe Request IE capability fingerprint
  uint8_t ssidLen;
  bool hasSsid;
  uint8_t ssid[32];
  uint32_t at;
};

// ---- Wi-Fi CSI queue item ----
struct CsiObs {
  int8_t rssi;
  int8_t noiseFloor;
  uint8_t channel;
  bool firstWordInvalid;
  uint16_t len;
  int8_t buf[128];
  uint32_t at;
};

// ---- BLE passive advertisement queue item ----
struct BleObs {
  char macStr[18];
  uint8_t addrType;      // 0=public, 1=random
  uint8_t randSubtype;   // 0=n/a, 1=static, 2=rpa, 3=nrpa
  int8_t rssi;
  int8_t txPower;        // -127 if absent
  uint16_t companyId;    // 0xFFFF if absent
  uint8_t appleType;     // Continuity subtype if companyId==0x004C, else 0
  uint16_t serviceUuid;  // 16-bit service UUID if present, else 0
  uint32_t fpHash;       // structural payload fingerprint
  char name[28];
  uint32_t at;
};

struct WifiDeviceInfo {
  uint8_t mac[6];
  uint8_t bssid[6];
  uint8_t ssid[32];
  uint8_t ssidLen;
  bool hasSsid;
  bool used;
  uint8_t evidence;      // EV_* bitmask for Router / Client / Probe / Direct
  uint8_t primaryCh;     // true primary channel (from DS IE or strongest channel)
  int8_t primaryRssi;    // latest RSSI on primary channel (bleed-filtered!)
  int8_t bestRssi;       // strongest RSSI ever heard
  int32_t primaryRssiSum;
  uint32_t primaryPkts;
  uint32_t totalPkts;
  uint32_t bleedPkts;
  uint16_t lastSeq;
  uint32_t ieHash;
  uint32_t lastSeen;
};

struct BleDeviceInfo {
  char macStr[18];
  uint8_t addrType;
  uint8_t randSubtype;
  int8_t rssi;
  int8_t bestRssi;
  int8_t txPower;
  uint16_t companyId;
  uint8_t appleType;
  uint16_t serviceUuid;
  uint32_t fpHash;
  char name[28];
  uint32_t packets;
  uint32_t lastSeen;
  bool used;
};

struct ChannelStats {
  uint32_t packets;
  uint32_t csiCount;
  int8_t maxRssi;
  int32_t noiseSum;
  uint32_t noiseCount;
  uint32_t lastSeen;
};

struct SpectrumBin {
  float dbm;
  uint32_t updatedAt;
  bool fromCsi;
};

struct SatInfo {
  char talker[3];
  uint16_t prn;
  int16_t elev;
  int16_t azim;
  int16_t snr;
  uint32_t updatedAt;
  bool used;
};

struct GnssState {
  uint32_t baud = DEFAULT_GNSS_BAUD;
  uint32_t uartBytes = 0;
  uint32_t nmeaOk = 0;
  uint32_t nmeaBadCs = 0;
  uint32_t lastByteMs = 0;
  uint32_t lastSentenceMs = 0;
  bool hasFix = false;
  bool rmcValid = false;
  uint8_t fixQuality = 0;
  uint8_t fixMode = 1;
  double lat = 0.0;
  double lon = 0.0;
  bool hasLatLon = false;
  float altM = NAN;
  float speedKmh = NAN;
  float courseDeg = NAN;
  uint8_t satsUsed = 0;
  float pdop = NAN;
  float hdop = NAN;
  float vdop = NAN;
  char utcTime[16] = "";
  char utcDate[16] = "";
};

QueueHandle_t pktQueue = nullptr;
QueueHandle_t csiQueue = nullptr;
QueueHandle_t bleQueue = nullptr;

WifiDeviceInfo wifiDevices[MAX_WIFI_DEVICES] = {};
BleDeviceInfo bleDevices[MAX_BLE_DEVICES] = {};
ChannelStats chStats[LAST_CHANNEL + 1] = {};
SpectrumBin specBins[SPEC_BINS] = {};
SatInfo sats[MAX_SATS] = {};
GnssState gnss;

int8_t lastCsiChannel = 0;
int8_t lastCsiRssi = NO_SIGNAL_DBM;
int8_t lastCsiNoise = -95;
uint32_t lastCsiMs = 0;
float lastCsiAmp[64] = {};
bool hasLastCsi = false;

volatile uint32_t totalPackets = 0;
volatile uint32_t totalCsiFrames = 0;
volatile uint32_t totalBlePackets = 0;
volatile uint32_t pktDropped = 0;
volatile uint32_t csiDropped = 0;
volatile uint32_t bleDropped = 0;

uint8_t currentChannel = 1;
bool hopping = true;
bool paused = false;
bool csiEnabled = false;
bool bleEnabled = false;
bool streamNmea = true;

uint32_t lastHopMs = 0;
uint32_t lastRfEmitMs = 0;
uint32_t lastGnssEmitMs = 0;
uint32_t lastDevEmitMs = 0;
uint32_t lastBleEmitMs = 0;
uint32_t lastNmeaEmitMs = 0;
uint32_t lastLoraEmitMs = 0;

char usbCmdBuf[220];
size_t usbCmdLen = 0;
char nmeaLineBuf[160];
size_t nmeaLineLen = 0;

// ---- Helpers ----
static inline uint32_t fnv1aUpdate(uint32_t h, uint8_t b) {
  h ^= b;
  return h * 16777619UL;
}

static void printMac(const uint8_t *mac) {
  Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static void printJsonEscaped(const char *s) {
  Serial.print('"');
  for (; *s; ++s) {
    unsigned char c = static_cast<unsigned char>(*s);
    if (c == '"' || c == '\\') {
      Serial.print('\\');
      Serial.print(static_cast<char>(c));
    } else if (c >= 0x20 && c < 0x7F) {
      Serial.print(static_cast<char>(c));
    }
  }
  Serial.print('"');
}

static void printFloatOrNull(float v, int decimals = 2) {
  if (isnan(v) || isinf(v)) Serial.print("null");
  else Serial.print(v, decimals);
}

static void printDoubleOrNull(bool valid, double v, int decimals = 7) {
  if (!valid || isnan(v) || isinf(v)) Serial.print("null");
  else Serial.print(v, decimals);
}

static bool validUnicast(const uint8_t *mac) {
  static const uint8_t zero[6] = {};
  return !(mac[0] & 1) && memcmp(mac, zero, 6) != 0;
}

static int channelToFreqMhz(uint8_t ch) {
  if (ch >= 1 && ch <= 13) return 2407 + 5 * ch;
  return 2412;
}

static const char *loraModeStr(LoraRunMode m) {
  switch (m) {
    case LORA_MODE_IDLE: return "idle";
    case LORA_MODE_RX:   return "rx";
    case LORA_MODE_TX:   return "tx";
    default:             return "err";
  }
}

// ---- Forward Declarations ----
static void emitLoraStatus();

// ---- LoRa SX1262 (Wio-SX1262 B2B) ----
static void IRAM_ATTR onLoraDio1() {
  loraIrqFlag = true;
}

static bool startLoraReceive() {
  if (!lora.enabled) return false;
  loraIrqFlag = false;
  int16_t st = loraRadio.startReceive();
  if (st == RADIOLIB_ERR_NONE) {
    lora.mode = LORA_MODE_RX;
    return true;
  }
  lora.mode = LORA_MODE_IDLE;
  Serial.printf("{\"kind\":\"error\",\"message\":\"LoRa startReceive failed: %d\"}\n", st);
  return false;
}

static void emitLoraPacket(const char *dir, const char *payload, size_t len,
                           float rssi, float snr, float freqErr) {
  Serial.printf("{\"kind\":\"lora_pkt\",\"uptime_ms\":%lu,\"dir\":\"%s\",\"len\":%u,\"freq_mhz\":%.2f,\"sf\":%u,\"rssi\":",
                (unsigned long)millis(), dir, static_cast<unsigned int>(len),
                lora.freqMhz, lora.sf);
  printFloatOrNull(rssi, 1);
  Serial.print(",\"snr\":");
  printFloatOrNull(snr, 2);
  Serial.print(",\"freq_err_hz\":");
  printFloatOrNull(freqErr, 1);
  Serial.print(",\"text\":");
  printJsonEscaped(payload);
  Serial.println('}');
}

static bool startLoraTransmit(const char *payload) {
  if (!lora.enabled) {
    Serial.println("{\"kind\":\"error\",\"message\":\"LoRa radio not initialized\"}");
    return false;
  }
  if (lora.mode == LORA_MODE_TX) {
    Serial.println("{\"kind\":\"error\",\"message\":\"LoRa TX already in progress\"}");
    return false;
  }
  size_t len = strlen(payload);
  if (len == 0) return false;
  if (len >= sizeof(lora.pendingTxPayload)) len = sizeof(lora.pendingTxPayload) - 1;
  memcpy(lora.pendingTxPayload, payload, len);
  lora.pendingTxPayload[len] = '\0';

  loraIrqFlag = false;
  int16_t st = loraRadio.startTransmit(reinterpret_cast<uint8_t *>(lora.pendingTxPayload), len);
  if (st == RADIOLIB_ERR_NONE) {
    lora.mode = LORA_MODE_TX;
    lora.txStartMs = millis();
    return true;
  }
  Serial.printf("{\"kind\":\"error\",\"message\":\"LoRa startTransmit failed: %d\"}\n", st);
  startLoraReceive();
  return false;
}

static void sanitizeField(const char *in, size_t inLen, char *out, size_t maxOut) {
  size_t j = 0;
  for (size_t i = 0; i < inLen && j + 1 < maxOut; ++i) {
    unsigned char c = static_cast<unsigned char>(in[i]);
    if (c >= 0x20 && c < 0x7F && c != '|' && c != ';' && c != ',') {
      out[j++] = static_cast<char>(c);
    }
  }
  out[j] = '\0';
}

static void buildGnssTelemetryFrame(char *out, size_t outSz) {
  const uint32_t now = millis();
  int visibleCount = 0;
  int satIdxs[MAX_SATS];
  int satCnt = 0;
  for (int i = 0; i < static_cast<int>(MAX_SATS); ++i) {
    if (sats[i].used && now - sats[i].updatedAt <= 8000) {
      ++visibleCount;
      if (sats[i].snr > 0) satIdxs[satCnt++] = i;
    }
  }
  // Sort satellites by strongest SNR first
  for (int i = 0; i < satCnt; ++i) {
    for (int j = i + 1; j < satCnt; ++j) {
      if (sats[satIdxs[j]].snr > sats[satIdxs[i]].snr) {
        int tmp = satIdxs[i]; satIdxs[i] = satIdxs[j]; satIdxs[j] = tmp;
      }
    }
  }

  char satBuf[116] = "";
  size_t spos = 0;
  int maxSats = satCnt > 12 ? 12 : satCnt;
  for (int i = 0; i < maxSats; ++i) {
    const auto &s = sats[satIdxs[i]];
    int n = snprintf(satBuf + spos, sizeof(satBuf) - spos, "%s%s%u:%d",
                     i ? "," : "", s.talker, s.prn, s.snr);
    if (n <= 0 || spos + static_cast<size_t>(n) >= sizeof(satBuf) - 1) break;
    spos += n;
  }

  int32_t noiseSum = 0;
  uint32_t noiseCnt = 0;
  for (int ch = 1; ch <= LAST_CHANNEL; ++ch) {
    noiseSum += chStats[ch].noiseSum;
    noiseCnt += chStats[ch].noiseCount;
  }
  float avgNoise = noiseCnt > 0 ? static_cast<float>(noiseSum) / noiseCnt : -95.0f;

  char altBuf[16] = "";
  char spdBuf[16] = "";
  char hdopBuf[16] = "";
  if (!isnan(gnss.altM) && !isinf(gnss.altM)) snprintf(altBuf, sizeof(altBuf), "%.1f", gnss.altM);
  if (!isnan(gnss.speedKmh) && !isinf(gnss.speedKmh)) snprintf(spdBuf, sizeof(spdBuf), "%.1f", gnss.speedKmh);
  if (!isnan(gnss.hdop) && !isinf(gnss.hdop)) snprintf(hdopBuf, sizeof(hdopBuf), "%.2f", gnss.hdop);

  char utcShort[8] = "";
  if (strlen(gnss.utcTime) >= 6) {
    memcpy(utcShort, gnss.utcTime, 6);
    utcShort[6] = '\0';
  }

  snprintf(out, outSz, "G|%s|%lu|%u|%u|%.6f|%.6f|%s|%s|%s|%u|%d|%.1f|%lu|%lu|%u|%s|%s",
           nodeTag, (unsigned long)(++lora.streamSeq),
           gnss.hasFix ? 1U : 0U, gnss.fixMode,
           gnss.hasLatLon ? gnss.lat : 0.0,
           gnss.hasLatLon ? gnss.lon : 0.0,
           altBuf, spdBuf, hdopBuf,
           gnss.satsUsed, visibleCount, avgNoise,
           (unsigned long)totalPackets, (unsigned long)totalBlePackets,
           currentChannel, utcShort, satBuf);
}

static void buildSpectrumTelemetryFrame(char *out, size_t outSz) {
  const uint32_t now = millis();
  int32_t noiseSum = 0;
  uint32_t noiseCnt = 0;
  for (int ch = 1; ch <= LAST_CHANNEL; ++ch) {
    noiseSum += chStats[ch].noiseSum;
    noiseCnt += chStats[ch].noiseCount;
  }
  float avgNoise = noiseCnt > 0 ? static_cast<float>(noiseSum) / noiseCnt : -95.0f;

  // Encode all 85 bins (2400..2484 MHz) as 1 char each:
  // ' ' (32) = null/stale; '!' (33) .. 'z' (122) = -110 dBm .. -21 dBm (1 dB/step)
  char enc[SPEC_BINS + 1];
  for (int i = 0; i < SPEC_BINS; ++i) {
    const SpectrumBin &b = specBins[i];
    if (b.updatedAt > 0 && now - b.updatedAt <= 4500) {
      float age = (now - b.updatedAt) / 1000.0f;
      float val = b.dbm;
      if (age > 1.5f) {
        float frac = (age - 1.5f) / 3.0f;
        if (frac > 1.0f) frac = 1.0f;
        val = val + frac * (avgNoise - val);
      }
      int iv = lroundf(val);
      if (iv < -110) iv = -110;
      if (iv > -21) iv = -21;
      enc[i] = static_cast<char>(33 + (iv + 110));
    } else {
      enc[i] = ' ';
    }
  }
  enc[SPEC_BINS] = '\0';

  snprintf(out, outSz, "S|%s|%lu|%u|%.1f|%lu|%lu|%lu|%s",
           nodeTag, (unsigned long)(++lora.streamSeq),
           currentChannel, avgNoise,
           (unsigned long)totalPackets, (unsigned long)totalCsiFrames,
           (unsigned long)totalBlePackets, enc);
}

static bool buildWifiTelemetryFrame(char *out, size_t outSz, size_t batchIdx) {
  const uint32_t now = millis();
  int idxs[MAX_WIFI_DEVICES];
  int cnt = 0;
  for (int i = 0; i < static_cast<int>(MAX_WIFI_DEVICES); ++i) {
    const auto &d = wifiDevices[i];
    if (!d.used || now - d.lastSeen > 15000 || d.primaryRssi == NO_SIGNAL_DBM) continue;
    idxs[cnt++] = i;
  }
  if (cnt == 0) return false;

  // Sort: probes first, then strongest RSSI
  for (int i = 0; i < cnt; ++i) {
    for (int j = i + 1; j < cnt; ++j) {
      const auto &a = wifiDevices[idxs[i]];
      const auto &b = wifiDevices[idxs[j]];
      bool aProbe = (a.evidence == EV_PROBE);
      bool bProbe = (b.evidence == EV_PROBE);
      if ((bProbe && !aProbe) || (aProbe == bProbe && b.primaryRssi > a.primaryRssi)) {
        int tmp = idxs[i]; idxs[i] = idxs[j]; idxs[j] = tmp;
      }
    }
  }

  size_t start = (batchIdx * 4) % cnt;
  int n = snprintf(out, outSz, "W|%s|%lu|", nodeTag, (unsigned long)(++lora.streamSeq));
  size_t pos = n > 0 ? static_cast<size_t>(n) : 0;
  int added = 0;

  for (int k = 0; k < 4 && (start + k) < static_cast<size_t>(cnt); ++k) {
    const auto &d = wifiDevices[idxs[start + k]];
    char catC = 'o';
    if (d.evidence & (EV_BEACON | EV_FROM_DS)) catC = 'r';
    else if (d.evidence & (EV_TO_DS | EV_ASSOC)) catC = 'c';
    else if (d.evidence & EV_PROBE) catC = 'p';
    else if (d.evidence & EV_DIRECT) catC = 'd';

    char fpBuf[8] = "";
    if (d.ieHash != 0) snprintf(fpBuf, sizeof(fpBuf), "%04X", static_cast<unsigned int>(d.ieHash & 0xFFFF));
    char ssidSafe[17] = "";
    if (d.hasSsid && d.ssidLen > 0) {
      sanitizeField(reinterpret_cast<const char *>(d.ssid), d.ssidLen, ssidSafe, sizeof(ssidSafe));
    }

    char item[72];
    int ilen = snprintf(item, sizeof(item), "%s%c,%02X%02X%02X%02X%02X%02X,%u,%d,%d,%s,%s",
                        added ? ";" : "", catC,
                        d.mac[0], d.mac[1], d.mac[2], d.mac[3], d.mac[4], d.mac[5],
                        d.primaryCh, d.primaryRssi, d.bestRssi, fpBuf, ssidSafe);
    if (ilen <= 0 || pos + static_cast<size_t>(ilen) >= outSz - 1) break;
    memcpy(out + pos, item, ilen);
    pos += ilen;
    out[pos] = '\0';
    ++added;
  }
  return added > 0;
}

static bool buildBleTelemetryFrame(char *out, size_t outSz, size_t batchIdx) {
  const uint32_t now = millis();
  int idxs[MAX_BLE_DEVICES];
  int cnt = 0;
  for (int i = 0; i < static_cast<int>(MAX_BLE_DEVICES); ++i) {
    const auto &d = bleDevices[i];
    if (!d.used || now - d.lastSeen > 15000) continue;
    idxs[cnt++] = i;
  }
  if (cnt == 0) return false;

  // Sort strongest RSSI first
  for (int i = 0; i < cnt; ++i) {
    for (int j = i + 1; j < cnt; ++j) {
      if (bleDevices[idxs[j]].rssi > bleDevices[idxs[i]].rssi) {
        int tmp = idxs[i]; idxs[i] = idxs[j]; idxs[j] = tmp;
      }
    }
  }

  size_t start = (batchIdx * 4) % cnt;
  int n = snprintf(out, outSz, "B|%s|%lu|", nodeTag, (unsigned long)(++lora.streamSeq));
  size_t pos = n > 0 ? static_cast<size_t>(n) : 0;
  int added = 0;

  for (int k = 0; k < 4 && (start + k) < static_cast<size_t>(cnt); ++k) {
    const auto &d = bleDevices[idxs[start + k]];
    char atC = (d.addrType == 0) ? 'p' : (d.randSubtype == 1) ? 's' : (d.randSubtype == 2) ? 'r' : 'n';

    char mac12[13] = "";
    size_t mj = 0;
    for (size_t mi = 0; d.macStr[mi] && mj < 12; ++mi) {
      if (d.macStr[mi] != ':') mac12[mj++] = d.macStr[mi];
    }
    mac12[mj] = '\0';

    char txpBuf[8] = "";
    if (d.txPower != NO_SIGNAL_DBM) snprintf(txpBuf, sizeof(txpBuf), "%d", d.txPower);
    char cidBuf[8] = "";
    if (d.companyId != 0xFFFF) snprintf(cidBuf, sizeof(cidBuf), "%X", d.companyId);
    char atyBuf[6] = "";
    if (d.appleType != 0) snprintf(atyBuf, sizeof(atyBuf), "%X", d.appleType);
    char fpBuf[8] = "";
    snprintf(fpBuf, sizeof(fpBuf), "%04X", static_cast<unsigned int>(d.fpHash & 0xFFFF));
    char nameSafe[15] = "";
    if (d.name[0]) sanitizeField(d.name, strlen(d.name), nameSafe, sizeof(nameSafe));

    char item[76];
    int ilen = snprintf(item, sizeof(item), "%s%c,%s,%d,%d,%s,%s,%s,%s,%s",
                        added ? ";" : "", atC, mac12, d.rssi, d.bestRssi,
                        txpBuf, cidBuf, atyBuf, fpBuf, nameSafe);
    if (ilen <= 0 || pos + static_cast<size_t>(ilen) >= outSz - 1) break;
    memcpy(out + pos, item, ilen);
    pos += ilen;
    out[pos] = '\0';
    ++added;
  }
  return added > 0;
}

static void buildSarBeaconPayload(char *out, size_t outSz) {
  buildGnssTelemetryFrame(out, outSz);
}

static bool initLoraRadio() {
  SPI.begin(LORA_SCK_PIN, LORA_MISO_PIN, LORA_MOSI_PIN, LORA_CS_PIN);

  int16_t st = loraRadio.begin(
      lora.freqMhz, lora.bwKhz, lora.sf, lora.cr,
      lora.syncWord, lora.powerDbm, 8, 1.8f, false);
  lora.initCode = st;
  if (st != RADIOLIB_ERR_NONE) {
    lora.enabled = false;
    lora.mode = LORA_MODE_ERR;
    return false;
  }

  // Wio-SX1262: DIO2 controls TX RF switch path, GPIO38 (RF_SW) enables RX path
  loraRadio.setDio2AsRfSwitch(true);
  loraRadio.setRfSwitchPins(LORA_RXEN_PIN, RADIOLIB_NC);
  loraRadio.setCRC(true);
  loraRadio.setCurrentLimit(140.0f);
  loraRadio.setDio1Action(onLoraDio1);

  lora.enabled = true;
  startLoraReceive();
  return true;
}

static void pollLoraRadio() {
  if (!lora.enabled) return;

  const uint32_t now = millis();

  // Safety guard in case a TX IRQ is ever missed
  if (lora.mode == LORA_MODE_TX && now - lora.txStartMs > 5000) {
    loraRadio.finishTransmit();
    Serial.println("{\"kind\":\"error\",\"message\":\"LoRa TX timeout; returning to RX\"}");
    startLoraReceive();
    emitLoraStatus();
    return;
  }

  if (loraIrqFlag) {
    loraIrqFlag = false;
    if (lora.mode == LORA_MODE_TX) {
      int16_t st = loraRadio.finishTransmit();
      if (st == RADIOLIB_ERR_NONE) {
        ++lora.txCount;
        emitLoraPacket("tx", lora.pendingTxPayload, strlen(lora.pendingTxPayload),
                       NAN, NAN, NAN);
      } else {
        Serial.printf("{\"kind\":\"error\",\"message\":\"LoRa finishTransmit error: %d\"}\n", st);
      }
      startLoraReceive();
      emitLoraStatus();
    } else if (lora.mode == LORA_MODE_RX) {
      size_t pktLen = loraRadio.getPacketLength();
      if (pktLen == 0) pktLen = 192;
      if (pktLen > 192) pktLen = 192;
      uint8_t rxBuf[193] = {};
      int16_t st = loraRadio.readData(rxBuf, pktLen);
      if (st == RADIOLIB_ERR_NONE) {
        ++lora.rxCount;
        lora.lastRxRssi = loraRadio.getRSSI(true);
        lora.lastRxSnr = loraRadio.getSNR();
        lora.lastRxFreqErr = loraRadio.getFrequencyError();

        char textBuf[193];
        size_t actualLen = pktLen;
        for (size_t i = 0; i < actualLen; ++i) {
          uint8_t b = rxBuf[i];
          textBuf[i] = (b >= 0x20 && b < 0x7F) ? static_cast<char>(b) : '.';
        }
        textBuf[actualLen] = '\0';
        emitLoraPacket("rx", textBuf, actualLen,
                       lora.lastRxRssi, lora.lastRxSnr, lora.lastRxFreqErr);
      } else if (st == RADIOLIB_ERR_CRC_MISMATCH) {
        ++lora.rxErrors;
      } else {
        ++lora.rxErrors;
      }
      startLoraReceive();
      emitLoraStatus();
    }
  }

  if (lora.beaconEnabled && lora.mode == LORA_MODE_RX &&
      (now - lora.lastBeaconMs >= lora.beaconIntervalMs)) {
    lora.lastBeaconMs = now;
    char msg[236];
    bool ready = false;
    uint8_t phase = lora.streamPhase;
    lora.streamPhase = (lora.streamPhase + 1) % 6;

    if (phase == 0) {
      buildGnssTelemetryFrame(msg, sizeof(msg));
      ready = true;
    } else if (phase == 1) {
      buildSpectrumTelemetryFrame(msg, sizeof(msg));
      ready = true;
    } else if (phase == 2 || phase == 4) {
      ready = buildWifiTelemetryFrame(msg, sizeof(msg), lora.wifiPage);
      lora.wifiPage = (lora.wifiPage + 1) % 6;
    } else {
      ready = buildBleTelemetryFrame(msg, sizeof(msg), lora.blePage);
      lora.blePage = (lora.blePage + 1) % 6;
    }
    if (!ready) {
      buildSpectrumTelemetryFrame(msg, sizeof(msg));
    }
    startLoraTransmit(msg);
  }
}

// ---- Wi-Fi Callbacks ----
static void receivePacket(void *buffer, wifi_promiscuous_pkt_type_t packetType) {
  if (packetType == WIFI_PKT_MISC || !buffer) return;
  auto *pkt = static_cast<wifi_promiscuous_pkt_t *>(buffer);
  if (pkt->rx_ctrl.rx_state != 0 || pkt->rx_ctrl.sig_len < 14) return;

  const uint8_t *p = pkt->payload;
  const size_t length = pkt->rx_ctrl.sig_len - 4;
  const uint8_t ch = pkt->rx_ctrl.channel;
  if (ch < 1 || ch > LAST_CHANNEL || (p[0] & 3) != 0) return;

  ++totalPackets;

  PktObs obs = {};
  obs.rssi = pkt->rx_ctrl.rssi;
  obs.noiseFloor = pkt->rx_ctrl.noise_floor;
  obs.channel = ch;
  obs.type = (p[0] >> 2) & 3;
  obs.subtype = p[0] >> 4;
  obs.at = millis();

  if ((obs.type == 0 || obs.type == 2) && length >= 24 && validUnicast(p + 10)) {
    memcpy(obs.mac, p + 10, 6);
    obs.seqNum = (static_cast<uint16_t>(p[22]) | (static_cast<uint16_t>(p[23]) << 8)) >> 4;

    if (obs.type == 0) {
      memcpy(obs.bssid, p + 16, 6);
      if (obs.subtype == 8 || obs.subtype == 5) obs.evidence |= EV_BEACON;
      else if (obs.subtype == 4) obs.evidence |= EV_PROBE;
      else if (obs.subtype == 0 || obs.subtype == 2 || obs.subtype == 11) obs.evidence |= EV_ASSOC;

      size_t ieStart = 0;
      if (obs.subtype == 8 || obs.subtype == 5) ieStart = 36;
      else if (obs.subtype == 4) ieStart = 24;

      if (ieStart > 0 && length > ieStart) {
        uint32_t ieHash = 2166136261UL;
        bool hasIe = false;

        for (size_t i = ieStart; i + 2 <= length;) {
          uint8_t id = p[i];
          uint8_t sz = p[i + 1];
          if (i + 2 + sz > length) break;
          const uint8_t *val = p + i + 2;

          if (id == 0 && sz <= 32 && (obs.subtype == 8 || obs.subtype == 5)) {
            obs.hasSsid = true;
            obs.ssidLen = sz;
            memcpy(obs.ssid, val, sz);
          } else if (id == 3 && sz == 1 && val[0] >= 1 && val[0] <= LAST_CHANNEL) {
            obs.dsChannel = val[0];
          }

          if (obs.subtype == 4 && id != 0 && id != 3) {
            hasIe = true;
            ieHash = fnv1aUpdate(ieHash, id);
            ieHash = fnv1aUpdate(ieHash, sz);
            if (id == 1 || id == 50 || id == 45 || id == 127 || id == 191) {
              uint8_t take = sz > 12 ? 12 : sz;
              for (uint8_t b = 0; b < take; ++b) ieHash = fnv1aUpdate(ieHash, val[b]);
            } else if (id == 221 && sz >= 4) {
              for (uint8_t b = 0; b < 4; ++b) ieHash = fnv1aUpdate(ieHash, val[b]);
            } else if (id == 255 && sz >= 1) {
              uint8_t take = sz > 8 ? 8 : sz;
              for (uint8_t b = 0; b < take; ++b) ieHash = fnv1aUpdate(ieHash, val[b]);
            }
          }

          i += 2 + sz;
        }
        if (hasIe) obs.ieHash = ieHash;
      }
    } else if (obs.type == 2) {
      const bool toDS = (p[1] & 1) != 0;
      const bool fromDS = (p[1] & 2) != 0;
      if (toDS && !fromDS) {
        obs.evidence |= EV_TO_DS;
        memcpy(obs.bssid, p + 4, 6);
      } else if (!toDS && fromDS) {
        obs.evidence |= EV_FROM_DS;
        memcpy(obs.bssid, p + 10, 6);
      } else if (!toDS && !fromDS) {
        obs.evidence |= EV_DIRECT;
        memcpy(obs.bssid, p + 16, 6);
      }
    }
  }

  if (xQueueSend(pktQueue, &obs, 0) != pdTRUE) ++pktDropped;
}

static void receiveCsi(void *ctx, wifi_csi_info_t *info) {
  (void)ctx;
  if (!info || !info->buf || info->len < 64) return;
  uint8_t ch = info->rx_ctrl.channel;
  if (ch < 1 || ch > LAST_CHANNEL) return;

  ++totalCsiFrames;

  CsiObs obs = {};
  obs.rssi = info->rx_ctrl.rssi;
  obs.noiseFloor = info->rx_ctrl.noise_floor;
  obs.channel = ch;
  obs.firstWordInvalid = info->first_word_invalid;
  obs.len = info->len > sizeof(obs.buf) ? sizeof(obs.buf) : info->len;
  memcpy(obs.buf, info->buf, obs.len);
  obs.at = millis();

  if (xQueueSend(csiQueue, &obs, 0) != pdTRUE) ++csiDropped;
}

// ---- BLE Passive Scan Callback (NimBLE 2.x) ----
class SarBleCallbacks : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice *dev) override {
    if (!dev || !bleQueue) return;
    ++totalBlePackets;

    BleObs obs = {};
    obs.at = millis();
    obs.rssi = dev->getRSSI();
    obs.txPower = dev->haveTXPower() ? dev->getTXPower() : NO_SIGNAL_DBM;
    obs.companyId = 0xFFFF;
    obs.addrType = dev->getAddressType();

    std::string addr = dev->getAddress().toString();
    size_t alen = addr.size() < 17 ? addr.size() : 17;
    for (size_t i = 0; i < alen; ++i) {
      char c = addr[i];
      if (c >= 'a' && c <= 'f') c = c - 'a' + 'A';
      obs.macStr[i] = c;
    }
    obs.macStr[alen] = '\0';

    if (obs.addrType != 0 && alen >= 2) {
      char hi = obs.macStr[0];
      uint8_t nib = (hi >= '0' && hi <= '9') ? (hi - '0') : (hi - 'A' + 10);
      uint8_t top2 = (nib >> 2) & 3;
      if (top2 == 3) obs.randSubtype = 1;
      else if (top2 == 1) obs.randSubtype = 2;
      else if (top2 == 0) obs.randSubtype = 3;
    }

    if (dev->haveName()) {
      std::string nm = dev->getName();
      size_t nlen = nm.size() < sizeof(obs.name) - 1 ? nm.size() : sizeof(obs.name) - 1;
      memcpy(obs.name, nm.data(), nlen);
      obs.name[nlen] = '\0';
    }

    if (dev->haveManufacturerData()) {
      std::string mfg = dev->getManufacturerData();
      if (mfg.size() >= 2) {
        obs.companyId = static_cast<uint8_t>(mfg[0]) | (static_cast<uint16_t>(static_cast<uint8_t>(mfg[1])) << 8);
        if (obs.companyId == 0x004C && mfg.size() >= 3) {
          obs.appleType = static_cast<uint8_t>(mfg[2]);
        }
      }
    }

    if (dev->haveServiceUUID()) {
      NimBLEUUID u = dev->getServiceUUID(0);
      if (u.bitSize() == 16) {
        const uint8_t *v = u.getValue();
        obs.serviceUuid = static_cast<uint16_t>(v[0]) | (static_cast<uint16_t>(v[1]) << 8);
      }
    } else if (dev->haveServiceData()) {
      NimBLEUUID u = dev->getServiceDataUUID(0);
      if (u.bitSize() == 16) {
        const uint8_t *v = u.getValue();
        obs.serviceUuid = static_cast<uint16_t>(v[0]) | (static_cast<uint16_t>(v[1]) << 8);
      }
    }

    uint32_t fp = 2166136261UL;
    fp = fnv1aUpdate(fp, obs.addrType);
    fp = fnv1aUpdate(fp, obs.randSubtype);
    fp = fnv1aUpdate(fp, obs.companyId & 0xFF);
    fp = fnv1aUpdate(fp, (obs.companyId >> 8) & 0xFF);
    fp = fnv1aUpdate(fp, obs.appleType);
    fp = fnv1aUpdate(fp, obs.serviceUuid & 0xFF);
    fp = fnv1aUpdate(fp, (obs.serviceUuid >> 8) & 0xFF);
    const std::vector<uint8_t> &raw = dev->getPayload();
    for (size_t i = 0; i < raw.size();) {
      uint8_t len = raw[i];
      if (len == 0 || i + len >= raw.size()) break;
      uint8_t adType = raw[i + 1];
      fp = fnv1aUpdate(fp, adType);
      fp = fnv1aUpdate(fp, len);
      i += len + 1;
    }
    obs.fpHash = fp;

    if (xQueueSend(bleQueue, &obs, 0) != pdTRUE) ++bleDropped;
  }
};

SarBleCallbacks bleCallbacks;

// ---- RF Processing ----
static void updateSpecBin(int freqMhz, float dbm, uint32_t now, bool fromCsi) {
  if (freqMhz < SPEC_MIN_MHZ || freqMhz > SPEC_MAX_MHZ) return;
  SpectrumBin &b = specBins[freqMhz - SPEC_MIN_MHZ];
  const bool stale = (b.updatedAt == 0) || (now - b.updatedAt > 2800);
  if (stale) {
    b.dbm = dbm;
  } else if (dbm > b.dbm) {
    b.dbm = 0.72f * dbm + 0.28f * b.dbm;
  } else {
    b.dbm = 0.25f * dbm + 0.75f * b.dbm;
  }
  b.updatedAt = now;
  if (fromCsi) b.fromCsi = true;
}

static void processPacket(const PktObs &o) {
  ChannelStats &cs = chStats[o.channel];
  ++cs.packets;
  if (cs.packets == 1 || o.rssi > cs.maxRssi) cs.maxRssi = o.rssi;
  if (o.noiseFloor < -40 && o.noiseFloor > -120) {
    cs.noiseSum += o.noiseFloor;
    ++cs.noiseCount;
  }
  cs.lastSeen = o.at;

  const bool isKnownBleed = (o.dsChannel > 0 && o.dsChannel != o.channel);
  if (!isKnownBleed) {
    const int center = channelToFreqMhz(o.channel);
    for (int df = -10; df <= 10; ++df) {
      int adf = abs(df);
      float rolloff = (adf <= 7) ? (0.25f * adf) : (1.75f + 4.0f * (adf - 7));
      updateSpecBin(center + df, static_cast<float>(o.rssi) - rolloff, o.at, false);
    }
  }

  if (!validUnicast(o.mac)) return;

  WifiDeviceInfo *slot = nullptr;
  WifiDeviceInfo *oldest = nullptr;
  for (auto &d : wifiDevices) {
    if (d.used && memcmp(d.mac, o.mac, 6) == 0) {
      slot = &d;
      break;
    }
    if (!d.used && !slot) slot = &d;
    if (d.used && (!oldest || (int32_t)(d.lastSeen - oldest->lastSeen) < 0)) oldest = &d;
  }
  if (!slot) {
    slot = oldest;
    *slot = {};
  }
  if (!slot->used) {
    slot->used = true;
    memcpy(slot->mac, o.mac, 6);
    slot->bestRssi = NO_SIGNAL_DBM;
    slot->primaryRssi = NO_SIGNAL_DBM;
    slot->primaryCh = o.dsChannel ? o.dsChannel : o.channel;
  }

  ++slot->totalPkts;
  slot->lastSeq = o.seqNum;
  slot->lastSeen = o.at;
  slot->evidence |= o.evidence;
  if (validUnicast(o.bssid)) memcpy(slot->bssid, o.bssid, 6);
  if (o.ieHash != 0) slot->ieHash = o.ieHash;
  if (o.hasSsid && (!slot->hasSsid || o.ssidLen > 0)) {
    slot->hasSsid = true;
    slot->ssidLen = o.ssidLen;
    memcpy(slot->ssid, o.ssid, o.ssidLen);
  }

  const bool probeOnly = (slot->evidence == EV_PROBE);
  bool acceptRssi = false;
  if (o.dsChannel > 0) {
    slot->primaryCh = o.dsChannel;
    if (o.channel == o.dsChannel) acceptRssi = true;
    else ++slot->bleedPkts;
  } else if (probeOnly) {
    slot->primaryCh = o.channel;
    acceptRssi = true;
  } else {
    if (o.channel == slot->primaryCh) {
      acceptRssi = true;
    } else if (o.rssi > slot->primaryRssi + 4 || slot->primaryRssi == NO_SIGNAL_DBM) {
      slot->primaryCh = o.channel;
      acceptRssi = true;
    } else {
      ++slot->bleedPkts;
    }
  }

  if (acceptRssi) {
    slot->primaryRssi = o.rssi;
    if (o.rssi > slot->bestRssi) slot->bestRssi = o.rssi;
    slot->primaryRssiSum += o.rssi;
    ++slot->primaryPkts;
  }
}

static void processCsi(const CsiObs &c) {
  ChannelStats &cs = chStats[c.channel];
  ++cs.csiCount;

  const int numPairs = c.len / 2;
  if (numPairs < 64) return;

  float mags[64] = {};
  float activeSum = 0.0f;
  int activeCount = 0;

  for (int idx = 0; idx < 64; ++idx) {
    int k = (idx < 32) ? idx : (idx - 64);
    int ordered = k + 32;
    if (c.firstWordInvalid && idx < 2) {
      mags[ordered] = 0.0f;
      continue;
    }
    int8_t im = c.buf[2 * idx];
    int8_t re = c.buf[2 * idx + 1];
    float amp = sqrtf(static_cast<float>(re) * re + static_cast<float>(im) * im);
    mags[ordered] = amp;
    if (k != 0 && k >= -26 && k <= 26 && amp > 0.5f) {
      activeSum += amp;
      ++activeCount;
    }
  }

  if (activeCount < 8 || activeSum <= 1.0f) return;
  const float meanAmp = activeSum / activeCount;

  lastCsiChannel = c.channel;
  lastCsiRssi = c.rssi;
  lastCsiNoise = c.noiseFloor;
  lastCsiMs = c.at;
  memcpy(lastCsiAmp, mags, sizeof(lastCsiAmp));
  hasLastCsi = true;

  const float centerMhz = static_cast<float>(channelToFreqMhz(c.channel));
  float binSum[25] = {};
  int binCnt[25] = {};
  const int baseMhz = channelToFreqMhz(c.channel) - 12;

  for (int k = -26; k <= 26; ++k) {
    if (k == 0) continue;
    float amp = mags[k + 32];
    if (amp < 0.5f) continue;
    float relDb = 20.0f * log10f(amp / meanAmp);
    if (relDb < -18.0f) relDb = -18.0f;
    if (relDb > 12.0f) relDb = 12.0f;
    float estDbm = static_cast<float>(c.rssi) + relDb;
    int fBin = lroundf(centerMhz + k * 0.3125f);
    int relIdx = fBin - baseMhz;
    if (relIdx >= 0 && relIdx < 25) {
      binSum[relIdx] += estDbm;
      ++binCnt[relIdx];
    }
  }

  for (int i = 0; i < 25; ++i) {
    if (binCnt[i] > 0) updateSpecBin(baseMhz + i, binSum[i] / binCnt[i], c.at, true);
  }
}

static void processBle(const BleObs &b) {
  BleDeviceInfo *slot = nullptr;
  BleDeviceInfo *oldest = nullptr;
  for (auto &d : bleDevices) {
    if (d.used && strcmp(d.macStr, b.macStr) == 0) {
      slot = &d;
      break;
    }
    if (!d.used && !slot) slot = &d;
    if (d.used && (!oldest || (int32_t)(d.lastSeen - oldest->lastSeen) < 0)) oldest = &d;
  }
  if (!slot) {
    slot = oldest;
    *slot = {};
  }
  if (!slot->used) {
    slot->used = true;
    strncpy(slot->macStr, b.macStr, sizeof(slot->macStr) - 1);
    slot->bestRssi = NO_SIGNAL_DBM;
    slot->txPower = NO_SIGNAL_DBM;
    slot->companyId = 0xFFFF;
  }

  slot->addrType = b.addrType;
  slot->randSubtype = b.randSubtype;
  slot->rssi = b.rssi;
  if (b.rssi > slot->bestRssi) slot->bestRssi = b.rssi;
  if (b.txPower != NO_SIGNAL_DBM) slot->txPower = b.txPower;
  if (b.companyId != 0xFFFF) slot->companyId = b.companyId;
  if (b.appleType != 0) slot->appleType = b.appleType;
  if (b.serviceUuid != 0) slot->serviceUuid = b.serviceUuid;
  if (b.fpHash != 0) slot->fpHash = b.fpHash;
  if (b.name[0]) strncpy(slot->name, b.name, sizeof(slot->name) - 1);
  ++slot->packets;
  slot->lastSeen = b.at;
}

// ---- NMEA-0183 Parser ----
static int splitCsv(char *str, char *fields[], int maxFields) {
  int n = 0;
  char *p = str;
  while (n < maxFields) {
    fields[n++] = p;
    char *comma = strchr(p, ',');
    if (!comma) break;
    *comma = '\0';
    p = comma + 1;
  }
  return n;
}

static bool parseNmeaCoord(const char *val, const char *hemi, double &outDeg) {
  if (!val || !val[0] || !hemi || !hemi[0]) return false;
  double raw = atof(val);
  int deg = static_cast<int>(raw / 100.0);
  double mins = raw - deg * 100.0;
  double dec = deg + mins / 60.0;
  if (hemi[0] == 'S' || hemi[0] == 'W') dec = -dec;
  outDeg = dec;
  return true;
}

static void upsertSat(const char *talker, uint16_t prn, int16_t elev, int16_t azim, int16_t snr, uint32_t now) {
  if (prn == 0) return;
  SatInfo *slot = nullptr;
  SatInfo *oldest = nullptr;
  for (auto &s : sats) {
    if (s.used && s.prn == prn && s.talker[0] == talker[0] && s.talker[1] == talker[1]) {
      slot = &s;
      break;
    }
    if (!s.used && !slot) slot = &s;
    if (s.used && (!oldest || (int32_t)(s.updatedAt - oldest->updatedAt) < 0)) oldest = &s;
  }
  if (!slot) slot = oldest;
  slot->used = true;
  slot->talker[0] = talker[0];
  slot->talker[1] = talker[1];
  slot->talker[2] = '\0';
  slot->prn = prn;
  slot->elev = elev;
  slot->azim = azim;
  slot->snr = snr;
  slot->updatedAt = now;
}

static bool validateNmeaChecksum(const char *line) {
  if (line[0] != '$') return false;
  const char *star = strchr(line, '*');
  if (!star || !star[1] || !star[2]) return false;
  uint8_t cs = 0;
  for (const char *p = line + 1; p < star; ++p) cs ^= static_cast<uint8_t>(*p);
  char hex[3] = {star[1], star[2], '\0'};
  char *end = nullptr;
  unsigned long expected = strtoul(hex, &end, 16);
  return end && *end == '\0' && cs == static_cast<uint8_t>(expected);
}

static void parseNmeaSentence(const char *rawLine) {
  const uint32_t now = millis();
  if (!validateNmeaChecksum(rawLine)) {
    ++gnss.nmeaBadCs;
    return;
  }
  ++gnss.nmeaOk;
  gnss.lastSentenceMs = now;

  if (streamNmea && (now - lastNmeaEmitMs >= 160)) {
    lastNmeaEmitMs = now;
    Serial.print("{\"kind\":\"nmea\",\"raw\":");
    printJsonEscaped(rawLine);
    Serial.println("}");
  }

  char work[160];
  const char *star = strchr(rawLine, '*');
  size_t len = star ? static_cast<size_t>(star - rawLine - 1) : strlen(rawLine + 1);
  if (len >= sizeof(work)) len = sizeof(work) - 1;
  memcpy(work, rawLine + 1, len);
  work[len] = '\0';

  char *f[24];
  int nf = splitCsv(work, f, 24);
  if (nf < 2 || strlen(f[0]) < 5) return;

  const char *talker = f[0];
  const char *type = f[0] + 2;

  if (strcmp(type, "GGA") == 0 && nf >= 10) {
    if (f[1][0]) strncpy(gnss.utcTime, f[1], sizeof(gnss.utcTime) - 1);
    double lat = 0, lon = 0;
    bool okLat = parseNmeaCoord(f[2], f[3], lat);
    bool okLon = parseNmeaCoord(f[4], f[5], lon);
    gnss.fixQuality = static_cast<uint8_t>(atoi(f[6]));
    gnss.satsUsed = static_cast<uint8_t>(atoi(f[7]));
    if (f[8][0]) gnss.hdop = atof(f[8]);
    if (f[9][0]) gnss.altM = atof(f[9]);
    if (gnss.fixQuality > 0 && okLat && okLon) {
      gnss.lat = lat;
      gnss.lon = lon;
      gnss.hasLatLon = true;
      gnss.hasFix = true;
    } else if (gnss.fixQuality == 0 && !gnss.rmcValid) {
      gnss.hasFix = false;
    }
  } else if (strcmp(type, "RMC") == 0 && nf >= 10) {
    if (f[1][0]) strncpy(gnss.utcTime, f[1], sizeof(gnss.utcTime) - 1);
    gnss.rmcValid = (f[2][0] == 'A');
    double lat = 0, lon = 0;
    bool okLat = parseNmeaCoord(f[3], f[4], lat);
    bool okLon = parseNmeaCoord(f[5], f[6], lon);
    if (f[7][0]) gnss.speedKmh = atof(f[7]) * 1.852f;
    if (f[8][0]) gnss.courseDeg = atof(f[8]);
    if (f[9][0]) strncpy(gnss.utcDate, f[9], sizeof(gnss.utcDate) - 1);
    if (gnss.rmcValid && okLat && okLon) {
      gnss.lat = lat;
      gnss.lon = lon;
      gnss.hasLatLon = true;
      gnss.hasFix = true;
    } else if (!gnss.rmcValid && gnss.fixQuality == 0) {
      gnss.hasFix = false;
    }
  } else if (strcmp(type, "GSA") == 0 && nf >= 18) {
    if (f[2][0]) gnss.fixMode = static_cast<uint8_t>(atoi(f[2]));
    if (f[15][0]) gnss.pdop = atof(f[15]);
    if (f[16][0]) gnss.hdop = atof(f[16]);
    if (f[17][0]) gnss.vdop = atof(f[17]);
  } else if (strcmp(type, "GSV") == 0 && nf >= 8) {
    for (int i = 4; i + 3 < nf; i += 4) {
      if (!f[i][0]) continue;
      uint16_t prn = static_cast<uint16_t>(atoi(f[i]));
      int16_t elev = f[i + 1][0] ? static_cast<int16_t>(atoi(f[i + 1])) : -1;
      int16_t azim = f[i + 2][0] ? static_cast<int16_t>(atoi(f[i + 2])) : -1;
      int16_t snr = f[i + 3][0] ? static_cast<int16_t>(atoi(f[i + 3])) : -1;
      upsertSat(talker, prn, elev, azim, snr, now);
    }
  }
}

static uint32_t gnssAutoBaudCheckMs = 0;
static uint32_t gnssBytesAtLastCheck = 0;

static void checkGnssAutoBaud() {
  const uint32_t now = millis();
  if (gnss.nmeaOk > 0) return;  // Already locked onto valid NMEA!
  if (gnssAutoBaudCheckMs == 0) {
    gnssAutoBaudCheckMs = now;
    gnssBytesAtLastCheck = gnss.uartBytes;
    return;
  }
  if (now - gnssAutoBaudCheckMs >= 3000) {
    uint32_t delta = gnss.uartBytes - gnssBytesAtLastCheck;
    gnssAutoBaudCheckMs = now;
    gnssBytesAtLastCheck = gnss.uartBytes;
    if (delta > 120) {
      gnss.baud = (gnss.baud == 9600) ? 115200 : 9600;
      GnssSerial.updateBaudRate(gnss.baud);
      nmeaLineLen = 0;
      emitHello();
    }
  }
}

static void pollGnssUart() {
  uint32_t budget = 512;
  while (GnssSerial.available() && budget--) {
    int ch = GnssSerial.read();
    if (ch < 0) break;
    ++gnss.uartBytes;
    gnss.lastByteMs = millis();

    char c = static_cast<char>(ch);
    if (c == '$') {
      nmeaLineLen = 0;
      nmeaLineBuf[nmeaLineLen++] = c;
    } else if (c == '\r' || c == '\n') {
      if (nmeaLineLen > 6 && nmeaLineBuf[0] == '$') {
        nmeaLineBuf[nmeaLineLen] = '\0';
        parseNmeaSentence(nmeaLineBuf);
      }
      nmeaLineLen = 0;
    } else if (nmeaLineLen > 0 && nmeaLineLen < sizeof(nmeaLineBuf) - 1) {
      nmeaLineBuf[nmeaLineLen++] = c;
    }
  }
  checkGnssAutoBaud();
}

// ---- JSON Telemetry Emitters ----
static void emitHello() {
  uint8_t ownMac[6] = {};
  esp_read_mac(ownMac, ESP_MAC_WIFI_STA);
  snprintf(nodeTag, sizeof(nodeTag), "%02X%02X%02X", ownMac[3], ownMac[4], ownMac[5]);
  Serial.print("{\"kind\":\"hello\",\"firmware\":\"esp32s3-lora-gnss-rf-ble-2.1\",\"chip\":");
  printJsonEscaped(ESP.getChipModel());
  Serial.print(",\"radio_mac\":\"");
  printMac(ownMac);
  Serial.printf("\",\"csi_enabled\":%s,\"ble_enabled\":%s,\"lora_enabled\":%s,\"lora_init_code\":%d,\"lora_freq_mhz\":%.2f,\"gnss_rx_pin\":%d,\"gnss_tx_pin\":%d,\"gnss_baud\":%lu,\"spec_min_mhz\":%d,\"spec_max_mhz\":%d}\n",
                csiEnabled ? "true" : "false",
                bleEnabled ? "true" : "false",
                lora.enabled ? "true" : "false",
                static_cast<int>(lora.initCode),
                lora.freqMhz,
                GNSS_RX_PIN, GNSS_TX_PIN, (unsigned long)gnss.baud,
                SPEC_MIN_MHZ, SPEC_MAX_MHZ);
}

static void emitLoraStatus() {
  if (lora.enabled && lora.mode == LORA_MODE_RX) {
    lora.instRssiDbm = loraRadio.getRSSI(false);
  }
  Serial.printf("{\"kind\":\"lora\",\"uptime_ms\":%lu,\"present\":true,\"enabled\":%s,\"chip\":\"SX1262\",\"init_code\":%d,\"mode\":\"%s\",\"freq_mhz\":%.2f,\"bw_khz\":%.1f,\"sf\":%u,\"cr\":%u,\"power_dbm\":%d,\"beacon\":%s,\"tx_count\":%lu,\"rx_count\":%lu,\"rx_errors\":%lu,\"inst_rssi_dbm\":",
                (unsigned long)millis(),
                lora.enabled ? "true" : "false",
                static_cast<int>(lora.initCode),
                loraModeStr(lora.mode),
                lora.freqMhz, lora.bwKhz, lora.sf, lora.cr,
                static_cast<int>(lora.powerDbm),
                lora.beaconEnabled ? "true" : "false",
                (unsigned long)lora.txCount,
                (unsigned long)lora.rxCount,
                (unsigned long)lora.rxErrors);
  printFloatOrNull(lora.instRssiDbm, 1);
  Serial.print(",\"last_rx_rssi\":");
  printFloatOrNull(lora.lastRxRssi, 1);
  Serial.print(",\"last_rx_snr\":");
  printFloatOrNull(lora.lastRxSnr, 2);
  Serial.print(",\"last_rx_freq_err\":");
  printFloatOrNull(lora.lastRxFreqErr, 1);
  Serial.println('}');
}

static void emitRfSpectrum() {
  const uint32_t now = millis();
  int32_t noiseSum = 0;
  uint32_t noiseCnt = 0;
  for (int ch = 1; ch <= LAST_CHANNEL; ++ch) {
    noiseSum += chStats[ch].noiseSum;
    noiseCnt += chStats[ch].noiseCount;
  }
  float avgNoise = noiseCnt > 0 ? static_cast<float>(noiseSum) / noiseCnt : -95.0f;

  Serial.printf("{\"kind\":\"rf\",\"uptime_ms\":%lu,\"channel\":%u,\"freq_mhz\":%d,\"hopping\":%s,\"paused\":%s,\"csi_enabled\":%s,\"ble_enabled\":%s,\"total_packets\":%lu,\"total_csi\":%lu,\"total_ble\":%lu,\"pkt_dropped\":%lu,\"csi_dropped\":%lu,\"ble_dropped\":%lu,\"noise_floor_dbm\":%.1f,\"bins_dbm\":[",
                (unsigned long)now, currentChannel, channelToFreqMhz(currentChannel),
                hopping ? "true" : "false", paused ? "true" : "false",
                csiEnabled ? "true" : "false", bleEnabled ? "true" : "false",
                (unsigned long)totalPackets, (unsigned long)totalCsiFrames,
                (unsigned long)totalBlePackets, (unsigned long)pktDropped,
                (unsigned long)csiDropped, (unsigned long)bleDropped, avgNoise);

  for (int i = 0; i < SPEC_BINS; ++i) {
    if (i > 0) Serial.print(',');
    SpectrumBin &b = specBins[i];
    if (b.updatedAt > 0 && now - b.updatedAt <= 4500) {
      float age = (now - b.updatedAt) / 1000.0f;
      float val = b.dbm;
      if (age > 1.5f) {
        float frac = (age - 1.5f) / 3.0f;
        if (frac > 1.0f) frac = 1.0f;
        val = val + frac * (avgNoise - val);
      }
      Serial.print(val, 1);
    } else {
      Serial.print("null");
    }
  }
  Serial.print(']');

  if (hasLastCsi && now - lastCsiMs < 4000) {
    Serial.printf(",\"last_csi\":{\"ch\":%d,\"freq_mhz\":%d,\"rssi\":%d,\"noise\":%d,\"age_ms\":%lu,\"amp\":[",
                  lastCsiChannel, channelToFreqMhz(lastCsiChannel),
                  lastCsiRssi, lastCsiNoise, (unsigned long)(now - lastCsiMs));
    for (int i = 0; i < 64; ++i) {
      if (i > 0) Serial.print(',');
      Serial.print(lastCsiAmp[i], 1);
    }
    Serial.print("]}");
  }
  Serial.println('}');
}

static void emitGnss() {
  const uint32_t now = millis();
  int visibleCount = 0;
  for (auto &s : sats) {
    if (s.used && now - s.updatedAt > 8000) s.used = false;
    if (s.used) ++visibleCount;
  }

  Serial.printf("{\"kind\":\"gnss\",\"uptime_ms\":%lu,\"baud\":%lu,\"uart_bytes\":%lu,\"nmea_ok\":%lu,\"nmea_bad_cs\":%lu,\"last_byte_age_ms\":",
                (unsigned long)now, (unsigned long)gnss.baud,
                (unsigned long)gnss.uartBytes, (unsigned long)gnss.nmeaOk,
                (unsigned long)gnss.nmeaBadCs);
  if (gnss.uartBytes > 0) Serial.print((unsigned long)(now - gnss.lastByteMs));
  else Serial.print("null");

  Serial.printf(",\"has_fix\":%s,\"fix_quality\":%u,\"fix_mode\":%u,\"sats_used\":%u,\"sats_visible\":%d,\"lat\":",
                gnss.hasFix ? "true" : "false", gnss.fixQuality, gnss.fixMode,
                gnss.satsUsed, visibleCount);
  printDoubleOrNull(gnss.hasLatLon, gnss.lat, 7);
  Serial.print(",\"lon\":");
  printDoubleOrNull(gnss.hasLatLon, gnss.lon, 7);
  Serial.print(",\"alt_m\":");
  printFloatOrNull(gnss.altM, 1);
  Serial.print(",\"speed_kmh\":");
  printFloatOrNull(gnss.speedKmh, 2);
  Serial.print(",\"course_deg\":");
  printFloatOrNull(gnss.courseDeg, 1);
  Serial.print(",\"hdop\":");
  printFloatOrNull(gnss.hdop, 2);
  Serial.print(",\"pdop\":");
  printFloatOrNull(gnss.pdop, 2);
  Serial.print(",\"vdop\":");
  printFloatOrNull(gnss.vdop, 2);
  Serial.print(",\"utc_time\":");
  printJsonEscaped(gnss.utcTime);
  Serial.print(",\"utc_date\":");
  printJsonEscaped(gnss.utcDate);
  Serial.print(",\"sats\":[");

  bool first = true;
  for (const auto &s : sats) {
    if (!s.used) continue;
    if (!first) Serial.print(',');
    first = false;
    Serial.printf("{\"sys\":\"%s\",\"prn\":%u,\"elev\":%d,\"azim\":%d,\"snr\":%d}",
                  s.talker, s.prn, s.elev, s.azim, s.snr);
  }
  Serial.println("]}");
}

static const char *classifyWifiCategory(uint8_t ev) {
  if (ev & (EV_BEACON | EV_FROM_DS)) return "router";
  if (ev & (EV_TO_DS | EV_ASSOC)) return "client";
  if (ev & EV_PROBE) return "probe";
  if (ev & EV_DIRECT) return "direct";
  return "other";
}

static void emitWifiDevices() {
  const uint32_t now = millis();
  Serial.print("{\"kind\":\"devices\",\"list\":[");
  bool first = true;
  for (auto &d : wifiDevices) {
    if (!d.used || now - d.lastSeen > 15000 || d.primaryRssi == NO_SIGNAL_DBM) continue;
    if (!first) Serial.print(',');
    first = false;
    bool localMac = (d.mac[0] & 2) != 0;
    const char *cat = classifyWifiCategory(d.evidence);
    Serial.print("{\"proto\":\"wifi\",\"category\":\"");
    Serial.print(cat);
    Serial.print("\",\"mac\":\"");
    printMac(d.mac);
    Serial.print("\",\"bssid\":");
    if (validUnicast(d.bssid)) {
      Serial.print('"');
      printMac(d.bssid);
      Serial.print('"');
    } else {
      Serial.print("null");
    }
    Serial.printf(",\"ch\":%u,\"freq_mhz\":%d,\"rssi\":%d,\"best_rssi\":%d,\"packets\":%lu,\"bleed_filtered\":%lu,\"probe\":%s,\"local_mac\":%s,\"evidence\":%u,\"seq\":%u,\"age_ms\":%lu,\"fp\":",
                  d.primaryCh, channelToFreqMhz(d.primaryCh), d.primaryRssi, d.bestRssi,
                  (unsigned long)d.totalPkts, (unsigned long)d.bleedPkts,
                  (d.evidence & EV_PROBE) ? "true" : "false",
                  localMac ? "true" : "false", d.evidence,
                  d.lastSeq, (unsigned long)(now - d.lastSeen));
    if (d.ieHash != 0) Serial.printf("\"W-%04X\"", static_cast<unsigned int>(d.ieHash & 0xFFFF));
    else Serial.print("null");
    Serial.print(",\"ssid\":");
    if (d.hasSsid && d.ssidLen > 0) {
      char ssidStr[33];
      memcpy(ssidStr, d.ssid, d.ssidLen);
      ssidStr[d.ssidLen] = '\0';
      printJsonEscaped(ssidStr);
    } else {
      Serial.print("null");
    }
    Serial.print('}');
  }
  Serial.println("]}");
}

static void emitBleDevices() {
  const uint32_t now = millis();
  Serial.print("{\"kind\":\"ble\",\"list\":[");
  bool first = true;
  for (auto &d : bleDevices) {
    if (!d.used || now - d.lastSeen > 15000) continue;
    if (!first) Serial.print(',');
    first = false;
    const char *atStr = (d.addrType == 0) ? "public" :
                        (d.randSubtype == 1) ? "static" :
                        (d.randSubtype == 2) ? "rpa" : "nrpa";
    Serial.printf("{\"proto\":\"ble\",\"mac\":\"%s\",\"addr_type\":\"%s\",\"freq_mhz\":2426,\"rssi\":%d,\"best_rssi\":%d,\"packets\":%lu,\"age_ms\":%lu,\"tx_power\":",
                  d.macStr, atStr, d.rssi, d.bestRssi,
                  (unsigned long)d.packets, (unsigned long)(now - d.lastSeen));
    if (d.txPower != NO_SIGNAL_DBM) Serial.print(d.txPower);
    else Serial.print("null");
    Serial.print(",\"company_id\":");
    if (d.companyId != 0xFFFF) Serial.print(d.companyId);
    else Serial.print("null");
    Serial.print(",\"apple_type\":");
    if (d.appleType != 0) Serial.print(d.appleType);
    else Serial.print("null");
    Serial.print(",\"service_uuid\":");
    if (d.serviceUuid != 0) Serial.printf("\"%04X\"", d.serviceUuid);
    else Serial.print("null");
    Serial.printf(",\"fp\":\"B-%04X\",\"name\":", static_cast<unsigned int>(d.fpHash & 0xFFFF));
    if (d.name[0]) printJsonEscaped(d.name);
    else Serial.print("null");
    Serial.print('}');
  }
  Serial.println("]}");
}

// ---- USB Commands ----
static void handleLoraCommand(const char *sub) {
  if (!lora.enabled) {
    Serial.printf("{\"kind\":\"error\",\"message\":\"LoRa unavailable (init_code=%d)\"}\n",
                  static_cast<int>(lora.initCode));
    emitLoraStatus();
    return;
  }

  if (!strcmp(sub, "PING")) {
    char msg[160];
    buildSarBeaconPayload(msg, sizeof(msg));
    startLoraTransmit(msg);
  } else if (!strncmp(sub, "TX ", 3)) {
    const char *payload = sub + 3;
    if (*payload) startLoraTransmit(payload);
  } else if (!strcmp(sub, "BEACON ON") || !strcmp(sub, "STREAM ON")) {
    lora.beaconEnabled = true;
    lora.lastBeaconMs = 0;
  } else if (!strcmp(sub, "BEACON OFF") || !strcmp(sub, "STREAM OFF")) {
    lora.beaconEnabled = false;
  } else if (!strcmp(sub, "MODE RX")) {
    startLoraReceive();
  } else if (!strcmp(sub, "MODE IDLE")) {
    lora.beaconEnabled = false;
    loraRadio.standby();
    lora.mode = LORA_MODE_IDLE;
  } else if (!strncmp(sub, "SF ", 3)) {
    long sf = strtol(sub + 3, nullptr, 10);
    if (sf < 7 || sf > 12) {
      Serial.println("{\"kind\":\"error\",\"message\":\"LoRa SF must be 7-12\"}");
      return;
    }
    loraRadio.standby();
    if (loraRadio.setSpreadingFactor(static_cast<uint8_t>(sf)) == RADIOLIB_ERR_NONE) {
      lora.sf = static_cast<uint8_t>(sf);
    }
    startLoraReceive();
  } else if (!strncmp(sub, "PWR ", 4)) {
    long pwr = strtol(sub + 4, nullptr, 10);
    if (pwr < 2 || pwr > 22) {
      Serial.println("{\"kind\":\"error\",\"message\":\"LoRa PWR must be 2-22 dBm\"}");
      return;
    }
    loraRadio.standby();
    if (loraRadio.setOutputPower(static_cast<int8_t>(pwr)) == RADIOLIB_ERR_NONE) {
      lora.powerDbm = static_cast<int8_t>(pwr);
    }
    startLoraReceive();
  } else if (!strncmp(sub, "FREQ ", 5)) {
    float f = atof(sub + 5);
    if (!((f >= 863.0f && f <= 870.0f) || (f >= 902.0f && f <= 928.0f))) {
      Serial.println("{\"kind\":\"error\",\"message\":\"LoRa FREQ must be 863-870 or 902-928 MHz\"}");
      return;
    }
    loraRadio.standby();
    if (loraRadio.setFrequency(f) == RADIOLIB_ERR_NONE) {
      lora.freqMhz = f;
    }
    startLoraReceive();
  } else {
    Serial.println("{\"kind\":\"error\",\"message\":\"Unknown LORA command\"}");
    return;
  }
  emitLoraStatus();
}

static void runCommand(char *cmd) {
  esp_err_t res = ESP_OK;
  if (!strncmp(cmd, "LORA ", 5)) {
    handleLoraCommand(cmd + 5);
    return;
  } else if (!strcmp(cmd, "HOP")) {
    hopping = true;
    lastHopMs = millis();
  } else if (!strncmp(cmd, "CH ", 3)) {
    long req = strtol(cmd + 3, nullptr, 10);
    if (req < 1 || req > LAST_CHANNEL) {
      Serial.println("{\"kind\":\"error\",\"message\":\"Channel must be 1-13\"}");
      return;
    }
    res = esp_wifi_set_channel(static_cast<uint8_t>(req), WIFI_SECOND_CHAN_NONE);
    if (res == ESP_OK) {
      currentChannel = static_cast<uint8_t>(req);
      hopping = false;
    }
  } else if (!strcmp(cmd, "PAUSE")) {
    res = esp_wifi_set_promiscuous(false);
    if (res == ESP_OK) paused = true;
  } else if (!strcmp(cmd, "RESUME")) {
    res = esp_wifi_set_promiscuous(true);
    if (res == ESP_OK) paused = false;
  } else if (!strncmp(cmd, "BAUD ", 5)) {
    long b = strtol(cmd + 5, nullptr, 10);
    if (b == 9600 || b == 38400 || b == 57600 || b == 115200 || b == 230400) {
      gnss.baud = static_cast<uint32_t>(b);
      GnssSerial.updateBaudRate(gnss.baud);
      emitHello();
      emitGnss();
      return;
    }
    Serial.println("{\"kind\":\"error\",\"message\":\"Unsupported baud\"}");
    return;
  } else if (!strncmp(cmd, "DWELL ", 6)) {
    long ms = strtol(cmd + 6, nullptr, 10);
    if (ms >= 50 && ms <= 500) {
      dwellMs = static_cast<uint32_t>(ms);
      emitHello();
      emitRfSpectrum();
      return;
    }
    Serial.println("{\"kind\":\"error\",\"message\":\"DWELL must be 50-500 ms\"}");
    return;
  } else if (!strcmp(cmd, "NMEA ON")) {
    streamNmea = true;
  } else if (!strcmp(cmd, "NMEA OFF")) {
    streamNmea = false;
  } else if (!strcmp(cmd, "STATUS")) {
    emitHello();
    emitLoraStatus();
    emitGnss();
  } else {
    Serial.println("{\"kind\":\"error\",\"message\":\"Unknown command\"}");
    return;
  }

  if (res != ESP_OK) {
    Serial.printf("{\"kind\":\"error\",\"message\":\"%s\"}\n", esp_err_to_name(res));
  }
  emitRfSpectrum();
}

static bool initWifiAndCsi() {
  ESP_ERROR_CHECK(esp_netif_init());
  esp_err_t ev = esp_event_loop_create_default();
  if (ev != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(ev);

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));
  ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));

  wifi_country_t country = {"FI", 1, LAST_CHANNEL, 20, WIFI_COUNTRY_POLICY_MANUAL};
  ESP_ERROR_CHECK(esp_wifi_set_country(&country));
  ESP_ERROR_CHECK(esp_wifi_start());

  wifi_promiscuous_filter_t filter = {};
  filter.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA;
  ESP_ERROR_CHECK(esp_wifi_set_promiscuous_filter(&filter));
  ESP_ERROR_CHECK(esp_wifi_set_promiscuous_rx_cb(receivePacket));
  ESP_ERROR_CHECK(esp_wifi_set_channel(currentChannel, WIFI_SECOND_CHAN_NONE));
  ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));

  wifi_csi_config_t csiCfg = {};
  csiCfg.lltf_en = true;
  csiCfg.htltf_en = false;
  csiCfg.stbc_htltf2_en = false;
  csiCfg.ltf_merge_en = false;
  csiCfg.channel_filter_en = true;
  csiCfg.manu_scale = false;
  csiCfg.shift = 0;
  csiCfg.dump_ack_en = false;

  esp_err_t c1 = esp_wifi_set_csi_config(&csiCfg);
  esp_err_t c2 = (c1 == ESP_OK) ? esp_wifi_set_csi_rx_cb(receiveCsi, nullptr) : c1;
  esp_err_t c3 = (c2 == ESP_OK) ? esp_wifi_set_csi(true) : c2;

  if (c3 != ESP_OK) {
    esp_wifi_set_promiscuous(false);
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(currentChannel, WIFI_SECOND_CHAN_NONE);
    c1 = esp_wifi_set_csi_config(&csiCfg);
    c2 = (c1 == ESP_OK) ? esp_wifi_set_csi_rx_cb(receiveCsi, nullptr) : c1;
    c3 = (c2 == ESP_OK) ? esp_wifi_set_csi(true) : c2;
  }

  return (c3 == ESP_OK);
}

static bool initBlePassive() {
  if (!NimBLEDevice::init("")) return false;
  NimBLEScan *scan = NimBLEDevice::getScan();
  if (!scan) return false;
  scan->setScanCallbacks(&bleCallbacks, true);
  scan->setActiveScan(false);
  scan->setInterval(80);
  scan->setWindow(40);
  scan->setMaxResults(0);
  return scan->start(0, false);
}

void setup() {
  Serial.begin(115200);
  delay(1200);

  pktQueue = xQueueCreate(PKT_QUEUE_LEN, sizeof(PktObs));
  csiQueue = xQueueCreate(CSI_QUEUE_LEN, sizeof(CsiObs));
  bleQueue = xQueueCreate(BLE_QUEUE_LEN, sizeof(BleObs));

  GnssSerial.setRxBufferSize(2048);
  GnssSerial.begin(gnss.baud, SERIAL_8N1, GNSS_RX_PIN, GNSS_TX_PIN);

  initLoraRadio();
  csiEnabled = initWifiAndCsi();
  bleEnabled = initBlePassive();

  emitHello();
  emitLoraStatus();
  emitGnss();
  emitRfSpectrum();

  uint32_t now = millis();
  lastHopMs = lastRfEmitMs = lastGnssEmitMs = lastDevEmitMs = lastBleEmitMs = lastLoraEmitMs = now;
}

void loop() {
  while (Serial.available()) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n') {
      usbCmdBuf[usbCmdLen] = '\0';
      if (usbCmdLen > 0) runCommand(usbCmdBuf);
      usbCmdLen = 0;
    } else if (c != '\r' && usbCmdLen < sizeof(usbCmdBuf) - 1) {
      usbCmdBuf[usbCmdLen++] = c;
    }
  }

  pollLoraRadio();
  pollGnssUart();

  const uint32_t began = millis();
  PktObs po;
  while (xQueueReceive(pktQueue, &po, 0) == pdTRUE) {
    processPacket(po);
    if (millis() - began >= 10) break;
  }
  CsiObs co;
  while (xQueueReceive(csiQueue, &co, 0) == pdTRUE) {
    processCsi(co);
    if (millis() - began >= 16) break;
  }
  BleObs bo;
  while (xQueueReceive(bleQueue, &bo, 0) == pdTRUE) {
    processBle(bo);
    if (millis() - began >= 22) break;
  }

  const uint32_t now = millis();
  if (hopping && !paused && now - lastHopMs >= dwellMs) {
    uint8_t next = currentChannel >= LAST_CHANNEL ? 1 : currentChannel + 1;
    if (esp_wifi_set_channel(next, WIFI_SECOND_CHAN_NONE) == ESP_OK) {
      currentChannel = next;
    }
    lastHopMs = now;
  }

  if (now - lastRfEmitMs >= 200) {
    emitRfSpectrum();
    lastRfEmitMs = now;
  }
  if (now - lastGnssEmitMs >= 1000) {
    emitGnss();
    lastGnssEmitMs = now;
  }
  if (now - lastLoraEmitMs >= 1000) {
    emitLoraStatus();
    lastLoraEmitMs = now;
  }
  if (now - lastDevEmitMs >= 400) {
    emitWifiDevices();
    lastDevEmitMs = now;
  }
  if (now - lastBleEmitMs >= 400) {
    emitBleDevices();
    lastBleEmitMs = now;
  }

  delay(1);
}
