#include <Arduino.h>
#include <RadioLib.h>
#include <SPI.h>
#include <esp_mac.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// =============================================================================
// SAR Drone Ground Receiver v2.1 (Seeed XIAO ESP32-S3 + Wio-SX1262)
// Role:   Listens on 868.1 MHz LoRa for Drone telemetry frames (G / W / B),
//         decodes them, and emits the exact same JSONL protocol over USB so
//         the shared web dashboard (server.py + dashboard.html) displays the
//         drone's live GPS track, Wi-Fi/BLE detections, and Bayesian heatmap
//         wirelessly.
// =============================================================================

constexpr int LORA_SCK_PIN  = 7;   // D8
constexpr int LORA_MISO_PIN = 8;   // D9
constexpr int LORA_MOSI_PIN = 9;   // D10
constexpr int LORA_CS_PIN   = 41;
constexpr int LORA_DIO1_PIN = 39;
constexpr int LORA_BUSY_PIN = 40;
constexpr int LORA_RST_PIN  = 42;
constexpr int LORA_RXEN_PIN = 38;  // RF switch RX enable (DIO2 drives TX)

constexpr int SPEC_MIN_MHZ = 2400;
constexpr int SPEC_MAX_MHZ = 2484;
constexpr int SPEC_BINS = SPEC_MAX_MHZ - SPEC_MIN_MHZ + 1;

SX1262 loraRadio = new Module(LORA_CS_PIN, LORA_DIO1_PIN, LORA_RST_PIN, LORA_BUSY_PIN);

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
  float freqMhz = 868.1f;
  float bwKhz = 125.0f;
  uint8_t sf = 8;
  uint8_t cr = 5;  // 4/5
  uint8_t syncWord = RADIOLIB_SX126X_SYNC_WORD_PRIVATE;
  int8_t powerDbm = 14;
  uint32_t txStartMs = 0;
  uint32_t txCount = 0;
  uint32_t rxCount = 0;
  uint32_t rxErrors = 0;
  float instRssiDbm = NAN;
  float lastRxRssi = NAN;
  float lastRxSnr = NAN;
  float lastRxFreqErr = NAN;
  char pendingTxPayload[192] = "";
};

LoraState lora;
volatile bool loraIrqFlag = false;
char nodeTag[7] = "000000";
char usbCmdBuf[220];
size_t usbCmdLen = 0;
uint32_t lastLoraEmitMs = 0;

// ---- Helpers ----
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

static int channelToFreqMhz(int ch) {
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

static int splitDelim(char *str, char delim, char *fields[], int maxFields) {
  int n = 0;
  char *p = str;
  while (n < maxFields) {
    fields[n++] = p;
    char *d = strchr(p, delim);
    if (!d) break;
    *d = '\0';
    p = d + 1;
  }
  return n;
}

static void formatMac12(const char *m12, char *out18) {
  if (strlen(m12) != 12) {
    strncpy(out18, m12, 17);
    out18[17] = '\0';
    return;
  }
  snprintf(out18, 18, "%c%c:%c%c:%c%c:%c%c:%c%c:%c%c",
           m12[0], m12[1], m12[2], m12[3], m12[4], m12[5],
           m12[6], m12[7], m12[8], m12[9], m12[10], m12[11]);
}

static void IRAM_ATTR onLoraDio1() {
  loraIrqFlag = true;
}

// ---- JSON Emitters ----
static void emitHello() {
  uint8_t ownMac[6] = {};
  esp_read_mac(ownMac, ESP_MAC_WIFI_STA);
  snprintf(nodeTag, sizeof(nodeTag), "%02X%02X%02X", ownMac[3], ownMac[4], ownMac[5]);
  Serial.print("{\"kind\":\"hello\",\"firmware\":\"esp32s3-lora-ground-rx-2.1\",\"role\":\"ground\",\"chip\":");
  printJsonEscaped(ESP.getChipModel());
  Serial.print(",\"radio_mac\":\"");
  printMac(ownMac);
  Serial.printf("\",\"csi_enabled\":false,\"ble_enabled\":false,\"lora_enabled\":%s,\"lora_init_code\":%d,\"lora_freq_mhz\":%.2f,\"spec_min_mhz\":%d,\"spec_max_mhz\":%d}\n",
                lora.enabled ? "true" : "false",
                static_cast<int>(lora.initCode),
                lora.freqMhz, SPEC_MIN_MHZ, SPEC_MAX_MHZ);
}

static void emitLoraStatus() {
  if (lora.enabled && lora.mode == LORA_MODE_RX) {
    lora.instRssiDbm = loraRadio.getRSSI(false);
  }
  Serial.printf("{\"kind\":\"lora\",\"uptime_ms\":%lu,\"present\":true,\"role\":\"ground\",\"enabled\":%s,\"chip\":\"SX1262\",\"init_code\":%d,\"mode\":\"%s\",\"freq_mhz\":%.2f,\"bw_khz\":%.1f,\"sf\":%u,\"cr\":%u,\"power_dbm\":%d,\"beacon\":false,\"tx_count\":%lu,\"rx_count\":%lu,\"rx_errors\":%lu,\"inst_rssi_dbm\":",
                (unsigned long)millis(),
                lora.enabled ? "true" : "false",
                static_cast<int>(lora.initCode),
                loraModeStr(lora.mode),
                lora.freqMhz, lora.bwKhz, lora.sf, lora.cr,
                static_cast<int>(lora.powerDbm),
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

// ---- Drone Telemetry Frame Decoders ----
// G|node|seq|fix|fm|lat|lon|alt|spd|hdop|su|sv|nf|pkts|ble|ch|utc|satList
static void decodeGnssFrame(char *payload) {
  char *f[20];
  int nf = splitDelim(payload, '|', f, 20);
  if (nf < 16) return;

  bool hasFix = (atoi(f[3]) != 0);
  int fixMode = atoi(f[4]);
  double lat = atof(f[5]);
  double lon = atof(f[6]);
  bool hasLatLon = (hasFix && (fabs(lat) > 0.0001 || fabs(lon) > 0.0001));
  float altM = f[7][0] ? atof(f[7]) : NAN;
  float spdKmh = f[8][0] ? atof(f[8]) : NAN;
  float hdop = f[9][0] ? atof(f[9]) : NAN;
  int satsUsed = atoi(f[10]);
  int satsVis = atoi(f[11]);
  float noiseFloor = f[12][0] ? atof(f[12]) : -95.0f;
  unsigned long totalPkts = strtoul(f[13], nullptr, 10);
  unsigned long totalBle = strtoul(f[14], nullptr, 10);
  int ch = atoi(f[15]);
  if (ch < 1 || ch > 13) ch = 1;
  const char *utcTime = (nf >= 17 && f[16][0]) ? f[16] : "";
  char *satList = (nf >= 18 && f[17][0]) ? f[17] : nullptr;

  Serial.printf("{\"kind\":\"gnss\",\"uptime_ms\":%lu,\"via\":\"lora\",\"has_fix\":%s,\"fix_quality\":%u,\"fix_mode\":%d,\"sats_used\":%d,\"sats_visible\":%d,\"lat\":",
                (unsigned long)millis(),
                hasFix ? "true" : "false",
                hasFix ? 1U : 0U, fixMode, satsUsed, satsVis);
  if (hasLatLon) Serial.print(lat, 6);
  else Serial.print("null");
  Serial.print(",\"lon\":");
  if (hasLatLon) Serial.print(lon, 6);
  else Serial.print("null");
  Serial.print(",\"alt_m\":");
  printFloatOrNull(altM, 1);
  Serial.print(",\"speed_kmh\":");
  printFloatOrNull(spdKmh, 1);
  Serial.print(",\"hdop\":");
  printFloatOrNull(hdop, 2);
  Serial.print(",\"utc_time\":");
  printJsonEscaped(utcTime);
  Serial.print(",\"utc_date\":\"\",\"sats\":[");

  if (satList) {
    char *sItems[12];
    int ns = splitDelim(satList, ',', sItems, 12);
    bool firstSat = true;
    for (int i = 0; i < ns; ++i) {
      char *colon = strchr(sItems[i], ':');
      if (!colon || strlen(sItems[i]) < 4) continue;
      *colon = '\0';
      int snr = atoi(colon + 1);
      char sys[3] = {sItems[i][0], sItems[i][1], '\0'};
      int prn = atoi(sItems[i] + 2);
      if (prn <= 0 || snr <= 0) continue;
      if (!firstSat) Serial.print(',');
      firstSat = false;
      Serial.printf("{\"sys\":\"%s\",\"prn\":%d,\"elev\":-1,\"azim\":-1,\"snr\":%d}",
                    sys, prn, snr);
    }
  }
  Serial.println("]}");
}

// S|node|seq|ch|nf|pkts|csi|ble|<85-char encoded 2400..2484 MHz bins>
static void decodeSpectrumFrame(char *payload) {
  char *f[10];
  int nf = splitDelim(payload, '|', f, 10);
  if (nf < 9) return;

  int ch = atoi(f[3]);
  if (ch < 1 || ch > 13) ch = 1;
  float noiseFloor = f[4][0] ? atof(f[4]) : -95.0f;
  unsigned long totalPkts = strtoul(f[5], nullptr, 10);
  unsigned long totalCsi = strtoul(f[6], nullptr, 10);
  unsigned long totalBle = strtoul(f[7], nullptr, 10);
  const char *enc = f[8];
  size_t elen = strlen(enc);

  Serial.printf("{\"kind\":\"rf\",\"uptime_ms\":%lu,\"via\":\"lora\",\"channel\":%d,\"freq_mhz\":%d,\"hopping\":true,\"paused\":false,\"csi_enabled\":true,\"ble_enabled\":true,\"total_packets\":%lu,\"total_csi\":%lu,\"total_ble\":%lu,\"noise_floor_dbm\":%.1f,\"bins_dbm\":[",
                (unsigned long)millis(), ch, channelToFreqMhz(ch),
                totalPkts, totalCsi, totalBle, noiseFloor);
  for (int i = 0; i < SPEC_BINS; ++i) {
    if (i > 0) Serial.print(',');
    if (static_cast<size_t>(i) < elen && static_cast<unsigned char>(enc[i]) >= 33 && static_cast<unsigned char>(enc[i]) <= 122) {
      int dbm = (static_cast<int>(static_cast<unsigned char>(enc[i])) - 33) - 110;
      Serial.print(dbm);
    } else {
      Serial.print("null");
    }
  }
  Serial.println("]}");
}

// W|node|seq|cat,mac12,ch,rssi,best,fp,ssid;...
static void decodeWifiFrame(char *payload) {
  char *f[6];
  int nf = splitDelim(payload, '|', f, 6);
  if (nf < 4 || !f[3][0]) return;

  char *items[10];
  int ni = splitDelim(f[3], ';', items, 10);
  Serial.print("{\"kind\":\"devices\",\"via\":\"lora\",\"list\":[");
  bool first = true;
  for (int i = 0; i < ni; ++i) {
    if (!items[i][0]) continue;
    char *c[8];
    int nc = splitDelim(items[i], ',', c, 8);
    if (nc < 5) continue;

    const char *cat = "other";
    if (c[0][0] == 'r') cat = "router";
    else if (c[0][0] == 'c') cat = "client";
    else if (c[0][0] == 'p') cat = "probe";
    else if (c[0][0] == 'd') cat = "direct";

    char macStr[18];
    formatMac12(c[1], macStr);
    int ch = atoi(c[2]);
    if (ch < 1 || ch > 13) ch = 1;
    int rssi = atoi(c[3]);
    int bestRssi = atoi(c[4]);
    const char *fpHex = (nc >= 6 && c[5][0]) ? c[5] : nullptr;
    const char *ssid = (nc >= 7 && c[6][0]) ? c[6] : nullptr;

    // Locally administered bit check from first hex byte of MAC
    bool localMac = false;
    if (strlen(c[1]) >= 2) {
      char b0[3] = {c[1][0], c[1][1], '\0'};
      localMac = (strtoul(b0, nullptr, 16) & 2) != 0;
    }

    if (!first) Serial.print(',');
    first = false;
    Serial.printf("{\"proto\":\"wifi\",\"category\":\"%s\",\"mac\":\"%s\",\"bssid\":null,\"ch\":%d,\"freq_mhz\":%d,\"rssi\":%d,\"best_rssi\":%d,\"packets\":1,\"bleed_filtered\":0,\"probe\":%s,\"local_mac\":%s,\"fp\":",
                  cat, macStr, ch, channelToFreqMhz(ch), rssi, bestRssi,
                  (c[0][0] == 'p') ? "true" : "false",
                  localMac ? "true" : "false");
    if (fpHex) Serial.printf("\"W-%s\"", fpHex);
    else Serial.print("null");
    Serial.print(",\"ssid\":");
    if (ssid) printJsonEscaped(ssid);
    else Serial.print("null");
    Serial.print('}');
  }
  Serial.println("]}");
}

// B|node|seq|at,mac12,rssi,best,txp,cidHex,atypeHex,fp,name;...
static void decodeBleFrame(char *payload) {
  char *f[6];
  int nf = splitDelim(payload, '|', f, 6);
  if (nf < 4 || !f[3][0]) return;

  char *items[10];
  int ni = splitDelim(f[3], ';', items, 10);
  Serial.print("{\"kind\":\"ble\",\"via\":\"lora\",\"list\":[");
  bool first = true;
  for (int i = 0; i < ni; ++i) {
    if (!items[i][0]) continue;
    char *c[10];
    int nc = splitDelim(items[i], ',', c, 10);
    if (nc < 4) continue;

    const char *at = "nrpa";
    if (c[0][0] == 'p') at = "public";
    else if (c[0][0] == 's') at = "static";
    else if (c[0][0] == 'r') at = "rpa";

    char macStr[18];
    formatMac12(c[1], macStr);
    int rssi = atoi(c[2]);
    int bestRssi = atoi(c[3]);
    bool hasTxp = (nc >= 5 && c[4][0]);
    int txp = hasTxp ? atoi(c[4]) : 0;
    bool hasCid = (nc >= 6 && c[5][0]);
    unsigned long cid = hasCid ? strtoul(c[5], nullptr, 16) : 0;
    bool hasAtype = (nc >= 7 && c[6][0]);
    unsigned long atype = hasAtype ? strtoul(c[6], nullptr, 16) : 0;
    const char *fpHex = (nc >= 8 && c[7][0]) ? c[7] : nullptr;
    const char *name = (nc >= 9 && c[8][0]) ? c[8] : nullptr;

    if (!first) Serial.print(',');
    first = false;
    Serial.printf("{\"proto\":\"ble\",\"mac\":\"%s\",\"addr_type\":\"%s\",\"freq_mhz\":2426,\"rssi\":%d,\"best_rssi\":%d,\"packets\":1,\"tx_power\":",
                  macStr, at, rssi, bestRssi);
    if (hasTxp) Serial.print(txp);
    else Serial.print("null");
    Serial.print(",\"company_id\":");
    if (hasCid) Serial.print(cid);
    else Serial.print("null");
    Serial.print(",\"apple_type\":");
    if (hasAtype) Serial.print(atype);
    else Serial.print("null");
    Serial.print(",\"service_uuid\":null,\"fp\":");
    if (fpHex) Serial.printf("\"B-%s\"", fpHex);
    else Serial.print("null");
    Serial.print(",\"name\":");
    if (name) printJsonEscaped(name);
    else Serial.print("null");
    Serial.print('}');
  }
  Serial.println("]}");
}

// ---- LoRa Control ----
static bool startLoraReceive() {
  if (!lora.enabled) return false;
  loraIrqFlag = false;
  int16_t st = loraRadio.startReceive();
  if (st == RADIOLIB_ERR_NONE) {
    lora.mode = LORA_MODE_RX;
    return true;
  }
  lora.mode = LORA_MODE_IDLE;
  return false;
}

static bool startLoraTransmit(const char *payload) {
  if (!lora.enabled || lora.mode == LORA_MODE_TX) return false;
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
  startLoraReceive();
  return false;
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

  if (lora.mode == LORA_MODE_TX && now - lora.txStartMs > 5000) {
    loraRadio.finishTransmit();
    startLoraReceive();
    emitLoraStatus();
    return;
  }

  if (!loraIrqFlag) return;
  loraIrqFlag = false;

  if (lora.mode == LORA_MODE_TX) {
    if (loraRadio.finishTransmit() == RADIOLIB_ERR_NONE) {
      ++lora.txCount;
      emitLoraPacket("tx", lora.pendingTxPayload, strlen(lora.pendingTxPayload), NAN, NAN, NAN);
    }
    startLoraReceive();
    emitLoraStatus();
    return;
  }

  if (lora.mode == LORA_MODE_RX) {
    size_t pktLen = loraRadio.getPacketLength();
    if (pktLen == 0) pktLen = 240;
    if (pktLen > 240) pktLen = 240;
    uint8_t rxBuf[241] = {};
    int16_t st = loraRadio.readData(rxBuf, pktLen);
    if (st == RADIOLIB_ERR_NONE) {
      ++lora.rxCount;
      lora.lastRxRssi = loraRadio.getRSSI(true);
      lora.lastRxSnr = loraRadio.getSNR();
      lora.lastRxFreqErr = loraRadio.getFrequencyError();

      char textBuf[241];
      for (size_t i = 0; i < pktLen; ++i) {
        uint8_t b = rxBuf[i];
        textBuf[i] = (b >= 0x20 && b < 0x7F) ? static_cast<char>(b) : '.';
      }
      textBuf[pktLen] = '\0';
      emitLoraPacket("rx", textBuf, pktLen, lora.lastRxRssi, lora.lastRxSnr, lora.lastRxFreqErr);

      // Decode structured Drone telemetry frames into standard dashboard JSONL
      char work[241];
      memcpy(work, textBuf, pktLen + 1);
      if (work[0] == 'G' && work[1] == '|') decodeGnssFrame(work);
      else if (work[0] == 'S' && work[1] == '|') decodeSpectrumFrame(work);
      else if (work[0] == 'W' && work[1] == '|') decodeWifiFrame(work);
      else if (work[0] == 'B' && work[1] == '|') decodeBleFrame(work);
    } else {
      ++lora.rxErrors;
    }
    startLoraReceive();
    emitLoraStatus();
  }
}

static void runCommand(char *cmd) {
  if (!strcmp(cmd, "STATUS")) {
    emitHello();
    emitLoraStatus();
    return;
  }
  if (!strncmp(cmd, "LORA ", 5)) {
    const char *sub = cmd + 5;
    if (!strcmp(sub, "PING")) {
      char msg[64];
      snprintf(msg, sizeof(msg), "GND|%s|PING|seq=%lu", nodeTag, (unsigned long)(lora.txCount + 1));
      startLoraTransmit(msg);
    } else if (!strncmp(sub, "TX ", 3)) {
      if (sub[3]) startLoraTransmit(sub + 3);
    } else if (!strncmp(sub, "SF ", 3)) {
      long sf = strtol(sub + 3, nullptr, 10);
      if (sf >= 7 && sf <= 12) {
        loraRadio.standby();
        if (loraRadio.setSpreadingFactor(static_cast<uint8_t>(sf)) == RADIOLIB_ERR_NONE) lora.sf = static_cast<uint8_t>(sf);
        startLoraReceive();
      }
    } else if (!strncmp(sub, "PWR ", 4)) {
      long pwr = strtol(sub + 4, nullptr, 10);
      if (pwr >= 2 && pwr <= 22) {
        loraRadio.standby();
        if (loraRadio.setOutputPower(static_cast<int8_t>(pwr)) == RADIOLIB_ERR_NONE) lora.powerDbm = static_cast<int8_t>(pwr);
        startLoraReceive();
      }
    } else if (!strncmp(sub, "FREQ ", 5)) {
      float f = atof(sub + 5);
      if ((f >= 863.0f && f <= 870.0f) || (f >= 902.0f && f <= 928.0f)) {
        loraRadio.standby();
        if (loraRadio.setFrequency(f) == RADIOLIB_ERR_NONE) lora.freqMhz = f;
        startLoraReceive();
      }
    }
    emitLoraStatus();
    return;
  }
}

void setup() {
  Serial.begin(115200);
  delay(800);
  initLoraRadio();
  emitHello();
  emitLoraStatus();
  lastLoraEmitMs = millis();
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

  const uint32_t now = millis();
  if (now - lastLoraEmitMs >= 1000) {
    emitLoraStatus();
    lastLoraEmitMs = now;
  }
  delay(1);
}
