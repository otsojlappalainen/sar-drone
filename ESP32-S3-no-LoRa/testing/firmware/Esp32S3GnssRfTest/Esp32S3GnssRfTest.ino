#include <Arduino.h>
#include <NimBLEDevice.h>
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
// SAR Drone Test Bench v2.0 (ESP32-S3, no LoRa) — NOT FINAL PRODUCT
// Board:  Seeed Studio XIAO ESP32-S3 (native USB CDC for PC serial)
// GNSS:   Waveshare LC76G over UART1 (D7/GPIO44 = ESP RX, D6/GPIO43 = ESP TX)
// RF:     Passive 2.4 GHz Wi-Fi (promiscuous + CSI + Probe IE fingerprint +
//         primary-channel bleed filtering) + Passive BLE (NimBLE 2.5)
// =============================================================================

constexpr int GNSS_RX_PIN = D7;
constexpr int GNSS_TX_PIN = D6;
constexpr uint32_t DEFAULT_GNSS_BAUD = 115200;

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

char usbCmdBuf[64];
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

      // Parse 802.11 Management Information Elements (IEs)
      size_t ieStart = 0;
      if (obs.subtype == 8 || obs.subtype == 5) ieStart = 36;       // Beacon / Probe Resp
      else if (obs.subtype == 4) ieStart = 24;                      // Probe Request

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
            // DS Parameter Set: exact advertised primary channel
            obs.dsChannel = val[0];
          }

          // For Probe Requests, build an OS/device IE capability fingerprint
          // (skipping variable SSID=0 and DS channel=3 so hash stays stable across scans)
          if (obs.subtype == 4 && id != 0 && id != 3) {
            hasIe = true;
            ieHash = fnv1aUpdate(ieHash, id);
            ieHash = fnv1aUpdate(ieHash, sz);
            if (id == 1 || id == 50 || id == 45 || id == 127 || id == 191) {
              // Supported rates, HT/VHT/Extended capabilities
              uint8_t take = sz > 12 ? 12 : sz;
              for (uint8_t b = 0; b < take; ++b) ieHash = fnv1aUpdate(ieHash, val[b]);
            } else if (id == 221 && sz >= 4) {
              // Vendor-specific OUI + type (e.g. Apple/Microsoft/WPS/Broadcom)
              for (uint8_t b = 0; b < 4; ++b) ieHash = fnv1aUpdate(ieHash, val[b]);
            } else if (id == 255 && sz >= 1) {
              // Element ID Extension (HE/Wi-Fi 6 capabilities)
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
        memcpy(obs.bssid, p + 4, 6);  // Addr1 is receiver AP BSSID
      } else if (!toDS && fromDS) {
        obs.evidence |= EV_FROM_DS;
        memcpy(obs.bssid, p + 10, 6); // Addr2 is transmitter AP BSSID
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

// ---- BLE Passive Scan Callback (NimBLE 2.5) ----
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
      // Top 2 bits of MSB distinguish random address types:
      // 11 = Static Random, 01 = Resolvable Private (RPA), 00 = Non-Resolvable
      char hi = obs.macStr[0];
      uint8_t nib = (hi >= '0' && hi <= '9') ? (hi - '0') : (hi - 'A' + 10);
      uint8_t top2 = (nib >> 2) & 3;
      if (top2 == 3) obs.randSubtype = 1;       // static
      else if (top2 == 1) obs.randSubtype = 2;  // rpa
      else if (top2 == 0) obs.randSubtype = 3;  // nrpa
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

    // Structural BLE payload fingerprint (stable across 15-min RPA MAC rotations)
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

  // Only paint spectrum bins from primary-channel (non-bleed) packets so bleed
  // doesn't smear strong routers across half the band.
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

  // Primary-channel bleed filtering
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
}

// ---- JSON Telemetry Emitters ----
static void emitHello() {
  uint8_t ownMac[6] = {};
  esp_read_mac(ownMac, ESP_MAC_WIFI_STA);
  Serial.print("{\"kind\":\"hello\",\"firmware\":\"esp32s3-gnss-rf-ble-2.0\",\"chip\":");
  printJsonEscaped(ESP.getChipModel());
  Serial.print(",\"radio_mac\":\"");
  printMac(ownMac);
  Serial.printf("\",\"csi_enabled\":%s,\"ble_enabled\":%s,\"gnss_rx_pin\":%d,\"gnss_tx_pin\":%d,\"gnss_baud\":%lu,\"spec_min_mhz\":%d,\"spec_max_mhz\":%d}\n",
                csiEnabled ? "true" : "false", bleEnabled ? "true" : "false",
                GNSS_RX_PIN, GNSS_TX_PIN, (unsigned long)gnss.baud,
                SPEC_MIN_MHZ, SPEC_MAX_MHZ);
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
static void runCommand(char *cmd) {
  esp_err_t res = ESP_OK;
  if (!strcmp(cmd, "HOP")) {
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
  scan->setScanCallbacks(&bleCallbacks, true);  // wantDuplicates=true for live RSSI
  scan->setActiveScan(false);                   // 100% passive
  scan->setInterval(80);                        // ms (fast rotation across BLE Ch 37/38/39)
  scan->setWindow(40);                          // ms (50% BLE duty cycle, coexists with Wi-Fi)
  scan->setMaxResults(0);                       // stream via queue, zero internal cache bloat
  return scan->start(0, false);                 // continuous scan
}

void setup() {
  Serial.begin(115200);
  delay(1200);

  pktQueue = xQueueCreate(PKT_QUEUE_LEN, sizeof(PktObs));
  csiQueue = xQueueCreate(CSI_QUEUE_LEN, sizeof(CsiObs));
  bleQueue = xQueueCreate(BLE_QUEUE_LEN, sizeof(BleObs));

  GnssSerial.setRxBufferSize(2048);
  GnssSerial.begin(gnss.baud, SERIAL_8N1, GNSS_RX_PIN, GNSS_TX_PIN);

  csiEnabled = initWifiAndCsi();
  bleEnabled = initBlePassive();

  emitHello();
  emitGnss();
  emitRfSpectrum();

  uint32_t now = millis();
  lastHopMs = lastRfEmitMs = lastGnssEmitMs = lastDevEmitMs = lastBleEmitMs = now;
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
