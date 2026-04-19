/*
 * Heltec LoRa Scanner V2
 * Copyright (c) 2026 Mauro / pof66
 *
 * Licensed under the Apache License, Version 2.0.
 * Source repository:
 * https://github.com/pof66/heltec-lora-scanner
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <SPI.h>
#include <RadioLib.h>

// ============================================================
// BOARD RF SELECTION
// 1 = hardware board 433 MHz
// 0 = hardware board 868 MHz
// ============================================================
#define BOARD_RF_433 1

// ============================================================
// HELTEC V3 LITE / WIRELESS STICK LITE V3
// ============================================================
#define LORA_SCK   9
#define LORA_MISO  11
#define LORA_MOSI  10
#define LORA_CS    8
#define LORA_RST   12
#define LORA_BUSY  13
#define LORA_DIO1  14

// ============================================================
// WIFI AP
// ============================================================
const char* AP_SSID = "LoRa-Scanner";
const char* AP_PASS = "12345678";

// ============================================================
// WEB / STORAGE
// ============================================================
WebServer server(80);
Preferences prefs;

// ============================================================
// RADIO
// ============================================================
SPIClass loraSPI(FSPI);
SX1262 radio = new Module(LORA_CS, LORA_DIO1, LORA_RST, LORA_BUSY, loraSPI);

// ============================================================
// MODES
// ============================================================
enum ToolMode {
  MODE_ENERGY_SCAN = 0,
  MODE_LORA_HUNT   = 1,
  MODE_LORA_SNIFF  = 2
};

enum BandMode {
  BAND_433 = 0,
  BAND_868 = 1
};

enum PresetId {
  PRESET_CUSTOM = 0,

  PRESET_BW125_SF7,
  PRESET_BW125_SF8,
  PRESET_BW125_SF9,
  PRESET_BW125_SF10,
  PRESET_BW250_SF7,

  PRESET_MESHCOM_EU,
  PRESET_APRS_EU,
  PRESET_APRS_ALT1,
  PRESET_APRS_ALT2,

  PRESET_MT_SHORT_FAST,
  PRESET_MT_SHORT_SLOW,
  PRESET_MT_MEDIUM_FAST,
  PRESET_MT_MEDIUM_SLOW,
  PRESET_MT_LONG_FAST,
  PRESET_MT_LONG_MODERATE,
  PRESET_MT_LONG_SLOW,
  PRESET_MT_VERY_LONG_SLOW,
  PRESET_MT_SHORT_TURBO
};

// ============================================================
// CONFIG
// ============================================================
struct AppConfig {
  uint8_t band;
  uint8_t toolMode;
  uint8_t preset;

  float fixedFreqMHz;
  float scanStepKHz;

  uint16_t energySettleMs;
  uint16_t huntSettleMs;
  bool autoStopOnDetect;

  float bwKHz;
  uint8_t sf;
  uint8_t cr;          // 5..8 => 4/5 .. 4/8
  uint8_t syncWord;
  uint16_t preambleLen;
  uint8_t txPower;

  bool running;
};

AppConfig cfg = {
#if BOARD_RF_433
  BAND_433,
#else
  BAND_868,
#endif
  MODE_ENERGY_SCAN,
  PRESET_BW125_SF9,
#if BOARD_RF_433
  433.775,
#else
  869.525,
#endif
  10.0,
  5,   // energy settle
  4,   // hunt settle
  true,
  125.0,
  9,
  5,
  0x12,
  8,
  10,
  false
};

// ============================================================
// RUNTIME STATE
// ============================================================
bool radioReady = false;
bool rxArmed = false;
volatile bool rxFlag = false;

float currentRSSI = -150.0;
float peakRSSI = -150.0;
float currentFreqMHz = 0.0;
float scanFreqMHz = 0.0;
float lastDetectFreqMHz = 0.0;
float lastDetectRSSI = -150.0;

bool cadDetected = false;
unsigned long packetCount = 0;
unsigned long rxErrorCount = 0;
unsigned long cadHitCount = 0;
unsigned long energySamples = 0;
unsigned long lastUiTick = 0;
unsigned long lastDetectMs = 0;

String lastError = "";
String serialBuffer;

// resume / workflow state
uint8_t modeBeforeAutoStop = MODE_LORA_HUNT;
float resumeScanFreqMHz = 0.0;
bool canResumeHunt = false;

// ============================================================
// ENERGY PEAK TABLE
// ============================================================
const int PEAK_BIN_MAX = 256;
float peakFreq[PEAK_BIN_MAX];
float peakRssi[PEAK_BIN_MAX];
int peakCount = 0;

// ============================================================
// PACKET INFO
// ============================================================
struct PacketInfo {
  unsigned long ts;
  float freqMHz;
  float rssi;
  float snr;
  int len;
  String ascii;
  String hex;
};

PacketInfo lastPacket = {0, 0, 0, 0, 0, "", ""};

// ============================================================
// LOG
// ============================================================
const int LOG_LINES_MAX = 100;
String logLines[LOG_LINES_MAX];
int logCount = 0;

void addLog(const String& s) {
  Serial.println(s);
  if (logCount < LOG_LINES_MAX) {
    logLines[logCount++] = s;
  } else {
    for (int i = 1; i < LOG_LINES_MAX; i++) {
      logLines[i - 1] = logLines[i];
    }
    logLines[LOG_LINES_MAX - 1] = s;
  }
}

#if defined(ESP32)
IRAM_ATTR
#endif
void setRxFlag() {
  rxFlag = true;
}

// ============================================================
// UTILS
// ============================================================
String jsonEscape(String s) {
  s.replace("\\", "\\\\");
  s.replace("\"", "\\\"");
  s.replace("\n", "\\n");
  s.replace("\r", "");
  s.replace("\t", "\\t");
  return s;
}

String nowStamp() {
  unsigned long t = millis() / 1000;
  unsigned long h = (t / 3600) % 24;
  unsigned long m = (t / 60) % 60;
  unsigned long sec = t % 60;
  char buf[16];
  snprintf(buf, sizeof(buf), "%02lu:%02lu:%02lu", h, m, sec);
  return String(buf);
}

String boardRfName() {
#if BOARD_RF_433
  return "433 MHz";
#else
  return "868 MHz";
#endif
}

uint8_t defaultBandForBoard() {
#if BOARD_RF_433
  return BAND_433;
#else
  return BAND_868;
#endif
}

float defaultFreqForBoard() {
#if BOARD_RF_433
  return 433.775;
#else
  return 869.525;
#endif
}

bool boardSupportsBand(uint8_t band) {
#if BOARD_RF_433
  return band == BAND_433;
#else
  return band == BAND_868;
#endif
}

String bandName() {
  return (cfg.band == BAND_433) ? "433 MHz" : "868 MHz";
}

String toolModeName() {
  if (cfg.toolMode == MODE_ENERGY_SCAN) return "ENERGY SCAN";
  if (cfg.toolMode == MODE_LORA_HUNT) return "LORA HUNT";
  return "LORA SNIFFER";
}

String presetName(uint8_t p) {
  switch (p) {
    case PRESET_BW125_SF7:         return "BW125 SF7 CR4/5";
    case PRESET_BW125_SF8:         return "BW125 SF8 CR4/5";
    case PRESET_BW125_SF9:         return "BW125 SF9 CR4/5";
    case PRESET_BW125_SF10:        return "BW125 SF10 CR4/5";
    case PRESET_BW250_SF7:         return "BW250 SF7 CR4/5";
    case PRESET_MESHCOM_EU:        return "MeshCom EU";
    case PRESET_APRS_EU:           return "LoRa APRS EU";
    case PRESET_APRS_ALT1:         return "LoRa APRS ALT1";
    case PRESET_APRS_ALT2:         return "LoRa APRS ALT2";
    case PRESET_MT_SHORT_FAST:     return "Meshtastic ShortFast";
    case PRESET_MT_SHORT_SLOW:     return "Meshtastic ShortSlow";
    case PRESET_MT_MEDIUM_FAST:    return "Meshtastic MediumFast";
    case PRESET_MT_MEDIUM_SLOW:    return "Meshtastic MediumSlow";
    case PRESET_MT_LONG_FAST:      return "Meshtastic LongFast";
    case PRESET_MT_LONG_MODERATE:  return "Meshtastic LongModerate";
    case PRESET_MT_LONG_SLOW:      return "Meshtastic LongSlow";
    case PRESET_MT_VERY_LONG_SLOW: return "Meshtastic VeryLongSlow";
    case PRESET_MT_SHORT_TURBO:    return "Meshtastic ShortTurbo";
    default: return "Custom";
  }
}

void getBandLimits(float &startMHz, float &endMHz) {
  if (cfg.band == BAND_433) {
    startMHz = 433.050;
    endMHz   = 434.790;
  } else {
    startMHz = 863.000;
    endMHz   = 870.000;
  }
}

void enforceBoardBand() {
  if (!boardSupportsBand(cfg.band)) {
    cfg.band = defaultBandForBoard();
    cfg.fixedFreqMHz = defaultFreqForBoard();
  }
}

void clampFixedFreqToBand() {
  enforceBoardBand();
  float s, e;
  getBandLimits(s, e);
  if (cfg.fixedFreqMHz < s) cfg.fixedFreqMHz = s;
  if (cfg.fixedFreqMHz > e) cfg.fixedFreqMHz = e;
}

void resetScanCursor() {
  float s, e;
  getBandLimits(s, e);
  scanFreqMHz = s;
  currentFreqMHz = scanFreqMHz;
}

void clearLastPacket() {
  lastPacket = {0, 0, 0, 0, 0, "", ""};
}

void clearResumeState() {
  canResumeHunt = false;
  resumeScanFreqMHz = 0.0;
}

// ============================================================
// PRESETS
// ============================================================
void applyPreset(uint8_t preset) {
  cfg.preset = preset;

  switch (preset) {
    case PRESET_BW125_SF7:
      cfg.fixedFreqMHz = defaultFreqForBoard();
      cfg.bwKHz = 125.0; cfg.sf = 7; cfg.cr = 5; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;
    case PRESET_BW125_SF8:
      cfg.fixedFreqMHz = defaultFreqForBoard();
      cfg.bwKHz = 125.0; cfg.sf = 8; cfg.cr = 5; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;
    case PRESET_BW125_SF9:
      cfg.fixedFreqMHz = defaultFreqForBoard();
      cfg.bwKHz = 125.0; cfg.sf = 9; cfg.cr = 5; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;
    case PRESET_BW125_SF10:
      cfg.fixedFreqMHz = defaultFreqForBoard();
      cfg.bwKHz = 125.0; cfg.sf = 10; cfg.cr = 5; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;
    case PRESET_BW250_SF7:
      cfg.fixedFreqMHz = defaultFreqForBoard();
      cfg.bwKHz = 250.0; cfg.sf = 7; cfg.cr = 5; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;

#if BOARD_RF_433
    case PRESET_MESHCOM_EU:
      cfg.band = BAND_433;
      cfg.fixedFreqMHz = 433.175;
      cfg.bwKHz = 250.0; cfg.sf = 11; cfg.cr = 6; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;
    case PRESET_APRS_EU:
      cfg.band = BAND_433;
      cfg.fixedFreqMHz = 433.775;
      cfg.bwKHz = 125.0; cfg.sf = 12; cfg.cr = 5; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;
    case PRESET_APRS_ALT1:
      cfg.band = BAND_433;
      cfg.fixedFreqMHz = 433.775;
      cfg.bwKHz = 125.0; cfg.sf = 9; cfg.cr = 7; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;
    case PRESET_APRS_ALT2:
      cfg.band = BAND_433;
      cfg.fixedFreqMHz = 433.775;
      cfg.bwKHz = 125.0; cfg.sf = 7; cfg.cr = 6; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;
#endif

    case PRESET_MT_SHORT_FAST:
      cfg.fixedFreqMHz = defaultFreqForBoard();
      cfg.bwKHz = 250.0; cfg.sf = 7; cfg.cr = 8; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;
    case PRESET_MT_SHORT_SLOW:
      cfg.fixedFreqMHz = defaultFreqForBoard();
      cfg.bwKHz = 250.0; cfg.sf = 8; cfg.cr = 8; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;
    case PRESET_MT_MEDIUM_FAST:
      cfg.fixedFreqMHz = defaultFreqForBoard();
      cfg.bwKHz = 250.0; cfg.sf = 9; cfg.cr = 8; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;
    case PRESET_MT_MEDIUM_SLOW:
      cfg.fixedFreqMHz = defaultFreqForBoard();
      cfg.bwKHz = 250.0; cfg.sf = 10; cfg.cr = 8; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;
    case PRESET_MT_LONG_FAST:
      cfg.fixedFreqMHz = defaultFreqForBoard();
      cfg.bwKHz = 250.0; cfg.sf = 11; cfg.cr = 8; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;
    case PRESET_MT_LONG_MODERATE:
      cfg.fixedFreqMHz = defaultFreqForBoard();
      cfg.bwKHz = 125.0; cfg.sf = 11; cfg.cr = 8; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;
    case PRESET_MT_LONG_SLOW:
      cfg.fixedFreqMHz = defaultFreqForBoard();
      cfg.bwKHz = 125.0; cfg.sf = 12; cfg.cr = 8; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;
    case PRESET_MT_VERY_LONG_SLOW:
      cfg.fixedFreqMHz = defaultFreqForBoard();
      cfg.bwKHz = 62.5; cfg.sf = 12; cfg.cr = 8; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;
    case PRESET_MT_SHORT_TURBO:
      cfg.fixedFreqMHz = defaultFreqForBoard();
      cfg.bwKHz = 500.0; cfg.sf = 7; cfg.cr = 8; cfg.syncWord = 0x12; cfg.preambleLen = 8;
      break;

    default:
      break;
  }

  clampFixedFreqToBand();
}

// ============================================================
// PREFERENCES
// ============================================================
void saveConfig() {
  prefs.begin("lora-scan-v2", false);
  prefs.putUChar("band", cfg.band);
  prefs.putUChar("tool", cfg.toolMode);
  prefs.putUChar("preset", cfg.preset);
  prefs.putFloat("freq", cfg.fixedFreqMHz);
  prefs.putFloat("step", cfg.scanStepKHz);
  prefs.putUShort("eset", cfg.energySettleMs);
  prefs.putUShort("hset", cfg.huntSettleMs);
  prefs.putBool("auto", cfg.autoStopOnDetect);
  prefs.putFloat("bw", cfg.bwKHz);
  prefs.putUChar("sf", cfg.sf);
  prefs.putUChar("cr", cfg.cr);
  prefs.putUChar("sw", cfg.syncWord);
  prefs.putUShort("pre", cfg.preambleLen);
  prefs.putUChar("pwr", cfg.txPower);
  prefs.end();
  addLog("[CFG] saved to flash");
}

void loadConfig() {
  prefs.begin("lora-scan-v2", true);
  cfg.band             = prefs.getUChar("band", defaultBandForBoard());
  cfg.toolMode         = prefs.getUChar("tool", MODE_ENERGY_SCAN);
  cfg.preset           = prefs.getUChar("preset", PRESET_BW125_SF9);
  cfg.fixedFreqMHz     = prefs.getFloat("freq", defaultFreqForBoard());
  cfg.scanStepKHz      = prefs.getFloat("step", 10.0);
  cfg.energySettleMs   = prefs.getUShort("eset", 5);
  cfg.huntSettleMs     = prefs.getUShort("hset", 4);
  cfg.autoStopOnDetect = prefs.getBool("auto", true);
  cfg.bwKHz            = prefs.getFloat("bw", 125.0);
  cfg.sf               = prefs.getUChar("sf", 9);
  cfg.cr               = prefs.getUChar("cr", 5);
  cfg.syncWord         = prefs.getUChar("sw", 0x12);
  cfg.preambleLen      = prefs.getUShort("pre", 8);
  cfg.txPower          = prefs.getUChar("pwr", 10);
  prefs.end();

  enforceBoardBand();
  clampFixedFreqToBand();
}

// ============================================================
// RADIO CORE
// ============================================================
bool initRadioBase() {
  loraSPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
  delay(100);

  int state = radio.begin(cfg.fixedFreqMHz, cfg.bwKHz, cfg.sf, cfg.cr, cfg.syncWord, cfg.txPower, cfg.preambleLen);
  if (state != RADIOLIB_ERR_NONE) {
    radioReady = false;
    lastError = "radio.begin failed: " + String(state);
    addLog("[ERR] radio.begin failed, code=" + String(state));
    return false;
  }

  radioReady = true;
  lastError = "";
  addLog("[OK] radio.begin = 0");
  return true;
}

bool applyRadioConfig(float freqMHz) {
  if (!radioReady) return false;

  int state = radio.standby();
  if (state != RADIOLIB_ERR_NONE) {
    addLog("[WARN] standby => " + String(state));
  }

  state = radio.setFrequency(freqMHz);
  if (state != RADIOLIB_ERR_NONE) {
    addLog("[ERR] setFrequency " + String(freqMHz, 3) + " => " + String(state));
    return false;
  }

  state = radio.setBandwidth(cfg.bwKHz);
  if (state != RADIOLIB_ERR_NONE) {
    addLog("[ERR] setBandwidth => " + String(state));
    return false;
  }

  state = radio.setSpreadingFactor(cfg.sf);
  if (state != RADIOLIB_ERR_NONE) {
    addLog("[ERR] setSpreadingFactor => " + String(state));
    return false;
  }

  state = radio.setCodingRate(cfg.cr);
  if (state != RADIOLIB_ERR_NONE) {
    addLog("[ERR] setCodingRate => " + String(state));
    return false;
  }

  state = radio.setSyncWord(cfg.syncWord);
  if (state != RADIOLIB_ERR_NONE) {
    addLog("[ERR] setSyncWord => " + String(state));
    return false;
  }

  state = radio.setPreambleLength(cfg.preambleLen);
  if (state != RADIOLIB_ERR_NONE) {
    addLog("[ERR] setPreambleLength => " + String(state));
    return false;
  }

  state = radio.setOutputPower(cfg.txPower);
  if (state != RADIOLIB_ERR_NONE) {
    addLog("[WARN] setOutputPower => " + String(state));
  }

  return true;
}

void stopRadioActions() {
  if (!radioReady) return;
  if (rxArmed) radio.clearDio1Action();
  radio.standby();
  rxArmed = false;
}

bool armSniffer() {
  if (!radioReady) return false;
  rxFlag = false;

  if (!applyRadioConfig(cfg.fixedFreqMHz)) return false;
  radio.setDio1Action(setRxFlag);

  int state = radio.startReceive();
  if (state != RADIOLIB_ERR_NONE) {
    addLog("[ERR] startReceive => " + String(state));
    return false;
  }

  rxArmed = true;
  currentFreqMHz = cfg.fixedFreqMHz;
  addLog("[SNIFF] armed @" + String(cfg.fixedFreqMHz, 3) +
         " | BW " + String(cfg.bwKHz, 1) +
         " | SF " + String(cfg.sf) +
         " | CR 4/" + String(cfg.cr) +
         " | SW 0x" + String(cfg.syncWord, HEX));
  return true;
}

float measureRSSIQuick(float freqMHz, uint16_t settleMs) {
  if (!applyRadioConfig(freqMHz)) return -999.0;
  int st = radio.startReceive();
  if (st != RADIOLIB_ERR_NONE) return -999.0;
  delay(settleMs);
  float rssi = radio.getRSSI();
  radio.standby();
  return rssi;
}

int readCADAt(float freqMHz) {
  if (!applyRadioConfig(freqMHz)) return -1;
  int st = radio.scanChannel();
  radio.standby();
  if (st == RADIOLIB_CHANNEL_FREE) return 0;
  if (st == RADIOLIB_LORA_DETECTED) return 1;
  return -1;
}

// ============================================================
// PEAK TABLE
// ============================================================
void clearPeakTable() {
  peakCount = 0;
}

void updatePeakTable(float freq, float rssi) {
  for (int i = 0; i < peakCount; i++) {
    if (fabs(peakFreq[i] - freq) < 0.0005f) {
      if (rssi > peakRssi[i]) peakRssi[i] = rssi;
      return;
    }
  }
  if (peakCount < PEAK_BIN_MAX) {
    peakFreq[peakCount] = freq;
    peakRssi[peakCount] = rssi;
    peakCount++;
  }
}

// ============================================================
// PACKET RX
// ============================================================
void handleSnifferPacket() {
  if (!radioReady || !rxArmed || !rxFlag) return;
  rxFlag = false;

  String text;
  int state = radio.readData(text);

  if (state == RADIOLIB_ERR_NONE) {
    currentRSSI = radio.getRSSI();
    if (currentRSSI > peakRSSI) peakRSSI = currentRSSI;
    float snr = radio.getSNR();

    packetCount++;
    lastPacket.ts = millis();
    lastPacket.freqMHz = cfg.fixedFreqMHz;
    lastPacket.rssi = currentRSSI;
    lastPacket.snr = snr;
    lastPacket.len = text.length();
    lastPacket.ascii = text;

    String hx;
    for (size_t i = 0; i < text.length(); i++) {
      char buf[4];
      snprintf(buf, sizeof(buf), "%02X", (uint8_t)text[i]);
      hx += buf;
      if (i + 1 < text.length()) hx += " ";
    }
    lastPacket.hex = hx;

    addLog("[" + nowStamp() + "] RX " + String(cfg.fixedFreqMHz, 3) +
           " | RSSI " + String(currentRSSI, 1) +
           " | SNR " + String(snr, 1) +
           " | len " + String(lastPacket.len));
    addLog("[" + nowStamp() + "] ASCII: " + lastPacket.ascii);
    addLog("[" + nowStamp() + "] HEX  : " + lastPacket.hex);
  } else {
    rxErrorCount++;
  }

  int st = radio.startReceive();
  if (st != RADIOLIB_ERR_NONE) {
    rxArmed = false;
    lastError = "restart RX failed: " + String(st);
    addLog("[ERR] restart RX => " + String(st));
  }
}

// ============================================================
// ENGINE
// ============================================================
void clearRuntimeCounters() {
  currentRSSI = -150.0;
  peakRSSI = -150.0;
  cadDetected = false;
  lastDetectFreqMHz = 0.0;
  lastDetectRSSI = -150.0;
  cadHitCount = 0;
  energySamples = 0;
  packetCount = 0;
  rxErrorCount = 0;
  clearPeakTable();
  clearLastPacket();
}

void startRun() {
  enforceBoardBand();
  clampFixedFreqToBand();
  resetScanCursor();

  if (!radioReady) {
    cfg.running = false;
    return;
  }

  stopRadioActions();
  clearRuntimeCounters();
  cfg.running = true;

  if (cfg.toolMode == MODE_LORA_SNIFF) {
    armSniffer();
  } else {
    currentFreqMHz = scanFreqMHz;
    addLog("[RUN] " + toolModeName() + " started on " + bandName() + " | board RF " + boardRfName());
  }
}

void stopRun() {
  cfg.running = false;
  stopRadioActions();
  addLog("[RUN] stopped");
}

bool resumeHunt() {
  if (!radioReady) {
    addLog("[RESUME] radio not ready");
    return false;
  }
  if (!canResumeHunt) {
    addLog("[RESUME] no hunt session to resume");
    return false;
  }

  stopRadioActions();
  cfg.toolMode = MODE_LORA_HUNT;
  cfg.running = true;
  scanFreqMHz = resumeScanFreqMHz;
  currentFreqMHz = scanFreqMHz;
  cadDetected = false;
  addLog("[RESUME] hunt resumed from " + String(scanFreqMHz, 3) + " MHz");
  return true;
}

void applyNow() {
  enforceBoardBand();
  clampFixedFreqToBand();

  bool wasRunning = cfg.running;

  stopRadioActions();

  if (wasRunning) {
    if (cfg.toolMode == MODE_LORA_SNIFF) {
      clearLastPacket();
      armSniffer();
      addLog("[APPLY] sniffer re-armed with current settings");
    } else if (cfg.toolMode == MODE_LORA_HUNT) {
      currentFreqMHz = scanFreqMHz;
      cfg.running = true;
      addLog("[APPLY] hunt settings applied");
    } else {
      currentFreqMHz = scanFreqMHz;
      cfg.running = true;
      addLog("[APPLY] energy scan settings applied");
    }
  } else {
    addLog("[APPLY] settings applied");
  }
}

void stepEnergyScan() {
  float s, e;
  getBandLimits(s, e);
  if (scanFreqMHz < s || scanFreqMHz > e) scanFreqMHz = s;

  float freqNow = scanFreqMHz;
  float rssi = measureRSSIQuick(freqNow, cfg.energySettleMs);
  currentFreqMHz = freqNow;
  currentRSSI = rssi;
  if (rssi > peakRSSI) peakRSSI = rssi;
  updatePeakTable(freqNow, rssi);
  energySamples++;

  addLog("[ENERGY] " + String(freqNow, 3) + " MHz | RSSI " + String(rssi, 1) + " dBm");

  scanFreqMHz += (cfg.scanStepKHz / 1000.0);
  if (scanFreqMHz > e) {
    scanFreqMHz = s;
    addLog("[LOOP] energy scan cycle");
  }
}

void stepLoRaHunt() {
  float s, e;
  getBandLimits(s, e);
  if (scanFreqMHz < s || scanFreqMHz > e) scanFreqMHz = s;

  float freqNow = scanFreqMHz;
  float rssi = measureRSSIQuick(freqNow, cfg.huntSettleMs);
  int cad = readCADAt(freqNow);

  currentFreqMHz = freqNow;
  currentRSSI = rssi;
  cadDetected = (cad == 1);

  if (rssi > peakRSSI) peakRSSI = rssi;

  if (cadDetected) {
    cadHitCount++;
    lastDetectFreqMHz = freqNow;
    lastDetectRSSI = rssi;
    lastDetectMs = millis();
    addLog("[HUNT] HIT " + String(freqNow, 3) + " MHz | RSSI " + String(rssi, 1) + " dBm");

    if (cfg.autoStopOnDetect) {
      modeBeforeAutoStop = MODE_LORA_HUNT;
      resumeScanFreqMHz = freqNow + (cfg.scanStepKHz / 1000.0);
      if (resumeScanFreqMHz > e) resumeScanFreqMHz = s;
      canResumeHunt = true;

      cfg.fixedFreqMHz = freqNow;
      clampFixedFreqToBand();
      cfg.toolMode = MODE_LORA_SNIFF;
      cfg.running = true;
      addLog("[AUTO-STOP] locking on " + String(cfg.fixedFreqMHz, 3) + " MHz");
      armSniffer();
      return;
    }
  } else {
    addLog("[HUNT] " + String(freqNow, 3) + " MHz | RSSI " + String(rssi, 1) + " dBm | no LoRa");
  }

  scanFreqMHz += (cfg.scanStepKHz / 1000.0);
  if (scanFreqMHz > e) {
    scanFreqMHz = s;
    addLog("[LOOP] hunt cycle");
  }
}

void engineStep() {
  if (!cfg.running || !radioReady) return;

  if (cfg.toolMode == MODE_LORA_SNIFF) {
    if (millis() - lastUiTick >= 1000) {
      currentFreqMHz = cfg.fixedFreqMHz;
      currentRSSI = radio.getRSSI();
      if (currentRSSI > peakRSSI) peakRSSI = currentRSSI;
      lastUiTick = millis();
    }
    handleSnifferPacket();
    return;
  }

  if (cfg.toolMode == MODE_ENERGY_SCAN) {
    stepEnergyScan();
  } else if (cfg.toolMode == MODE_LORA_HUNT) {
    stepLoRaHunt();
  }
}

// ============================================================
// SERIAL COMMANDS
// ============================================================
void showConfig() {
  Serial.println("========== CONFIG ==========");
  Serial.printf("board rf     : %s\n", boardRfName().c_str());
  Serial.printf("band         : %s\n", bandName().c_str());
  Serial.printf("tool         : %s\n", toolModeName().c_str());
  Serial.printf("preset       : %s\n", presetName(cfg.preset).c_str());
  Serial.printf("fixedFreqMHz : %.3f\n", cfg.fixedFreqMHz);
  Serial.printf("step_khz     : %.1f\n", cfg.scanStepKHz);
  Serial.printf("energySettle : %u\n", cfg.energySettleMs);
  Serial.printf("huntSettle   : %u\n", cfg.huntSettleMs);
  Serial.printf("autoStop     : %s\n", cfg.autoStopOnDetect ? "on" : "off");
  Serial.printf("bw_khz       : %.1f\n", cfg.bwKHz);
  Serial.printf("sf           : %u\n", cfg.sf);
  Serial.printf("cr           : %u\n", cfg.cr);
  Serial.printf("syncWord     : 0x%02X\n", cfg.syncWord);
  Serial.printf("preamble     : %u\n", cfg.preambleLen);
  Serial.printf("running      : %s\n", cfg.running ? "yes" : "no");
  Serial.printf("radio        : %s\n", radioReady ? "ok" : "fail");
  Serial.printf("resumeHunt   : %s\n", canResumeHunt ? "yes" : "no");
  if (canResumeHunt) {
    Serial.printf("resumeFreq   : %.3f\n", resumeScanFreqMHz);
  }
  Serial.println("============================");
}

void printHelp() {
  Serial.println();
  Serial.println("Comandi:");
  Serial.println("  start");
  Serial.println("  stop");
  Serial.println("  resume");
  Serial.println("  apply");
  Serial.println("  save");
  Serial.println("  show");
  Serial.println("  reinit");
  Serial.println("  tool energy");
  Serial.println("  tool hunt");
  Serial.println("  tool sniff");
  Serial.println("  autostop on");
  Serial.println("  autostop off");
  Serial.println("  freq 433.775 / 869.525");
  Serial.println("  step 10");
  Serial.println("  eset 5");
  Serial.println("  hset 4");
  Serial.println("  bw 125");
  Serial.println("  sf 9");
  Serial.println("  cr 5");
  Serial.println("  sync 12");
  Serial.println("  preamble 8");
  Serial.println("  preset custom");
  Serial.println("  preset sf7 / sf8 / sf9 / sf10 / bw250sf7");
#if BOARD_RF_433
  Serial.println("  preset meshcom / aprseu / aprsalt1 / aprsalt2");
#endif
  Serial.println("  preset mtshortfast / mtshortslow / mtmediumfast / mtmediumslow");
  Serial.println("  preset mtlongfast / mtlongmoderate / mtlongslow / mtverylongslow / mtshortturbo");
  Serial.println();
}

void applyAndReinit() {
  stopRun();
  radioReady = false;
  initRadioBase();
  saveConfig();
}

void processSerial(String cmd) {
  cmd.trim();
  cmd.toLowerCase();

  if (cmd == "start") { startRun(); return; }
  if (cmd == "stop") { stopRun(); return; }
  if (cmd == "resume") { resumeHunt(); return; }
  if (cmd == "apply") { applyNow(); return; }
  if (cmd == "save") { saveConfig(); return; }
  if (cmd == "show") { showConfig(); return; }
  if (cmd == "help") { printHelp(); return; }
  if (cmd == "reinit") { applyAndReinit(); return; }

  if (cmd == "tool energy") { cfg.toolMode = MODE_ENERGY_SCAN; addLog("[CFG] tool energy"); return; }
  if (cmd == "tool hunt")   { cfg.toolMode = MODE_LORA_HUNT;   addLog("[CFG] tool hunt"); return; }
  if (cmd == "tool sniff")  { cfg.toolMode = MODE_LORA_SNIFF;  addLog("[CFG] tool sniff"); return; }

  if (cmd == "autostop on")  { cfg.autoStopOnDetect = true;  addLog("[CFG] autostop on"); return; }
  if (cmd == "autostop off") { cfg.autoStopOnDetect = false; addLog("[CFG] autostop off"); return; }

  if (cmd == "preset custom") { cfg.preset = PRESET_CUSTOM; addLog("[CFG] preset custom"); return; }
  if (cmd == "preset sf7") { applyPreset(PRESET_BW125_SF7); addLog("[CFG] preset sf7"); return; }
  if (cmd == "preset sf8") { applyPreset(PRESET_BW125_SF8); addLog("[CFG] preset sf8"); return; }
  if (cmd == "preset sf9") { applyPreset(PRESET_BW125_SF9); addLog("[CFG] preset sf9"); return; }
  if (cmd == "preset sf10") { applyPreset(PRESET_BW125_SF10); addLog("[CFG] preset sf10"); return; }
  if (cmd == "preset bw250sf7") { applyPreset(PRESET_BW250_SF7); addLog("[CFG] preset bw250sf7"); return; }

#if BOARD_RF_433
  if (cmd == "preset meshcom") { applyPreset(PRESET_MESHCOM_EU); addLog("[CFG] preset meshcom"); return; }
  if (cmd == "preset aprseu") { applyPreset(PRESET_APRS_EU); addLog("[CFG] preset aprseu"); return; }
  if (cmd == "preset aprsalt1") { applyPreset(PRESET_APRS_ALT1); addLog("[CFG] preset aprsalt1"); return; }
  if (cmd == "preset aprsalt2") { applyPreset(PRESET_APRS_ALT2); addLog("[CFG] preset aprsalt2"); return; }
#endif

  if (cmd == "preset mtshortfast") { applyPreset(PRESET_MT_SHORT_FAST); addLog("[CFG] preset mtshortfast"); return; }
  if (cmd == "preset mtshortslow") { applyPreset(PRESET_MT_SHORT_SLOW); addLog("[CFG] preset mtshortslow"); return; }
  if (cmd == "preset mtmediumfast") { applyPreset(PRESET_MT_MEDIUM_FAST); addLog("[CFG] preset mtmediumfast"); return; }
  if (cmd == "preset mtmediumslow") { applyPreset(PRESET_MT_MEDIUM_SLOW); addLog("[CFG] preset mtmediumslow"); return; }
  if (cmd == "preset mtlongfast") { applyPreset(PRESET_MT_LONG_FAST); addLog("[CFG] preset mtlongfast"); return; }
  if (cmd == "preset mtlongmoderate") { applyPreset(PRESET_MT_LONG_MODERATE); addLog("[CFG] preset mtlongmoderate"); return; }
  if (cmd == "preset mtlongslow") { applyPreset(PRESET_MT_LONG_SLOW); addLog("[CFG] preset mtlongslow"); return; }
  if (cmd == "preset mtverylongslow") { applyPreset(PRESET_MT_VERY_LONG_SLOW); addLog("[CFG] preset mtverylongslow"); return; }
  if (cmd == "preset mtshortturbo") { applyPreset(PRESET_MT_SHORT_TURBO); addLog("[CFG] preset mtshortturbo"); return; }

  if (cmd.startsWith("freq ")) {
    cfg.fixedFreqMHz = cmd.substring(5).toFloat();
    clampFixedFreqToBand();
    cfg.preset = PRESET_CUSTOM;
    addLog("[CFG] freq " + String(cfg.fixedFreqMHz, 3));
    return;
  }

  if (cmd.startsWith("step ")) {
    cfg.scanStepKHz = cmd.substring(5).toFloat();
    if (cfg.scanStepKHz < 5) cfg.scanStepKHz = 5;
    addLog("[CFG] step " + String(cfg.scanStepKHz, 1));
    return;
  }

  if (cmd.startsWith("eset ")) {
    cfg.energySettleMs = cmd.substring(5).toInt();
    if (cfg.energySettleMs < 2) cfg.energySettleMs = 2;
    addLog("[CFG] energy settle " + String(cfg.energySettleMs));
    return;
  }

  if (cmd.startsWith("hset ")) {
    cfg.huntSettleMs = cmd.substring(5).toInt();
    if (cfg.huntSettleMs < 2) cfg.huntSettleMs = 2;
    addLog("[CFG] hunt settle " + String(cfg.huntSettleMs));
    return;
  }

  if (cmd.startsWith("bw ")) {
    cfg.bwKHz = cmd.substring(3).toFloat();
    cfg.preset = PRESET_CUSTOM;
    addLog("[CFG] bw " + String(cfg.bwKHz, 1));
    return;
  }

  if (cmd.startsWith("sf ")) {
    cfg.sf = cmd.substring(3).toInt();
    if (cfg.sf < 5) cfg.sf = 5;
    if (cfg.sf > 12) cfg.sf = 12;
    cfg.preset = PRESET_CUSTOM;
    addLog("[CFG] sf " + String(cfg.sf));
    return;
  }

  if (cmd.startsWith("cr ")) {
    cfg.cr = cmd.substring(3).toInt();
    if (cfg.cr < 5) cfg.cr = 5;
    if (cfg.cr > 8) cfg.cr = 8;
    cfg.preset = PRESET_CUSTOM;
    addLog("[CFG] cr " + String(cfg.cr));
    return;
  }

  if (cmd.startsWith("sync ")) {
    cfg.syncWord = (uint8_t)strtol(cmd.substring(5).c_str(), nullptr, 16);
    cfg.preset = PRESET_CUSTOM;
    addLog("[CFG] sync 0x" + String(cfg.syncWord, HEX));
    return;
  }

  if (cmd.startsWith("preamble ")) {
    cfg.preambleLen = cmd.substring(9).toInt();
    if (cfg.preambleLen < 4) cfg.preambleLen = 4;
    cfg.preset = PRESET_CUSTOM;
    addLog("[CFG] preamble " + String(cfg.preambleLen));
    return;
  }

  addLog("[CMD] unknown: " + cmd);
}

// ============================================================
// WEB
// ============================================================
String pageHtml() {
  String h;
  h += "<!DOCTYPE html><html><head><meta charset='utf-8'>";
  h += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  h += "<title>LoRa Scanner V2</title>";
  h += "<style>";
  h += "body{font-family:Arial,sans-serif;background:#0f1115;color:#e8e8e8;margin:0;padding:18px}";
  h += ".wrap{max-width:1200px;margin:auto}.card{background:#171a21;border:1px solid #2b2f39;border-radius:16px;padding:16px;margin-bottom:16px}";
  h += ".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(220px,1fr));gap:14px}";
  h += "label{display:block;margin-top:8px;font-size:14px;color:#bfc7d5}";
  h += "input,select,button{width:100%;box-sizing:border-box;padding:10px;border-radius:12px;border:1px solid #3a4150;background:#0f141d;color:#f2f2f2}";
  h += "button{width:auto;cursor:pointer}.rowbtns{display:flex;flex-wrap:wrap;gap:8px;margin-top:12px}";
  h += ".kpi{font-size:28px;font-weight:bold}.muted{color:#a8b0bf}.ok{color:#79ff9f}.bad{color:#ff8d8d}";
  h += ".meter{width:100%;height:26px;background:#0f141d;border:1px solid #3a4150;border-radius:20px;overflow:hidden}";
  h += ".bar{height:100%;width:0%;background:linear-gradient(90deg,#3f79ff,#27d37b,#ffd857,#ff6a6a)}";
  h += ".mono{font-family:Consolas,monospace;white-space:pre-wrap;background:#0b0e13;border:1px solid #2f3440;padding:12px;border-radius:12px;max-height:340px;overflow:auto}";
  h += "</style>";
  h += "<script>";
  h += "async function poll(){let r=await fetch('/status');let j=await r.json();";
  h += "document.getElementById('radio').textContent=j.radioReady?'OK':'FAIL';";
  h += "document.getElementById('radio').className=j.radioReady?'ok':'bad';";
  h += "document.getElementById('run').textContent=j.running?'RUNNING':'STOPPED';";
  h += "document.getElementById('band').textContent=j.band;";
  h += "document.getElementById('board').textContent=j.boardrf;";
  h += "document.getElementById('mode').textContent=j.tool;";
  h += "document.getElementById('freq').textContent=j.freq.toFixed(3)+' MHz';";
  h += "document.getElementById('rssi').textContent=j.rssi.toFixed(1)+' dBm';";
  h += "document.getElementById('peak').textContent=j.peak.toFixed(1)+' dBm';";
  h += "document.getElementById('cad').textContent=j.cad?'LoRa':'-';";
  h += "document.getElementById('pkts').textContent=j.packetCount;";
  h += "document.getElementById('cadhits').textContent=j.cadHitCount;";
  h += "document.getElementById('rxerr').textContent=j.rxErrorCount;";
  h += "document.getElementById('lastdet').textContent=j.lastDetectFreq>0?j.lastDetectFreq.toFixed(3)+' MHz':'-';";
  h += "document.getElementById('canresume').textContent=j.canResumeHunt?'YES':'NO';";
  h += "document.getElementById('err').textContent=j.lastError;";
  h += "let pct=(j.rssi+130.0)*100.0/80.0;if(pct<0)pct=0;if(pct>100)pct=100;document.getElementById('meterBar').style.width=pct+'%';";
  h += "document.getElementById('cli').textContent=j.logs;";
  h += "document.getElementById('pkthead').textContent=j.lastPacketSummary;";
  h += "document.getElementById('pktascii').textContent=j.lastPacketAscii;";
  h += "document.getElementById('pkthex').textContent=j.lastPacketHex;";
  h += "}";
  h += "setInterval(poll,1000);window.onload=poll;";
  h += "</script></head><body><div class='wrap'>";

  h += "<div class='card'><h1>LoRa Scanner Dashboard V2</h1>";
  h += "<div class='grid'>";
  h += "<div><div class='muted'>Radio</div><div id='radio' class='kpi'>-</div></div>";
  h += "<div><div class='muted'>Run state</div><div id='run' class='kpi'>-</div></div>";
  h += "<div><div class='muted'>Band</div><div id='band' class='kpi'>-</div></div>";
  h += "<div><div class='muted'>Board RF</div><div id='board' class='kpi'>-</div></div>";
  h += "<div><div class='muted'>Tool</div><div id='mode' class='kpi'>-</div></div>";
  h += "</div>";
  h += "<div style='margin-top:14px'><div class='muted'>RSSI meter</div><div class='meter'><div class='bar' id='meterBar'></div></div></div>";
  h += "<div class='grid' style='margin-top:14px'>";
  h += "<div><div class='muted'>Current RSSI</div><div id='rssi' class='kpi'>-</div></div>";
  h += "<div><div class='muted'>Peak RSSI</div><div id='peak' class='kpi'>-</div></div>";
  h += "<div><div class='muted'>Current Frequency</div><div id='freq' class='kpi'>-</div></div>";
  h += "<div><div class='muted'>CAD</div><div id='cad' class='kpi'>-</div></div>";
  h += "<div><div class='muted'>Packets</div><div id='pkts' class='kpi'>-</div></div>";
  h += "<div><div class='muted'>CAD hits</div><div id='cadhits' class='kpi'>-</div></div>";
  h += "<div><div class='muted'>RX errors</div><div id='rxerr' class='kpi'>-</div></div>";
  h += "<div><div class='muted'>Last detect</div><div id='lastdet' class='kpi'>-</div></div>";
  h += "<div><div class='muted'>Can resume hunt</div><div id='canresume' class='kpi'>-</div></div>";
  h += "</div>";
  h += "<div style='margin-top:10px'><div class='muted'>Last error</div><div id='err' class='muted'>-</div></div></div>";

  h += "<div class='card'><h2>Control</h2><form action='/set' method='get'><div class='grid'>";
#if BOARD_RF_433
  h += "<div><label>Band</label><select name='band'><option value='433' selected>433 MHz</option></select></div>";
#else
  h += "<div><label>Band</label><select name='band'><option value='868' selected>868 MHz</option></select></div>";
#endif
  h += "<div><label>Tool</label><select name='tool'>";
  h += "<option value='energy'" + String(cfg.toolMode == MODE_ENERGY_SCAN ? " selected" : "") + ">Energy Scan</option>";
  h += "<option value='hunt'" + String(cfg.toolMode == MODE_LORA_HUNT ? " selected" : "") + ">LoRa Hunt</option>";
  h += "<option value='sniff'" + String(cfg.toolMode == MODE_LORA_SNIFF ? " selected" : "") + ">LoRa Sniffer</option>";
  h += "</select></div>";

  h += "<div><label>Preset</label><select name='preset'>";
  h += "<option value='custom'" + String(cfg.preset == PRESET_CUSTOM ? " selected" : "") + ">Custom</option>";
  h += "<option value='sf7'" + String(cfg.preset == PRESET_BW125_SF7 ? " selected" : "") + ">BW125 SF7</option>";
  h += "<option value='sf8'" + String(cfg.preset == PRESET_BW125_SF8 ? " selected" : "") + ">BW125 SF8</option>";
  h += "<option value='sf9'" + String(cfg.preset == PRESET_BW125_SF9 ? " selected" : "") + ">BW125 SF9</option>";
  h += "<option value='sf10'" + String(cfg.preset == PRESET_BW125_SF10 ? " selected" : "") + ">BW125 SF10</option>";
  h += "<option value='bw250sf7'" + String(cfg.preset == PRESET_BW250_SF7 ? " selected" : "") + ">BW250 SF7</option>";
#if BOARD_RF_433
  h += "<option value='meshcom'" + String(cfg.preset == PRESET_MESHCOM_EU ? " selected" : "") + ">MeshCom EU</option>";
  h += "<option value='aprseu'" + String(cfg.preset == PRESET_APRS_EU ? " selected" : "") + ">LoRa APRS EU</option>";
  h += "<option value='aprsalt1'" + String(cfg.preset == PRESET_APRS_ALT1 ? " selected" : "") + ">LoRa APRS ALT1</option>";
  h += "<option value='aprsalt2'" + String(cfg.preset == PRESET_APRS_ALT2 ? " selected" : "") + ">LoRa APRS ALT2</option>";
#endif
  h += "<option value='mtshortfast'" + String(cfg.preset == PRESET_MT_SHORT_FAST ? " selected" : "") + ">Meshtastic ShortFast</option>";
  h += "<option value='mtshortslow'" + String(cfg.preset == PRESET_MT_SHORT_SLOW ? " selected" : "") + ">Meshtastic ShortSlow</option>";
  h += "<option value='mtmediumfast'" + String(cfg.preset == PRESET_MT_MEDIUM_FAST ? " selected" : "") + ">Meshtastic MediumFast</option>";
  h += "<option value='mtmediumslow'" + String(cfg.preset == PRESET_MT_MEDIUM_SLOW ? " selected" : "") + ">Meshtastic MediumSlow</option>";
  h += "<option value='mtlongfast'" + String(cfg.preset == PRESET_MT_LONG_FAST ? " selected" : "") + ">Meshtastic LongFast</option>";
  h += "<option value='mtlongmoderate'" + String(cfg.preset == PRESET_MT_LONG_MODERATE ? " selected" : "") + ">Meshtastic LongModerate</option>";
  h += "<option value='mtlongslow'" + String(cfg.preset == PRESET_MT_LONG_SLOW ? " selected" : "") + ">Meshtastic LongSlow</option>";
  h += "<option value='mtverylongslow'" + String(cfg.preset == PRESET_MT_VERY_LONG_SLOW ? " selected" : "") + ">Meshtastic VeryLongSlow</option>";
  h += "<option value='mtshortturbo'" + String(cfg.preset == PRESET_MT_SHORT_TURBO ? " selected" : "") + ">Meshtastic ShortTurbo</option>";
  h += "</select></div>";

  h += "<div><label>Fixed frequency MHz</label><input name='freq' value='" + String(cfg.fixedFreqMHz, 3) + "'></div>";
  h += "<div><label>Scan step kHz</label><input name='step' value='" + String(cfg.scanStepKHz, 1) + "'></div>";
  h += "<div><label>Energy settle ms</label><input name='eset' value='" + String(cfg.energySettleMs) + "'></div>";
  h += "<div><label>Hunt settle ms</label><input name='hset' value='" + String(cfg.huntSettleMs) + "'></div>";
  h += "<div><label>Auto stop on detect</label><select name='autostop'>";
  h += "<option value='on'" + String(cfg.autoStopOnDetect ? " selected" : "") + ">ON</option>";
  h += "<option value='off'" + String(!cfg.autoStopOnDetect ? " selected" : "") + ">OFF</option>";
  h += "</select></div>";

  h += "<div><label>BW kHz</label><input name='bw' value='" + String(cfg.bwKHz, 1) + "'></div>";
  h += "<div><label>SF</label><input name='sf' value='" + String(cfg.sf) + "'></div>";
  h += "<div><label>CR (5..8)</label><input name='cr' value='" + String(cfg.cr) + "'></div>";
  h += "<div><label>Sync Word hex</label><input name='sync' value='" + String(cfg.syncWord, HEX) + "'></div>";
  h += "<div><label>Preamble</label><input name='pre' value='" + String(cfg.preambleLen) + "'></div>";
  h += "</div><div class='rowbtns'>";
  h += "<button type='submit'>Apply now</button>";
  h += "<a href='/savecfg'><button type='button'>Save config</button></a>";
  h += "<a href='/start'><button type='button'>Start</button></a>";
  h += "<a href='/stop'><button type='button'>Stop</button></a>";
  h += "<a href='/resume'><button type='button'>Resume hunt</button></a>";
  h += "<a href='/reinit'><button type='button'>Reinit radio</button></a>";
  h += "</div></form></div>";

  h += "<div class='card'><h2>Last packet</h2>";
  h += "<div id='pkthead' class='muted'>-</div>";
  h += "<label>ASCII</label><div id='pktascii' class='mono'></div>";
  h += "<label>HEX</label><div id='pkthex' class='mono'></div>";
  h += "</div>";

  h += "<div class='card'><h2>CLI log</h2><div id='cli' class='mono'></div></div>";
  h += "</div></body></html>";
  return h;
}

void handleRoot() {
  server.send(200, "text/html", pageHtml());
}

void handleStart() {
  startRun();
  server.sendHeader("Location", "/", true);
  server.send(302, "text/plain", "");
}

void handleStop() {
  stopRun();
  server.sendHeader("Location", "/", true);
  server.send(302, "text/plain", "");
}

void handleResume() {
  resumeHunt();
  server.sendHeader("Location", "/", true);
  server.send(302, "text/plain", "");
}

void handleSaveCfg() {
  saveConfig();
  server.sendHeader("Location", "/", true);
  server.send(302, "text/plain", "");
}

void handleReinit() {
  applyAndReinit();
  server.sendHeader("Location", "/", true);
  server.send(302, "text/plain", "");
}

void handleSet() {
  cfg.band = defaultBandForBoard();

  if (server.hasArg("tool")) {
    String t = server.arg("tool");
    if (t == "hunt") cfg.toolMode = MODE_LORA_HUNT;
    else if (t == "sniff") cfg.toolMode = MODE_LORA_SNIFF;
    else cfg.toolMode = MODE_ENERGY_SCAN;
  }

  if (server.hasArg("freq")) {
    cfg.fixedFreqMHz = server.arg("freq").toFloat();
  }

  if (server.hasArg("step")) {
    cfg.scanStepKHz = server.arg("step").toFloat();
    if (cfg.scanStepKHz < 5) cfg.scanStepKHz = 5;
  }

  if (server.hasArg("eset")) {
    cfg.energySettleMs = server.arg("eset").toInt();
    if (cfg.energySettleMs < 2) cfg.energySettleMs = 2;
  }

  if (server.hasArg("hset")) {
    cfg.huntSettleMs = server.arg("hset").toInt();
    if (cfg.huntSettleMs < 2) cfg.huntSettleMs = 2;
  }

  if (server.hasArg("autostop")) {
    cfg.autoStopOnDetect = (server.arg("autostop") == "on");
  }

  String p = "custom";
  if (server.hasArg("preset")) p = server.arg("preset");

  if (p == "sf7") applyPreset(PRESET_BW125_SF7);
  else if (p == "sf8") applyPreset(PRESET_BW125_SF8);
  else if (p == "sf9") applyPreset(PRESET_BW125_SF9);
  else if (p == "sf10") applyPreset(PRESET_BW125_SF10);
  else if (p == "bw250sf7") applyPreset(PRESET_BW250_SF7);
#if BOARD_RF_433
  else if (p == "meshcom") applyPreset(PRESET_MESHCOM_EU);
  else if (p == "aprseu") applyPreset(PRESET_APRS_EU);
  else if (p == "aprsalt1") applyPreset(PRESET_APRS_ALT1);
  else if (p == "aprsalt2") applyPreset(PRESET_APRS_ALT2);
#endif
  else if (p == "mtshortfast") applyPreset(PRESET_MT_SHORT_FAST);
  else if (p == "mtshortslow") applyPreset(PRESET_MT_SHORT_SLOW);
  else if (p == "mtmediumfast") applyPreset(PRESET_MT_MEDIUM_FAST);
  else if (p == "mtmediumslow") applyPreset(PRESET_MT_MEDIUM_SLOW);
  else if (p == "mtlongfast") applyPreset(PRESET_MT_LONG_FAST);
  else if (p == "mtlongmoderate") applyPreset(PRESET_MT_LONG_MODERATE);
  else if (p == "mtlongslow") applyPreset(PRESET_MT_LONG_SLOW);
  else if (p == "mtverylongslow") applyPreset(PRESET_MT_VERY_LONG_SLOW);
  else if (p == "mtshortturbo") applyPreset(PRESET_MT_SHORT_TURBO);
  else {
    cfg.preset = PRESET_CUSTOM;
    if (server.hasArg("bw")) cfg.bwKHz = server.arg("bw").toFloat();
    if (server.hasArg("sf")) {
      cfg.sf = server.arg("sf").toInt();
      if (cfg.sf < 5) cfg.sf = 5;
      if (cfg.sf > 12) cfg.sf = 12;
    }
    if (server.hasArg("cr")) {
      cfg.cr = server.arg("cr").toInt();
      if (cfg.cr < 5) cfg.cr = 5;
      if (cfg.cr > 8) cfg.cr = 8;
    }
    if (server.hasArg("sync")) {
      cfg.syncWord = (uint8_t)strtol(server.arg("sync").c_str(), nullptr, 16);
    }
    if (server.hasArg("pre")) {
      cfg.preambleLen = server.arg("pre").toInt();
      if (cfg.preambleLen < 4) cfg.preambleLen = 4;
    }
  }

  clampFixedFreqToBand();
  applyNow();

  server.sendHeader("Location", "/", true);
  server.send(302, "text/plain", "");
}

void handleStatus() {
  String logs;
  for (int i = 0; i < logCount; i++) {
    logs += logLines[i];
    if (i + 1 < logCount) logs += "\n";
  }

  String pktSummary = "-";
  if (lastPacket.len > 0) {
    pktSummary = "[" + nowStamp() + "] " + String(lastPacket.freqMHz, 3) +
                 " MHz | RSSI " + String(lastPacket.rssi, 1) +
                 " dBm | SNR " + String(lastPacket.snr, 1) +
                 " | len " + String(lastPacket.len);
  }

  String j = "{";
  j += "\"radioReady\":" + String(radioReady ? "true" : "false") + ",";
  j += "\"running\":" + String(cfg.running ? "true" : "false") + ",";
  j += "\"band\":\"" + jsonEscape(bandName()) + "\",";
  j += "\"boardrf\":\"" + jsonEscape(boardRfName()) + "\",";
  j += "\"tool\":\"" + jsonEscape(toolModeName()) + "\",";
  j += "\"freq\":" + String(currentFreqMHz > 0 ? currentFreqMHz : cfg.fixedFreqMHz, 3) + ",";
  j += "\"rssi\":" + String(currentRSSI, 1) + ",";
  j += "\"peak\":" + String(peakRSSI, 1) + ",";
  j += "\"cad\":" + String(cadDetected ? "true" : "false") + ",";
  j += "\"packetCount\":" + String(packetCount) + ",";
  j += "\"cadHitCount\":" + String(cadHitCount) + ",";
  j += "\"rxErrorCount\":" + String(rxErrorCount) + ",";
  j += "\"lastDetectFreq\":" + String(lastDetectFreqMHz, 3) + ",";
  j += "\"canResumeHunt\":" + String(canResumeHunt ? "true" : "false") + ",";
  j += "\"lastError\":\"" + jsonEscape(lastError) + "\",";
  j += "\"lastPacketSummary\":\"" + jsonEscape(pktSummary) + "\",";
  j += "\"lastPacketAscii\":\"" + jsonEscape(lastPacket.ascii) + "\",";
  j += "\"lastPacketHex\":\"" + jsonEscape(lastPacket.hex) + "\",";
  j += "\"logs\":\"" + jsonEscape(logs) + "\"";
  j += "}";
  server.send(200, "application/json", j);
}

// ============================================================
// WIFI / SETUP / LOOP
// ============================================================
void startAP() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  delay(200);
  addLog("=====================================");
  addLog("AP attivo");
  addLog("SSID: " + String(AP_SSID));
  addLog("PASS: " + String(AP_PASS));
  addLog("IP  : " + WiFi.softAPIP().toString());
  addLog("Board RF: " + boardRfName());
  addLog("=====================================");
}

void startWeb() {
  server.on("/", handleRoot);
  server.on("/start", handleStart);
  server.on("/stop", handleStop);
  server.on("/resume", handleResume);
  server.on("/savecfg", handleSaveCfg);
  server.on("/reinit", handleReinit);
  server.on("/set", handleSet);
  server.on("/status", handleStatus);
  server.begin();
  addLog("[OK] Web server ready");
}

void setup() {
  Serial.begin(115200);
  delay(1200);

  addLog("");
  addLog("=== Heltec V3 Lite LoRa Scanner V2 ===");

  loadConfig();
  resetScanCursor();

  initRadioBase();
  startAP();
  startWeb();
  showConfig();
  printHelp();
}

void loop() {
  server.handleClient();

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialBuffer.length()) {
        processSerial(serialBuffer);
        serialBuffer = "";
      }
    } else {
      serialBuffer += c;
    }
  }

  engineStep();
}