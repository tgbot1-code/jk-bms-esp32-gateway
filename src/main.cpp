#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <Preferences.h>
#include <WiFiManager.h>
#include <NimBLEDevice.h>
#include <ArduinoJson.h>
#include <esp_task_wdt.h>
#include <rom/rtc.h>

#define BOOT_BTN 0
#define DEFAULT_API "https://railway.app"
#define WDT_TIMEOUT_SEC 60

// --- RTC-память для сохранения логов при Watchdog / Panic / Restart ---
RTC_NOINIT_ATTR char rtcLogBuf[1024];
RTC_NOINIT_ATTR uint32_t rtcMagic;
RTC_NOINIT_ATTR bool rtcHasCrashLog;

Preferences prefs;
String cfg_code = "";
String cfg_api = DEFAULT_API;
String cfg_mac = "";

struct FoundBms {
  String mac;
  String name;
  int rssi;
};
std::vector<FoundBms> scannedBms;
String bestMac = "";
int bestRssi = -999;

struct BmsData {
  bool valid = false;
  unsigned long lastMs = 0;
  float v = 0, i = 0, p = 0, soc = 0, rem_ah = 0, tot_ah = 0;
  float min_c = 0, max_c = 0, t_mos = 0, t1 = 0, t2 = 0;
  int bal = 0;
  String err = "";
} bms;

uint8_t frameBuf[360];
size_t frameLen = 0;
NimBLEClient* pClient = nullptr;
NimBLERemoteCharacteristic* pChr = nullptr;
volatile bool bleConnected = false;

// --- Логирование в Serial + RTC кольцевой буфер ---
String getResetReasonStr() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "POWERON";
    case ESP_RST_EXT:      return "EXT_PIN";
    case ESP_RST_SW:       return "SW_RESTART";
    case ESP_RST_PANIC:    return "CRASH_PANIC";
    case ESP_RST_INT_WDT:  return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT:      return "OTHER_WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT_LOW_5V";
    default:               return "UNKNOWN";
  }
}

void logDebug(const String& msg) {
  Serial.println(msg);
  String line = "[" + String(millis() / 1000) + "s] " + msg + "\n";
  size_t curLen = strlen(rtcLogBuf);
  size_t addLen = line.length();
  if (addLen >= sizeof(rtcLogBuf)) return;

  if (curLen + addLen >= sizeof(rtcLogBuf) - 1) {
    size_t shift = (curLen + addLen) - (sizeof(rtcLogBuf) - 1) + 128;
    if (shift > curLen) shift = curLen;
    memmove(rtcLogBuf, rtcLogBuf + shift, curLen - shift + 1);
    curLen = strlen(rtcLogBuf);
  }
  strcat(rtcLogBuf, line.c_str());
}

void initRtcLog() {
  if (rtcMagic != 0xDEADBEEF) {
    memset(rtcLogBuf, 0, sizeof(rtcLogBuf));
    rtcMagic = 0xDEADBEEF;
    rtcHasCrashLog = false;
  } else {
    esp_reset_reason_t r = esp_reset_reason();
    if (r != ESP_RST_POWERON && r != ESP_RST_EXT) {
      rtcHasCrashLog = true;
    }
  }
  logDebug("[BOOT] Reason: " + getResetReasonStr());
}

class ScanCallbacks : public NimBLEAdvertisedDeviceCallbacks {
  void onResult(NimBLEAdvertisedDevice* dev) override {
    String name = dev->haveName() ? String(dev->getName().c_str()) : "";
    String mac = String(dev->getAddress().toString().c_str());
    mac.toUpperCase();
    bool isJk = dev->isAdvertisingService(NimBLEUUID((uint16_t)0xFFE0)) ||
                mac.startsWith("C8:47:8C") || name.indexOf("JK") >= 0;
    if (isJk) {
      int rssi = dev->getRSSI();
      bool exists = false;
      for (auto& b : scannedBms) {
        if (b.mac == mac) { b.rssi = rssi; exists = true; break; }
      }
      if (!exists) scannedBms.push_back({mac, name.length() ? name : "JK-BMS", rssi});
      if (rssi > bestRssi) { bestRssi = rssi; bestMac = mac; }
    }
  }
};

class ClientCallbacks : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient* client) override {
    bleConnected = true;
    logDebug("[BLE] Connected");
  }
  void onDisconnect(NimBLEClient* client) override {
    bleConnected = false;
    pChr = nullptr;
    frameLen = 0;
    logDebug("[BLE] Disconnected");
  }
};

void scanBms(int durationSec) {
  logDebug("[BLE] Scanning...");
  NimBLEScan* pScan = NimBLEDevice::getScan();
  pScan->setAdvertisedDeviceCallbacks(new ScanCallbacks(), false);
  pScan->setActiveScan(true);
  pScan->start(durationSec, false);
  pScan->clearResults();
}

uint8_t jkCrc(const uint8_t* data, size_t len) {
  uint8_t crc = 0;
  for (size_t k = 0; k < len; k++) crc += data[k];
  return crc;
}

void sendJkCmd(uint8_t cmd) {
  if (!bleConnected || !pChr) return;
  uint8_t pkt[20] = {0xAA, 0x55, 0x90, 0xEB, cmd, 0x00};
  pkt[19] = jkCrc(pkt, 19);
  pChr->writeValue(pkt, 20, false);
}

void parseJkFrame(const uint8_t* f, size_t len) {
  if (len < 160 || f[0] != 0x55 || f[1] != 0xAA || f[2] != 0xEB || f[3] != 0x90 || f[4] != 0x02) return;
  if (jkCrc(f, 299) != f[299]) return;

  auto u16 = [&](int o) { return (uint16_t)(f[o] | (f[o+1] << 8)); };
  auto s16 = [&](int o) { return (int16_t)(f[o] | (f[o+1] << 8)); };
  auto u32 = [&](int o) { return (uint32_t)(f[o] | (f[o+1] << 8) | (f[o+2] << 16) | (f[o+3] << 24)); };
  auto s32 = [&](int o) { return (int32_t)(f[o] | (f[o+1] << 8) | (f[o+2] << 16) | (f[o+3] << 24)); };

  float v32 = u32(150) * 0.001f;
  float v24 = u32(118) * 0.001f;
  int off = (v32 > 10.0f && v32 < 120.0f) ? 0 : ((v24 > 10.0f && v24 < 120.0f) ? -32 : -999);
  if (off == -999) return;

  int maxCells = (off == 0) ? 32 : 24;
  float mn = 9.9f, mx = 0.0f;
  for (int c = 0; c < maxCells; c++) {
    float cv = u16(6 + c * 2) * 0.001f;
    if (cv > 1.5f && cv < 5.0f) {
      if (cv < mn) mn = cv;
      if (cv > mx) mx = cv;
    }
  }
  bms.min_c = (mn < 9.0f) ? mn : 0;
  bms.max_c = mx;
  bms.t_mos = s16(144 + off) * 0.1f;
  bms.v = u32(150 + off) * 0.001f;
  bms.i = s32(158 + off) * 0.001f;
  bms.p = bms.v * bms.i;
  bms.t1 = s16(162 + off) * 0.1f;
  bms.t2 = s16(164 + off) * 0.1f;
  uint16_t alm = u16(166 + off);
  bms.err = (alm > 0) ? ("Alarm 0x" + String(alm, HEX)) : "";
  bms.bal = f[172 + off] > 0 ? 1 : 0;
  bms.soc = f[173 + off];
  bms.rem_ah = u32(174 + off) * 0.001f;
  bms.tot_ah = u32(178 + off) * 0.001f;
  bms.valid = true;
  bms.lastMs = millis();
}

void notifyCb(NimBLERemoteCharacteristic* chr, uint8_t* data, size_t len, bool isNotify) {
  if (len >= 4 && data[0] == 0x55 && data[1] == 0xAA && data[2] == 0xEB && data[3] == 0x90) {
    frameLen = 0;
  }
  if (frameLen + len <= sizeof(frameBuf)) {
    memcpy(frameBuf + frameLen, data, len);
    frameLen += len;
    if (frameLen >= 300) {
      parseJkFrame(frameBuf, frameLen);
      frameLen = 0;
    }
  } else {
    frameLen = 0;
  }
}

unsigned long lastScanMs = 0;

bool connectBms() {
  String target = cfg_mac.length() ? cfg_mac : bestMac;
  if (!target.length()) {
    if (millis() - lastScanMs > 20000) {
      lastScanMs = millis();
      scanBms(4);
      target = bestMac;
    }
    if (!target.length()) return false;
  }

  if (pClient && (!bleConnected || !pClient->isConnected() || pChr == nullptr)) {
    pChr = nullptr;
    bleConnected = false;
    NimBLEDevice::deleteClient(pClient);
    pClient = nullptr;
  }

  if (!pClient) {
    pClient = NimBLEDevice::createClient();
    pClient->setClientCallbacks(new ClientCallbacks(), false);
  }

  if (bleConnected && pClient->isConnected() && pChr != nullptr) return true;

  logDebug("[BLE] Connecting to " + target);
  if (!pClient->connect(NimBLEAddress(target.c_str()))) {
    logDebug("[BLE] Connect failed");
    NimBLEDevice::deleteClient(pClient);
    pClient = nullptr;
    return false;
  }

  NimBLERemoteService* svc = pClient->getService(NimBLEUUID((uint16_t)0xFFE0));
  if (!svc) { NimBLEDevice::deleteClient(pClient); pClient = nullptr; return false; }

  pChr = svc->getCharacteristic(NimBLEUUID((uint16_t)0xFFE1));
  if (!pChr) { NimBLEDevice::deleteClient(pClient); pClient = nullptr; return false; }

  if (pChr->canNotify()) pChr->subscribe(true, notifyCb);
  delay(150);
  sendJkCmd(0x97);
  delay(300);
  sendJkCmd(0x96);
  return true;
}

void setup() {
  Serial.begin(115200);
  initRtcLog();

  pinMode(BOOT_BTN, INPUT_PULLUP);
  prefs.begin("jkbms", false);
  cfg_code = prefs.getString("code", "");
  cfg_api = prefs.getString("api", DEFAULT_API);
  cfg_mac = prefs.getString("mac", "");

  NimBLEDevice::init("");
  scanBms(5);
  lastScanMs = millis();

  WiFiManager wm;
  WiFiManagerParameter p_code("code", "Код привязки из бота (JK-XXXX-XX)", cfg_code.c_str(), 16);
  WiFiManagerParameter p_api("api", "URL сервера", cfg_api.c_str(), 120);

  String html = "<br/><label>Выберите батарею JK BMS:</label><select name='bms_sel' style='width:100%;padding:8px;margin-top:5px;'>";
  html += "<option value=''>Автовыбор самой близкой (" + (bestMac.length() ? bestMac : "не найдено") + ")</option>";
  for (auto& b : scannedBms) {
    String sel = (b.mac == cfg_mac) ? " selected" : "";
    html += "<option value='" + b.mac + "'" + sel + ">" + b.name + " [" + b.mac + "] (" + String(b.rssi) + " dBm)</option>";
  }
  html += "</select>";
  WiFiManagerParameter p_bms_html(html.c_str());

  wm.addParameter(&p_code);
  wm.addParameter(&p_api);
  wm.addParameter(&p_bms_html);
  wm.setConfigPortalTimeout(180);

  if (!wm.autoConnect("JK-BMS-Setup")) {
    logDebug("[WiFi] Portal timeout, restarting");
    ESP.restart();
  }

  WiFi.setAutoReconnect(true);

  String newCode = String(p_code.getValue());
  newCode.trim(); newCode.toUpperCase();
  if (newCode.length() > 0) { cfg_code = newCode; prefs.putString("code", cfg_code); }

  String newApi = String(p_api.getValue());
  newApi.trim();
  if (newApi.endsWith("/")) newApi.remove(newApi.length() - 1);
  if (newApi.startsWith("http")) { cfg_api = newApi; prefs.putString("api", cfg_api); }

  if (wm.server && wm.server->hasArg("bms_sel")) {
    cfg_mac = wm.server->arg("bms_sel");
    prefs.putString("mac", cfg_mac);
  }

  esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
  esp_task_wdt_add(NULL);
  logDebug("[SYS] Setup complete, IP: " + WiFi.localIP().toString());
}

unsigned long lastSendMs = 0, lastHbMs = 0, lastPollMs = 0, btnDownMs = 0, wifiDownMs = 0;
int httpFailStreak = 0;

void loop() {
  esp_task_wdt_reset();

  // Сброс настроек по удержанию BOOT > 5 сек
  if (digitalRead(BOOT_BTN) == LOW) {
    if (btnDownMs == 0) btnDownMs = millis();
    else if (millis() - btnDownMs > 5000) {
      WiFiManager wm;
      wm.resetSettings();
      prefs.clear();
      ESP.restart();
    }
  } else {
    btnDownMs = 0;
  }

  // Мягкий контроль и восстановление Wi-Fi (без затирания настроек)
  if (WiFi.status() != WL_CONNECTED) {
    if (wifiDownMs == 0) {
      wifiDownMs = millis();
      logDebug("[WiFi] Disconnected");
    }
    if (millis() - wifiDownMs > 15000) {
      logDebug("[WiFi] Reconnecting...");
      WiFi.reconnect();
      wifiDownMs = millis();
    }
  } else {
    wifiDownMs = 0;
  }

  // Опрос и поддержание связи с JK BMS
  if (millis() - lastPollMs > 4000) {
    lastPollMs = millis();
    if (connectBms() && (millis() - bms.lastMs > 10000)) {
      sendJkCmd(0x96);
    }
  }

  // Отправка телеметрии + диагностический блок
  if (bms.valid && (millis() - bms.lastMs < 30000) && (millis() - lastSendMs > 5000) && cfg_code.length() > 0) {
    lastSendMs = millis();
    if (WiFi.status() == WL_CONNECTED) {
      WiFiClientSecure client;
      client.setInsecure();
      client.setTimeout(5);
      HTTPClient http;
      http.setTimeout(5000);
      http.setReuse(false);

      if (http.begin(client, cfg_api + "/api/v1/telemetry")) {
        http.addHeader("Content-Type", "application/json");
        JsonDocument doc;
        doc["device_code"] = cfg_code;
        doc["v"] = round(bms.v * 100) / 100.0;
        doc["i"] = round(bms.i * 100) / 100.0;
        doc["p"] = round(bms.p * 10) / 10.0;
        doc["soc"] = bms.soc;
        doc["rem_ah"] = round(bms.rem_ah * 10) / 10.0;
        doc["tot_ah"] = round(bms.tot_ah * 10) / 10.0;
        doc["min_c"] = round(bms.min_c * 1000) / 1000.0;
        doc["max_c"] = round(bms.max_c * 1000) / 1000.0;
        doc["bal"] = bms.bal;
        doc["t_mos"] = round(bms.t_mos * 10) / 10.0;
        doc["t1"] = round(bms.t1 * 10) / 10.0;
        doc["t2"] = round(bms.t2 * 10) / 10.0;
        doc["err"] = bms.err;

        JsonObject dbg = doc["dbg"].to<JsonObject>();
        dbg["up"] = millis() / 1000;
        dbg["heap"] = ESP.getFreeHeap();
        dbg["w_rssi"] = WiFi.RSSI();
        dbg["b_rssi"] = (bleConnected && pClient) ? pClient->getRssi() : 0;
        dbg["rst"] = getResetReasonStr();

        if (rtcHasCrashLog && strlen(rtcLogBuf) > 0) {
          doc["crash_log"] = String(rtcLogBuf);
        }

        String body;
        serializeJson(doc, body);
        int code = http.POST(body);

        if (code == 200) {
          httpFailStreak = 0;
          if (rtcHasCrashLog) {
            rtcHasCrashLog = false;
            memset(rtcLogBuf, 0, sizeof(rtcLogBuf));
            Serial.println("[DBG] Crash log delivered & cleared");
          }
        } else {
          httpFailStreak++;
          logDebug("[HTTP] Fail code: " + String(code) + " (streak: " + String(httpFailStreak) + ")");
          if (httpFailStreak == 10) {
            WiFi.reconnect();
          }
        }
        http.end();
      }
      client.stop();
    }
  }

  // Авто-сброс радиомодуля при отсутствии данных от BMS > 5 минут (300 сек)
  if (millis() > 300000 && (millis() - bms.lastMs > 300000)) {
    logDebug("[BLE] No BMS frames > 5m, restarting...");
    delay(100);
    ESP.restart();
  }

  // Аварийный Heartbeat раз в 30 сек, если от BMS нет пакетов > 30 сек (но Wi-Fi работает)
  if ((!bms.valid || (millis() - bms.lastMs >= 30000)) && (millis() > 30000) && (millis() - lastHbMs > 30000) && cfg_code.length() > 0) {
    lastHbMs = millis();
    if (WiFi.status() == WL_CONNECTED) {
      WiFiClientSecure client;
      client.setInsecure();
      client.setTimeout(5);
      HTTPClient http;
      http.setTimeout(5000);
      http.setReuse(false);

      if (http.begin(client, cfg_api + "/api/v1/telemetry")) {
        http.addHeader("Content-Type", "application/json");
        JsonDocument doc;
        doc["device_code"] = cfg_code;
        doc["offline_bms"] = true;

        JsonObject dbg = doc["dbg"].to<JsonObject>();
        dbg["up"] = millis() / 1000;
        dbg["heap"] = ESP.getFreeHeap();
        dbg["w_rssi"] = WiFi.RSSI();
        dbg["b_rssi"] = (bleConnected && pClient) ? pClient->getRssi() : 0;
        dbg["rst"] = getResetReasonStr();

        if (strlen(rtcLogBuf) > 0) {
          doc["live_log"] = String(rtcLogBuf);
        }
        if (rtcHasCrashLog && strlen(rtcLogBuf) > 0) {
          doc["crash_log"] = String(rtcLogBuf);
        }

        String body;
        serializeJson(doc, body);
        int code = http.POST(body);
        if (code == 200 && rtcHasCrashLog) {
          rtcHasCrashLog = false;
          memset(rtcLogBuf, 0, sizeof(rtcLogBuf));
        }
        http.end();
      }
      client.stop();
    }
  }

  // Защита от критической фрагментации памяти
  if (ESP.getFreeHeap() < 25000) {
    logDebug("[SYS] Low heap (" + String(ESP.getFreeHeap()) + "), restarting...");
    delay(100);
    ESP.restart();
  }
}
