 /*
 * 四肢肌力訓練系統 LimbFit — ESP32 韌體
 * ---------------------------------------------------------------
 * 功能
 *  1. 開機 4 顆 LED 同步閃爍 3 次作為提醒
 *  2. GPIO32 偵測電池電量（2 顆 100kΩ 分壓）
 *  3. 4 顆 HX711（共用 SCK、各自 DT）偵測左手/右手/左腳/右腳力量
 *     每個通道對應 1 顆 LED（PWM），力量越大 LED 越亮
 *  4. 力量達門檻時，經 WiFi + EMQX MQTT 發布事件，例如 LH2 = 左手 2 級力道
 *
 * 開發環境：Arduino IDE，Board = "ESP32 Dev Module"
 * 需要的函式庫：PubSubClient（Nick O'Leary），其餘為 ESP32 內建
 * 相容 ESP32 Arduino core 2.x 與 3.x
 *
 * 訓練判定在 ESP32 本地完成，不依賴網路；斷網時 LED 與計算照常運作。
 *
 * v2：針對「燒錄後不斷重開機」的修正與診斷
 *  - 序列埠輸出改為英文（Arduino IDE 1.8.19 可正常顯示），開機先印出「重開機原因」
 *  - WiFi 延後到 LED 閃爍、感測器歸零完成後才啟動，並降低 WiFi 發射功率，減少瞬間電流
 *  - MQTT 連線逾時縮短為 3 秒，避免連不上 broker 時程式卡住
 *  - USE_WIFI = 0 可完全關閉網路，只測本地功能（用來判斷重開機是否與 WiFi 有關）
 */

#include <WiFi.h>
#include <PubSubClient.h>
#include "esp_system.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// ============ 診斷開關 ============
#define USE_WIFI 1                    // 1 = 啟用 WiFi/MQTT；0 = 關閉（只測本地：LED、力量、序列埠）
#define DISABLE_BROWNOUT_DEBUG 0      // 1 = 關閉欠壓偵測（僅用來除錯！若關閉後不再重開機，代表供電不足）
const uint32_t WIFI_START_DELAY_MS = 1500;   // 歸零後等待供電穩定再啟動 WiFi

// ============ 使用者設定 ============
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";

const char* MQTT_HOST = "broker.emqx.io";
const uint16_t MQTT_PORT = 1883;
// Topic 前綴（公用 broker 容易撞名，可改成自己獨特的字串；網頁端要同步修改）
const char* TOPIC_EVENT  = "DL/limbfit/event";   // 事件：LH1 / RF3 ...
const char* TOPIC_FORCE  = "DL/limbfit/force";   // 即時力量 JSON（0~100 %）
const char* TOPIC_STATUS = "DL/limbfit/status";  // 電量與上線狀態（retained）
const char* TOPIC_CMD    = "DL/limbfit/cmd";     // 指令：tare

// ============ 腳位 ============
const int PIN_BAT = 32;                 // 電池分壓輸入（ADC1_CH4，與 WiFi 不衝突）
const int PIN_HX_SCK = 4;               // 4 顆 HX711 共用 SCK
const int PIN_HX_DT[4]  = {15, 16, 17, 18};  // 0=左手 1=右手 2=左腳 3=右腳
const int PIN_LED[4]    = {25, 26, 27, 33};  // 對應各通道的 LED（建議串 220Ω）
const char* LIMB_NAME[4] = {"LH", "RH", "LF", "RF"};

// ============ 力量參數（請依實際校正調整） ============
// 每公斤對應的 HX711 原始計數。10 kg 荷重元在 3.3V 激發、增益 128 時約 21.5 萬 / kg，
// 實際值請用已知砝碼校正：scale = (加重後原始值 - 歸零原始值) / 砝碼公斤數
float COUNTS_PER_KG[4] = {215000.f, 215000.f, 215000.f, 215000.f};
const float FULL_KG = 6.0f;                         // LED 全亮對應的力量
const float LEVEL_KG[3] = {0.5f, 1.0f, 1.5f};       // 1/2/3 級力道門檻
const float RELEASE_KG = 0.2f;                      // 低於此值視為放開，才能再次觸發
const uint32_t EVENT_MIN_GAP_MS = 150;              // 同一通道事件最短間隔（防連擊）

// ============ PWM ============
const int PWM_FREQ = 5000;
const int PWM_BITS = 8;

// ============ 狀態 ============
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

bool     chPresent[4] = {false, false, false, false};
long     chOffset[4]  = {0, 0, 0, 0};
float    chKg[4]      = {0, 0, 0, 0};
int      chLevel[4]   = {0, 0, 0, 0};     // 目前已觸發的最高等級
uint32_t chLastEvt[4] = {0, 0, 0, 0};

int      batMv = 0, batPct = 0;
uint32_t tForce = 0, tStatus = 0, tBat = 0, tWifi = 0, tMqtt = 0;
volatile bool tareRequested = false;

portMUX_TYPE hxMux = portMUX_INITIALIZER_UNLOCKED;

// ---------- LED ----------
void ledAttach(int pin) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, PWM_FREQ, PWM_BITS);
#else
  static int ch = 0;
  ledcSetup(ch, PWM_FREQ, PWM_BITS);
  ledcAttachPin(pin, ch);
  ch++;
#endif
}

void ledWrite(int idx, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_LED[idx], duty);
#else
  ledcWrite(idx, duty);
#endif
}

void ledAll(int duty) {
  for (int i = 0; i < 4; i++) ledWrite(i, duty);
}

void bootBlink3() {
  for (int n = 0; n < 3; n++) {
    ledAll(255);
    delay(220);
    ledAll(0);
    delay(220);
  }
}

// 力量 → 亮度：低於 0.1kg 全滅；其餘線性對應並保留可見底限
int forceToDuty(float kg) {
  if (kg < 0.1f) return 0;
  float f = kg / FULL_KG;
  if (f > 1.0f) f = 1.0f;
  return 10 + (int)(f * 245.0f);
}

// ---------- HX711（共用 SCK，4 路同步讀取） ----------
bool hxChannelReady(int i) { return digitalRead(PIN_HX_DT[i]) == LOW; }

// 等待所有「存在」的通道都就緒。逾時回傳 false
bool hxWaitReady(uint32_t timeoutMs) {
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    bool all = true;
    bool any = false;
    for (int i = 0; i < 4; i++) {
      if (!chPresent[i]) continue;
      any = true;
      if (!hxChannelReady(i)) { all = false; break; }
    }
    if (any && all) return true;
    delay(1);
  }
  return false;
}

// 同時時脈讀出 4 路 24-bit，結尾第 25 個脈衝 = 通道 A、增益 128
void hxReadAll(long out[4]) {
  uint32_t raw[4] = {0, 0, 0, 0};
  portENTER_CRITICAL(&hxMux);
  for (int b = 0; b < 24; b++) {
    digitalWrite(PIN_HX_SCK, HIGH);
    delayMicroseconds(1);
    for (int i = 0; i < 4; i++) {
      raw[i] = (raw[i] << 1) | (uint32_t)digitalRead(PIN_HX_DT[i]);
    }
    digitalWrite(PIN_HX_SCK, LOW);
    delayMicroseconds(1);
  }
  digitalWrite(PIN_HX_SCK, HIGH);   // 第 25 脈衝
  delayMicroseconds(1);
  digitalWrite(PIN_HX_SCK, LOW);
  portEXIT_CRITICAL(&hxMux);

  for (int i = 0; i < 4; i++) {
    if (raw[i] & 0x800000UL) raw[i] |= 0xFF000000UL;  // 24-bit 符號擴展
    out[i] = (long)raw[i];
  }
}

// 偵測哪些通道有接 HX711（DT 在 1.5 秒內會被拉低者視為存在）
void hxDetect() {
  digitalWrite(PIN_HX_SCK, LOW);   // 確保 HX711 未進入斷電
  uint32_t t0 = millis();
  while (millis() - t0 < 1500) {
    for (int i = 0; i < 4; i++) {
      if (hxChannelReady(i)) chPresent[i] = true;
    }
    delay(2);
  }
  Serial.print("HX711 detect:");
  for (int i = 0; i < 4; i++) {
    Serial.printf(" %s=%s", LIMB_NAME[i], chPresent[i] ? "OK" : "MISSING");
  }
  Serial.println();
}

// 歸零：取 10 筆平均。請在感測器未受力時執行
void hxTare() {
  long sum[4] = {0, 0, 0, 0};
  int n = 0;
  for (int k = 0; k < 10; k++) {
    if (!hxWaitReady(500)) break;
    long v[4];
    hxReadAll(v);
    for (int i = 0; i < 4; i++) sum[i] += v[i];
    n++;
  }
  if (n == 0) { Serial.println("Tare failed: no HX711 response"); return; }
  for (int i = 0; i < 4; i++) {
    chOffset[i] = sum[i] / n;
    chLevel[i] = 0;
  }
  Serial.println("Tare done");
}

// ---------- 電池 ----------
// 單顆鋰電池電壓 → 百分比（粗略對照表）
int batteryPercent(int mv) {
  static const int V[]  = {3300, 3500, 3600, 3700, 3800, 3900, 4000, 4100, 4200};
  static const int P[]  = {   0,    5,   15,   30,   50,   65,   80,   92,  100};
  if (mv <= V[0]) return 0;
  if (mv >= V[8]) return 100;
  for (int i = 1; i < 9; i++) {
    if (mv <= V[i]) {
      return P[i - 1] + (P[i] - P[i - 1]) * (mv - V[i - 1]) / (V[i] - V[i - 1]);
    }
  }
  return 100;
}

void readBattery() {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) { sum += analogReadMilliVolts(PIN_BAT); delay(2); }
  int pinMv = sum / 16;
  batMv = pinMv * 2;             // 分壓 1:1，還原為電池電壓
  batPct = batteryPercent(batMv);
}

// ---------- MQTT / WiFi ----------
void onMqttMessage(char* topic, byte* payload, unsigned int len) {
  String s;
  for (unsigned int i = 0; i < len; i++) s += (char)payload[i];
  s.trim();
  s.toLowerCase();
  if (s == "tare") tareRequested = true;
}

void publishStatus() {
  if (!mqtt.connected()) return;
  char buf[96];
  snprintf(buf, sizeof(buf), "{\"online\":1,\"bat\":%d,\"mv\":%d}", batPct, batMv);
  mqtt.publish(TOPIC_STATUS, buf, true);
}

void wifiMqttService() {
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - tWifi > 15000) {     // 非阻塞重連（給足連線時間，不要頻繁中斷）
      tWifi = millis();
      WiFi.reconnect();
    }
    return;
  }
  if (!mqtt.connected()) {
    if (millis() - tMqtt > 3000) {
      tMqtt = millis();
      String cid = "limbfit_" + String((uint32_t)ESP.getEfuseMac(), HEX);
      if (mqtt.connect(cid.c_str(), nullptr, nullptr, TOPIC_STATUS, 1, true, "{\"online\":0}")) {
        mqtt.subscribe(TOPIC_CMD);
        publishStatus();
        Serial.println("MQTT connected");
      }
    }
    return;
  }
  mqtt.loop();
}

// ---------- 事件判定（只在力道往上跨越門檻時觸發） ----------
void evaluateEvents() {
  for (int i = 0; i < 4; i++) {
    if (!chPresent[i]) continue;
    float kg = chKg[i];
    int lv = 0;
    for (int k = 0; k < 3; k++) if (kg >= LEVEL_KG[k]) lv = k + 1;

    if (kg < RELEASE_KG) {
      chLevel[i] = 0;                       // 放開後重置，才可再次觸發
    } else if (lv > chLevel[i]) {
      if (millis() - chLastEvt[i] >= EVENT_MIN_GAP_MS || chLevel[i] > 0) {
        // 若一次用力過猛、跳過中間等級，逐級補發（例如 0→3 會依序發 1、2、3），
        // 讓網頁端「輕/中/重力道」模式都能收到各自需要的等級
        for (int k = chLevel[i] + 1; k <= lv; k++) {
          char msg[8];
          snprintf(msg, sizeof(msg), "%s%d", LIMB_NAME[i], k);
          Serial.printf("EVENT %s (%.2f kg)\n", msg, kg);
          if (mqtt.connected()) mqtt.publish(TOPIC_EVENT, msg);
        }
        chLevel[i] = lv;
        chLastEvt[i] = millis();
      }
    }
  }
}

void publishForce() {
  if (!mqtt.connected()) return;
  char buf[96];
  int p[4];
  for (int i = 0; i < 4; i++) {
    float f = chKg[i] / FULL_KG * 100.0f;
    if (f < 0) f = 0;
    if (f > 100) f = 100;
    p[i] = (int)f;
  }
  snprintf(buf, sizeof(buf), "{\"LH\":%d,\"RH\":%d,\"LF\":%d,\"RF\":%d}", p[0], p[1], p[2], p[3]);
  mqtt.publish(TOPIC_FORCE, buf);
}

// ---------- 重開機原因 ----------
const char* resetReasonText(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:   return "POWERON (normal power-up)";
    case ESP_RST_SW:        return "SW (software restart)";
    case ESP_RST_PANIC:     return "PANIC (program crash / exception)";
    case ESP_RST_INT_WDT:   return "INT_WDT (interrupt watchdog)";
    case ESP_RST_TASK_WDT:  return "TASK_WDT (task watchdog)";
    case ESP_RST_WDT:       return "WDT (other watchdog)";
    case ESP_RST_BROWNOUT:  return "BROWNOUT (supply voltage dropped -> power problem)";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP wake";
    case ESP_RST_EXT:       return "EXT (reset pin)";
    default:                return "UNKNOWN";
  }
}

// ---------- Arduino ----------
void setup() {
#if DISABLE_BROWNOUT_DEBUG
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);   // 僅除錯用
#endif
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.print("Reset reason: ");
  Serial.println(resetReasonText(esp_reset_reason()));
#if USE_WIFI
  Serial.println("WiFi: enabled (starts after tare)");
#else
  Serial.println("WiFi: DISABLED (USE_WIFI = 0)");
#endif

  // 1) LED 與開機提示（最先執行，讓使用者知道已通電）
  for (int i = 0; i < 4; i++) ledAttach(PIN_LED[i]);
  ledAll(0);
  bootBlink3();

  // 2) 腳位、電池
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_BAT, ADC_11db);
  pinMode(PIN_HX_SCK, OUTPUT);
  digitalWrite(PIN_HX_SCK, LOW);
  for (int i = 0; i < 4; i++) pinMode(PIN_HX_DT[i], INPUT);
  readBattery();
  Serial.printf("Battery: %d mV (%d%%)\n", batMv, batPct);

  // 3) HX711 偵測與歸零（請在開機時不要踩踏或按壓）
  hxDetect();
  hxTare();

  // 4) 網路（非阻塞，不影響本地訓練）
  //    延後啟動並降低發射功率：WiFi 連線瞬間電流可達 300 mA 以上，供電不足時會欠壓重開機
#if USE_WIFI
  delay(WIFI_START_DELAY_MS);
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_11dBm);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setKeepAlive(20);
  mqtt.setSocketTimeout(3);
  Serial.println("WiFi started");
#endif
  Serial.println("Setup done");
}

void loop() {
#if USE_WIFI
  wifiMqttService();
#endif

  if (tareRequested) { tareRequested = false; hxTare(); }

  // 讀力量（有任何通道就緒資料時才讀，hxWaitReady 內含短暫等待）
  if (hxWaitReady(30)) {
    long v[4];
    hxReadAll(v);
    for (int i = 0; i < 4; i++) {
      if (!chPresent[i]) { chKg[i] = 0; continue; }
      float kg = (float)(v[i] - chOffset[i]) / COUNTS_PER_KG[i];
      if (kg < 0) kg = 0;
      chKg[i] = 0.6f * chKg[i] + 0.4f * kg;   // 輕度低通濾波
      ledWrite(i, forceToDuty(chKg[i]));
    }
    evaluateEvents();
  }

  uint32_t now = millis();
  if (now - tForce > 200) { tForce = now; publishForce(); }
  if (now - tBat > 5000)  { tBat = now; readBattery(); }
  if (now - tStatus > 10000) { tStatus = now; publishStatus(); }

  // 序列埠指令：t = 歸零；d = 顯示原始值（校正時用）
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 't') tareRequested = true;
    if (c == 'd') {
      Serial.printf("kg  LH=%.2f RH=%.2f LF=%.2f RF=%.2f | bat=%dmV %d%%\n",
                    chKg[0], chKg[1], chKg[2], chKg[3], batMv, batPct);
    }
  }
}
