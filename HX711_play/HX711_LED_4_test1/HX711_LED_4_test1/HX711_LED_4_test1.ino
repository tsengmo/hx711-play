#include "HX711.h"

// --- 腳位定義 (對應配線圖) ---
const int COMMON_SCK_PIN = 4;   // 四顆 HX711 共用 SCK

// 四組 HX711 DT 腳位
const int DT_HAND_L = 15;       // 左手 HX711 #1
const int DT_HAND_R = 16;       // 右手 HX711 #2
const int DT_FOOT_L = 17;       // 左腳 HX711 #3
const int DT_FOOT_R = 18;       // 四顆 HX711 #4

// 四顆 LED 腳位 (使用 PWM)
const int LED_HAND_L = 25;      // 左手 LED
const int LED_HAND_R = 26;      // 右手 LED
const int LED_FOOT_L = 27;      // 左腳 LED
const int LED_FOOT_R = 33;      // 右腳 LED

// ESP32 LEDC PWM 設定參數 (相容 ESP32 核心 v3.x 語法)
const double LEDC_FREQ = 5000.0;     // 頻率 5kHz (新版需要用 double)
const int LEDC_RESOLUTION = 8;  // 8位元解析度 (0 - 255)

// 對應 4 個通道 (Channel 0 ~ 3)
const int CHAN_HAND_L = 0;
const int CHAN_HAND_R = 1;
const int CHAN_FOOT_L = 2;
const int CHAN_FOOT_R = 3;

// 建立 4 個 HX711 物件
HX711 scaleHandL;
HX711 scaleHandR;
HX711 scaleFootL;
HX711 scaleFootR;

// 校準係數 (可根據單顆測試時算出的數值修改，預設 215.0)
float calibration_factor = 215.0;

// 壓力閾值 (單位：公克 g)。大於此數值 LED 會開始隨壓力增亮或全亮
const float PRESSURE_THRESHOLD = 300.0; 

// 輔助函式：初始化並設定 LED 亮度 (相容新版 ESP32 語法)
void setupLedPWM(int pin, int channel) {
  // 新版 ESP32 核心使用 ledcAttach 代替 ledcSetup 與 ledcAttachPin
  ledcAttach(pin, LEDC_FREQ, LEDC_RESOLUTION);
  ledcWrite(pin, 0); // 預設熄滅
}

// 輔助函式：寫入亮度（兼容新舊版）
void writeLed(int pin, int channel, int brightness) {
  ledcWrite(pin, brightness);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== 四肢肌力訓練系統初始化 ===");

  // 1. 初始化 4 顆 LED 腳位與 PWM
  setupLedPWM(LED_HAND_L, CHAN_HAND_L);
  setupLedPWM(LED_HAND_R, CHAN_HAND_R);
  setupLedPWM(LED_FOOT_L, CHAN_FOOT_L);
  setupLedPWM(LED_FOOT_R, CHAN_FOOT_R);

  // 2. 開機提醒：四顆 LED 同步閃爍 3 次
  Serial.println("開機提醒：LED 同步閃爍 3 次...");
  for (int i = 0; i < 3; i++) {
    // 全亮
    ledcWrite(LED_HAND_L, 255);
    ledcWrite(LED_HAND_R, 255);
    ledcWrite(LED_FOOT_L, 255);
    ledcWrite(LED_FOOT_R, 255);
    delay(300);
    // 熄滅
    ledcWrite(LED_HAND_L, 0);
    ledcWrite(LED_HAND_R, 0);
    ledcWrite(LED_FOOT_L, 0);
    ledcWrite(LED_FOOT_R, 0);
    delay(300);
  }

  // 3. 初始化 4 個 HX711 模組 (共用 SCK)
  scaleHandL.begin(DT_HAND_L, COMMON_SCK_PIN);
  scaleHandR.begin(DT_HAND_R, COMMON_SCK_PIN);
  scaleFootL.begin(DT_FOOT_L, COMMON_SCK_PIN);
  scaleFootR.begin(DT_FOOT_R, COMMON_SCK_PIN);

  // 套用校準係數
  scaleHandL.set_scale(calibration_factor);
  scaleHandR.set_scale(calibration_factor);
  scaleFootL.set_scale(calibration_factor);
  scaleFootR.set_scale(calibration_factor);

  // 4. 感測器自動歸零 (約 2 秒，請保持無負載)
  Serial.println("正在進行感測器歸零，請勿碰觸感測器...");
  delay(1000);
  scaleHandL.tare();
  scaleHandR.tare();
  scaleFootL.tare();
  scaleFootR.tare();
  Serial.println("系統就緒，開始偵測四肢壓力！");
}

// 根據讀數計算對應的 LED 亮度 (0 ~ 255)
int calculateBrightness(float weight) {
  if (weight < 20.0) return 0; // 濾除微小雜訊
  if (weight >= PRESSURE_THRESHOLD) return 255; // 超過閾值全亮
  
  // 在閾值內呈現線性漸亮
  return map((long)weight, 0, (long)PRESSURE_THRESHOLD, 0, 255);
}

void loop() {
  float wHandL = 0, wHandR = 0, wFootL = 0, wFootR = 0;

  // 讀取四個感測器的重量 (g)
  if (scaleHandL.is_ready()) wHandL = scaleHandL.get_units(1);
  if (scaleHandR.is_ready()) wHandR = scaleHandR.get_units(1);
  if (scaleFootL.is_ready()) wFootL = scaleFootL.get_units(1);
  if (scaleFootR.is_ready()) wFootR = scaleFootR.get_units(1);

  // 防飄移過濾（數值在 -15g ~ 15g 之間強制歸零）
  if (wHandL > -15.0 && wHandL < 15.0) wHandL = 0;
  if (wHandR > -15.0 && wHandR < 15.0) wHandR = 0;
  if (wFootL > -15.0 && wFootL < 15.0) wFootL = 0;
  if (wFootR > -15.0 && wFootR < 15.0) wFootR = 0;

  // 計算各通道 LED 應有的亮度
  int brightHandL = calculateBrightness(wHandL);
  int brightHandR = calculateBrightness(wHandR);
  int brightFootL = calculateBrightness(wFootL);
  int brightFootR = calculateBrightness(wFootR);

  // 寫入 PWM 亮度至對應 LED 腳位
  ledcWrite(LED_HAND_L, brightHandL);
  ledcWrite(LED_HAND_R, brightHandR);
  ledcWrite(LED_FOOT_L, brightFootL);
  ledcWrite(LED_FOOT_R, brightFootR);

  // 除錯輸出：在序列埠監控視窗檢視各部位重量
  Serial.printf("左手:%.1fg | 右手:%.1fg | 左腳:%.1fg | 右腳:%.1fg\n", 
                wHandL, wHandR, wFootL, wFootR);

  delay(100); // 更新頻率
}
