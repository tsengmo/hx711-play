#include "HX711.h"

const int DT_PIN = 16;
const int SCK_PIN = 4;

HX711 scale;

// 將係數改為正數（若上壓還是負數，請改回負號或對調 A+/A- 線）
float calibration_factor = 215.0; 

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== HX711 壓力測試與歸零修正 ===");

  scale.begin(DT_PIN, SCK_PIN);
  scale.set_scale(calibration_factor);
  
  Serial.println("請保持感測器完全懸空且無負載，準備歸零...");
  delay(2000); // 給你 2 秒鐘把手移開
  scale.tare(); // 歸零
  
  Serial.println("歸零完成！請開始測試壓力和放開。");
}

void loop() {
  scale.set_scale(calibration_factor);

  if (scale.is_ready()) {
    float weight_g = scale.get_units(5);
    
    // 防飄移過濾：如果放開後數值在 -15g 到 15g 之間，直接強制歸零顯示 0.0g
    if (weight_g > -15.0 && weight_g < 15.0) {
      weight_g = 0.0;
    }

    Serial.print("重量: ");
    Serial.print(weight_g, 1);
    Serial.println(" g");
  }

  // 支援隨時按 't' 重新歸零
  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 't' || cmd == 'T') {
      scale.tare();
      Serial.println(">>> 手動重新歸零完成 <<<");
    }
  }

  delay(200);
}
