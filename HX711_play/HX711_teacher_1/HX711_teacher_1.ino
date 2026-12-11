/*
 * LimbFit force test  (Arduino IDE 1.8.19 friendly: all serial output is ASCII/English)
 * ---------------------------------------------------------------------------
 * Purpose: see the 4 force channels live, and learn how press force maps to
 *   - LED brightness (PWM 0-255)
 *   - level 1/2/3  (the number the web game receives, e.g. LH2)
 *   - percent 0-100 (the value shown on the web force bars)
 *
 * Pins are identical to limbfit.ino:
 *   HX711 SCK (shared) GPIO4 ; DT: LH=15 RH=16 LF=17 RF=18
 *   LED (PWM): LH=25 RH=26 LF=27 RF=33
 *
 * Serial Monitor: 115200 baud, line ending = "Newline" (or "No line ending").
 * Type a command and press Send.
 *
 *   h            help
 *   t            tare (zero) - do NOT touch the sensors
 *   p            toggle Serial Plotter mode (Tools > Serial Plotter, 115200)
 *   r            toggle raw counts columns
 *   x            print PEAK force/level per channel since last x, then reset peaks
 *   m            print the force -> LED PWM -> level -> percent mapping table
 *   c <ch> <kg>  calibrate: put a KNOWN weight on channel ch (1=LH 2=RH 3=LF 4=RF),
 *                e.g.  c 1 2.0   -> prints COUNTS_PER_KG value for that channel
 *   v a b c      set level thresholds in kg, e.g.  v 1.0 3.0 6.0
 *   f <kg>       set full-scale force for LED/percent, e.g.  f 8.0
 *   b            print battery voltage once
 */

// ---------------- pins ----------------
const int PIN_BAT = 32;
const int PIN_HX_SCK = 4;
const int PIN_HX_DT[4] = {15, 16, 17, 18};
const int PIN_LED[4]   = {25, 26, 27, 33};
const char* LIMB[4] = {"LH", "RH", "LF", "RF"};

// ---------------- tunable parameters (same meaning as limbfit.ino) ----------------
float COUNTS_PER_KG[4] = {215000.f, 215000.f, 215000.f, 215000.f};  // calibrate with command c
float FULL_KG = 8.0f;                    // force at which LED is fully on / 100 percent
float LEVEL_KG[3] = {1.0f, 3.0f, 6.0f};  // thresholds for level 1/2/3
const float RELEASE_KG = 0.5f;           // below this the channel is "released"

const int PWM_FREQ = 5000, PWM_BITS = 8;

// ---------------- state ----------------
bool  present[4] = {false, false, false, false};
long  offsetRaw[4] = {0, 0, 0, 0};
long  lastRaw[4] = {0, 0, 0, 0};
float kg[4] = {0, 0, 0, 0};
int   duty[4] = {0, 0, 0, 0};
int   level[4] = {0, 0, 0, 0};      // highest level already reported (like limbfit.ino)
float peakKg[4] = {0, 0, 0, 0};
int   peakLevel[4] = {0, 0, 0, 0};

bool plotterMode = false;
bool rawColumns = false;
uint32_t tPrint = 0;
int rowCount = 0;

char cmdBuf[40];
int  cmdLen = 0;
uint32_t tLastChar = 0;

portMUX_TYPE hxMux = portMUX_INITIALIZER_UNLOCKED;

// ---------------- LED (works on ESP32 core 2.x and 3.x) ----------------
void ledAttachAll() {
  for (int i = 0; i < 4; i++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_LED[i], PWM_FREQ, PWM_BITS);
#else
    ledcSetup(i, PWM_FREQ, PWM_BITS);
    ledcAttachPin(PIN_LED[i], i);
#endif
  }
}
void ledWrite(int i, int d) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_LED[i], d);
#else
  ledcWrite(i, d);
#endif
}
void ledAll(int d) { for (int i = 0; i < 4; i++) ledWrite(i, d); }

// same mapping as limbfit.ino
int forceToDuty(float f) {
  if (f < 0.1f) return 0;
  float r = f / FULL_KG;
  if (r > 1.0f) r = 1.0f;
  return 10 + (int)(r * 245.0f);
}
int forceToLevel(float f) {
  int lv = 0;
  for (int k = 0; k < 3; k++) if (f >= LEVEL_KG[k]) lv = k + 1;
  return lv;
}
int forceToPercent(float f) {
  float p = f / FULL_KG * 100.0f;
  if (p < 0) p = 0;
  if (p > 100) p = 100;
  return (int)p;
}

// ---------------- HX711 x4, shared SCK ----------------
bool hxReady() {
  bool any = false;
  for (int i = 0; i < 4; i++) {
    if (!present[i]) continue;
    any = true;
    if (digitalRead(PIN_HX_DT[i]) != LOW) return false;
  }
  return any;
}
bool hxWait(uint32_t timeoutMs) {
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    if (hxReady()) return true;
    delay(1);
  }
  return false;
}
void hxReadAll(long out[4]) {
  uint32_t raw[4] = {0, 0, 0, 0};
  portENTER_CRITICAL(&hxMux);
  for (int b = 0; b < 24; b++) {
    digitalWrite(PIN_HX_SCK, HIGH);
    delayMicroseconds(1);
    for (int i = 0; i < 4; i++) raw[i] = (raw[i] << 1) | (uint32_t)digitalRead(PIN_HX_DT[i]);
    digitalWrite(PIN_HX_SCK, LOW);
    delayMicroseconds(1);
  }
  digitalWrite(PIN_HX_SCK, HIGH);   // 25th pulse: channel A, gain 128
  delayMicroseconds(1);
  digitalWrite(PIN_HX_SCK, LOW);
  portEXIT_CRITICAL(&hxMux);
  for (int i = 0; i < 4; i++) {
    if (raw[i] & 0x800000UL) raw[i] |= 0xFF000000UL;
    out[i] = (long)raw[i];
  }
}
int detectHx() {
  digitalWrite(PIN_HX_SCK, LOW);
  delay(100);
  for (int i = 0; i < 4; i++) present[i] = false;
  uint32_t t0 = millis();
  while (millis() - t0 < 1500) {
    for (int i = 0; i < 4; i++) if (digitalRead(PIN_HX_DT[i]) == LOW) present[i] = true;
    delay(2);
  }
  int n = 0;
  Serial.print("HX711 detect:");
  for (int i = 0; i < 4; i++) {
    Serial.print(" ");
    Serial.print(LIMB[i]);
    Serial.print(present[i] ? "=OK" : "=MISSING");
    if (present[i]) n++;
  }
  Serial.println();
  return n;
}
bool doTare() {
  long long sum[4] = {0, 0, 0, 0};
  int got = 0;
  for (int k = 0; k < 10; k++) {
    if (!hxWait(500)) break;
    long v[4];
    hxReadAll(v);
    for (int i = 0; i < 4; i++) sum[i] += v[i];
    got++;
  }
  if (!got) return false;
  for (int i = 0; i < 4; i++) { offsetRaw[i] = (long)(sum[i] / got); level[i] = 0; kg[i] = 0; peakKg[i] = 0; peakLevel[i] = 0; }
  return true;
}

// ---------------- battery ----------------
void printBattery() {
  uint32_t s = 0;
  for (int i = 0; i < 16; i++) { s += analogReadMilliVolts(PIN_BAT); delay(2); }
  int pinMv = s / 16;
  Serial.print("Battery: pin ");
  Serial.print(pinMv);
  Serial.print(" mV -> battery ");
  Serial.print(pinMv * 2);
  Serial.println(" mV (x2 divider). ~0 mV usually means no battery connected (USB power only).");
}

// ---------------- output ----------------
void printHelp() {
  Serial.println();
  Serial.println("Commands (type, then Send):");
  Serial.println("  h help | t tare | p plotter on/off | r raw columns on/off");
  Serial.println("  x peak report+reset | m mapping table | b battery");
  Serial.println("  c <ch 1-4> <kg>  calibrate with a known weight, e.g.  c 1 2.0");
  Serial.println("  v a b c          level thresholds (kg), e.g.  v 1.0 3.0 6.0");
  Serial.println("  f <kg>           full-scale force for LED and percent, e.g.  f 8.0");
  Serial.println();
  Serial.print("Now: FULL_KG=");  Serial.print(FULL_KG, 2);
  Serial.print("  LEVEL_KG=");    Serial.print(LEVEL_KG[0], 2); Serial.print("/");
  Serial.print(LEVEL_KG[1], 2);   Serial.print("/"); Serial.print(LEVEL_KG[2], 2);
  Serial.print("  RELEASE_KG=");  Serial.println(RELEASE_KG, 2);
  Serial.println("Columns per limb:  kg(approx)  pct(0-100, web bar)  Lv(0-3, game level)  pwm(0-255, LED)");
  Serial.println();
}

void printHeader() {
  Serial.println("------------------------------------------------------------------------------------------");
  Serial.println("      LH                    RH                    LF                    RF");
  Serial.println("   kg  pct Lv pwm        kg  pct Lv pwm        kg  pct Lv pwm        kg  pct Lv pwm");
}

void printRow() {
  char b[200];
  int n = 0;
  for (int i = 0; i < 4; i++) {
    if (!present[i]) {
      n += snprintf(b + n, sizeof(b) - n, "  ---  ---  - ---      ");
      continue;
    }
    n += snprintf(b + n, sizeof(b) - n, "%6.2f %3d  %d %3d      ", kg[i], forceToPercent(kg[i]), forceToLevel(kg[i]), duty[i]);
  }
  Serial.println(b);
  if (rawColumns) {
    n = 0;
    n += snprintf(b + n, sizeof(b) - n, "raw:");
    for (int i = 0; i < 4; i++) n += snprintf(b + n, sizeof(b) - n, " %s=%ld(d=%ld)", LIMB[i], lastRaw[i], lastRaw[i] - offsetRaw[i]);
    Serial.println(b);
  }
}

void printPlot() {
  // Serial Plotter format "label:value,label:value" (kg)
  for (int i = 0; i < 4; i++) {
    Serial.print(LIMB[i]);
    Serial.print(":");
    Serial.print(kg[i], 2);
    Serial.print(i < 3 ? "," : "\n");
  }
}

void printPeaks() {
  Serial.println("Peak since last reset:");
  for (int i = 0; i < 4; i++) {
    Serial.print("  "); Serial.print(LIMB[i]);
    Serial.print("  peak="); Serial.print(peakKg[i], 2);
    Serial.print(" kg  pct="); Serial.print(forceToPercent(peakKg[i]));
    Serial.print("  level="); Serial.print(forceToLevel(peakKg[i]));
    Serial.print("  pwm="); Serial.println(forceToDuty(peakKg[i]));
    peakKg[i] = 0;
  }
}

void printMapTable() {
  Serial.println("Force -> LED PWM / percent / game level (current FULL_KG and LEVEL_KG)");
  Serial.println("   kg   pwm   pct  level");
  int steps = 20;
  for (int s = 0; s <= steps; s++) {
    float f = FULL_KG * 1.25f * s / steps;
    Serial.print(f, 2);
    Serial.print("   ");
    Serial.print(forceToDuty(f));
    Serial.print("   ");
    Serial.print(forceToPercent(f));
    Serial.print("   ");
    Serial.println(forceToLevel(f));
  }
  Serial.print("Level 1 starts at "); Serial.print(LEVEL_KG[0], 2);
  Serial.print(" kg, level 2 at "); Serial.print(LEVEL_KG[1], 2);
  Serial.print(" kg, level 3 at "); Serial.print(LEVEL_KG[2], 2); Serial.println(" kg");
}

// ---------------- commands ----------------
void calibrateChannel(int ch, float weight) {
  if (ch < 1 || ch > 4 || weight <= 0) { Serial.println("Usage: c <1-4> <kg>   e.g.  c 1 2.0"); return; }
  int i = ch - 1;
  if (!present[i]) { Serial.println("That channel has no HX711 response."); return; }
  Serial.print("Calibrating "); Serial.print(LIMB[i]); Serial.println(" - keep the weight still...");
  long long sum = 0; int got = 0;
  for (int k = 0; k < 15; k++) {
    if (!hxWait(500)) break;
    long v[4]; hxReadAll(v);
    sum += v[i]; got++;
  }
  if (!got) { Serial.println("No data."); return; }
  long delta = (long)(sum / got) - offsetRaw[i];
  if (labs(delta) < 2000) { Serial.println("Almost no change from the tare value: is the weight on the right sensor? Did you tare first (t)?"); return; }
  float scale = fabsf((float)delta) / weight;
  COUNTS_PER_KG[i] = scale;
  Serial.print("  raw delta = "); Serial.print(delta);
  Serial.print("  ->  COUNTS_PER_KG["); Serial.print(i); Serial.print("] = "); Serial.println(scale, 0);
  Serial.println("  (applied now; copy this number into limbfit.ino COUNTS_PER_KG[] to keep it)");
}

void handleCommand(char* s) {
  while (*s == ' ') s++;
  if (!*s) return;
  switch (s[0]) {
    case 'h': case '?': printHelp(); rowCount = 0; break;
    case 't': Serial.println(doTare() ? "Tare done." : "Tare failed (no HX711 data)."); break;
    case 'p': plotterMode = !plotterMode; if (!plotterMode) { rowCount = 0; Serial.println("Plotter mode OFF"); } break;
    case 'r': rawColumns = !rawColumns; Serial.println(rawColumns ? "Raw columns ON" : "Raw columns OFF"); break;
    case 'x': printPeaks(); rowCount = 0; break;
    case 'm': printMapTable(); rowCount = 0; break;
    case 'b': printBattery(); break;
    case 'c': { int ch = 0; float w = 0; if (sscanf(s + 1, "%d %f", &ch, &w) == 2) calibrateChannel(ch, w); else Serial.println("Usage: c <1-4> <kg>   e.g.  c 1 2.0"); } break;
    case 'v': { float a, b, c; if (sscanf(s + 1, "%f %f %f", &a, &b, &c) == 3 && a > 0 && b > a && c > b) { LEVEL_KG[0] = a; LEVEL_KG[1] = b; LEVEL_KG[2] = c; Serial.println("Level thresholds updated."); } else Serial.println("Usage: v a b c  (increasing kg values) e.g.  v 1.0 3.0 6.0"); } break;
    case 'f': { float f; if (sscanf(s + 1, "%f", &f) == 1 && f > 0) { FULL_KG = f; Serial.println("FULL_KG updated."); } else Serial.println("Usage: f <kg>  e.g.  f 8.0"); } break;
    default: Serial.println("Unknown command. Type h for help.");
  }
}

void pollSerial() {
  while (Serial.available()) {
    int c = Serial.read();
    tLastChar = millis();
    if (c == '\n' || c == '\r') {
      if (cmdLen) { cmdBuf[cmdLen] = 0; handleCommand(cmdBuf); cmdLen = 0; }
    } else if (cmdLen < (int)sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = (char)c;
    }
  }
  // "No line ending" setting: run the command after 400 ms of silence
  if (cmdLen && millis() - tLastChar > 400) { cmdBuf[cmdLen] = 0; handleCommand(cmdBuf); cmdLen = 0; }
}

// ---------------- Arduino ----------------
void setup() {
  Serial.begin(115200);
  delay(300);
  ledAttachAll();
  ledAll(0);
  pinMode(PIN_HX_SCK, OUTPUT);
  digitalWrite(PIN_HX_SCK, LOW);
  for (int i = 0; i < 4; i++) pinMode(PIN_HX_DT[i], INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_BAT, ADC_11db);

  Serial.println();
  Serial.println("LimbFit force test");
  for (int n = 0; n < 3; n++) { ledAll(255); delay(220); ledAll(0); delay(220); }  // boot blink x3
  int found = detectHx();
  if (found) {
    Serial.println("Taring... do not touch the sensors.");
    Serial.println(doTare() ? "Tare done." : "Tare failed.");
  } else {
    Serial.println("No HX711 found. Check wiring (VCC/GND/DT/SCK). Retrying every 3 s...");
  }
  printHelp();
}

void loop() {
  pollSerial();

  // no sensor at all: keep retrying detection
  bool any = present[0] || present[1] || present[2] || present[3];
  if (!any) {
    static uint32_t tRetry = 0;
    if (millis() - tRetry > 3000) {
      tRetry = millis();
      if (detectHx()) { doTare(); }
    }
    return;
  }

  if (hxWait(30)) {
    long v[4];
    hxReadAll(v);
    for (int i = 0; i < 4; i++) {
      if (!present[i]) { kg[i] = 0; duty[i] = 0; ledWrite(i, 0); continue; }
      lastRaw[i] = v[i];
      float f = (float)(v[i] - offsetRaw[i]) / COUNTS_PER_KG[i];
      if (f < 0) f = 0;
      kg[i] = 0.6f * kg[i] + 0.4f * f;           // light low-pass, same as limbfit.ino
      duty[i] = forceToDuty(kg[i]);
      ledWrite(i, duty[i]);
      if (kg[i] > peakKg[i]) peakKg[i] = kg[i];

      // event logic same as limbfit.ino: report each time force crosses UP into a higher level
      int lv = forceToLevel(kg[i]);
      if (kg[i] < RELEASE_KG) {
        level[i] = 0;
      } else if (lv > level[i]) {
        if (!plotterMode) {
          for (int k = level[i] + 1; k <= lv; k++) {
            Serial.print(">>> EVENT sent to game: "); Serial.print(LIMB[i]); Serial.print(k);
            Serial.print("   (force "); Serial.print(kg[i], 2); Serial.println(" kg)");
          }
        }
        level[i] = lv;
        if (lv > peakLevel[i]) peakLevel[i] = lv;
      }
    }
  }

  uint32_t period = plotterMode ? 50 : 200;
  if (millis() - tPrint >= period) {
    tPrint = millis();
    if (plotterMode) {
      printPlot();
    } else {
      if (rowCount % 20 == 0) printHeader();
      printRow();
      rowCount++;
    }
  }
}
