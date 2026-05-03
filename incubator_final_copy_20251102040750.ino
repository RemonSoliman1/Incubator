/* Incubator Controller - Full version
   - DHT22 primary, DHT11 backup
   - DS18B20 infant probe
   - MAX30100 (Pulse Oximeter) using MAX30100_PulseOximeter.h
   - HX711 x2 (20kg & 5kg)
   - ACS712 analog reading (no external lib required)
   - OLED 128x64 I2C (Adafruit SSD1306)
   - 3 presets + manual edit, full startup checks, icons & buzzer alerts
   Board: Arduino UNO / Nano / Mega (I2C pins A4/A5 on AVR)
*/

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <HX711.h>
#include <MAX30100_PulseOximeter.h>

// ---------------- PINS ----------------
#define DHT22_PIN      2
#define DHT11_PIN      3
#define ONE_WIRE_BUS   4
#define BUZZER_PIN     5
#define HEATER_PIN     6
#define HUMIDIFIER_PIN 7
#define FAN_PIN        8
#define BUTTON_UP      9
#define BUTTON_DOWN    10
#define BUTTON_MODE    11
#define HX711_20_DT    12
#define HX711_20_SCK   13
#define HX711_5_DT     A0
#define HX711_5_SCK    A1
#define ACS_PIN        A2   // ACS712 analog out (centered ~2.5V)

// ---------------- DISPLAY ----------------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ---------------- SENSORS/OBJECTS ----------------
DHT dht22(DHT22_PIN, DHT22);
DHT dht11(DHT11_PIN, DHT11); // backup
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature ds18b20(&oneWire);
PulseOximeter pox;
HX711 hx20;
HX711 hx5;

// ---------------- GLOBALS ----------------
float envTemp = NAN;    // environment temp (primary DHT22 or fallback DHT11)
float envHum  = NAN;
float infantTemp = NAN; // DS18B20
float spo2 = NAN;
float hr   = NAN;
float weight20 = NAN;
float weight5  = NAN;
float heaterCurrent_mA = 0.0;

bool dht22_ok=false, dht11_ok=false, ds18_ok=false, pox_ok=false, hx20_ok=false, hx5_ok=false;

unsigned long lastSensorMillis = 0;
const unsigned long SENSOR_INTERVAL = 1000; // ms

// ---------------- MODES & PRESETS ----------------
enum IncubatorMode { INCUBATOR_MODE_NEONATAL=0, INCUBATOR_MODE_PREEMIE, INCUBATOR_MODE_WARM, INCUBATOR_MODE_MANUAL };
IncubatorMode currentMode = INCUBATOR_MODE_NEONATAL;

struct Preset { float temp; float hum; const char* name; };
Preset presets[] = {
  {34.0, 60.0, "Neonatal"},
  {36.5, 70.0, "Preemie"},
  {32.0, 55.0, "Warm"}
};
const int PRESET_COUNT = sizeof(presets)/sizeof(presets[0]);

float setTemp = presets[0].temp;
float setHum  = presets[0].hum;

// Manual edit state
bool inManualEdit = false;
bool editFieldIsTemp = true; // true=edit temp, false=edit hum

// ---------------- BUTTON / DEBOUNCE ----------------
unsigned long lastBtnDebounce = 0;
const unsigned long BTN_DEBOUNCE_MS = 50;

// Mode long press detection
unsigned long modePressedTime = 0;
const unsigned long LONG_PRESS_MS = 2000;

// For flashing alert overlay
unsigned long lastAlertFlash = 0;
bool alertVisible = false;

// ---------------- ALERTS & THRESHOLDS ----------------
const float OVERCURRENT_THRESHOLD_mA = 3000.0; // 3 A
const float OVERHEAT_THRESHOLD_C = 38.0;
const float SPO2_CRIT = 88.0;
const float HR_LOW = 80.0;
const float HR_HIGH = 160.0;

// ---------------- BUZZER PATTERNS ----------------
void beepOK()    { tone(BUZZER_PIN, 1000, 120); delay(140); noTone(BUZZER_PIN); }        // short OK
void beepFail()  { tone(BUZZER_PIN, 400, 300); }         // failure
void beepWarn()  { tone(BUZZER_PIN, 700, 200); delay(220); noTone(BUZZER_PIN); }
void beepLong()  { tone(BUZZER_PIN, 700, 800); }

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);
  Wire.begin();

  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(HEATER_PIN, OUTPUT);
  pinMode(HUMIDIFIER_PIN, OUTPUT);
  pinMode(FAN_PIN, OUTPUT);
  pinMode(BUTTON_UP, INPUT_PULLUP);
  pinMode(BUTTON_DOWN, INPUT_PULLUP);
  pinMode(BUTTON_MODE, INPUT_PULLUP);

  digitalWrite(FAN_PIN, HIGH); // fan always on

  // OLED init
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("SSD1306 init failed");
    while (1) delay(1000);
  }
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  // sensors init
  dht22.begin();
  dht11.begin();
  ds18b20.begin();
  hx20.begin(HX711_20_DT, HX711_20_SCK);
  hx5.begin(HX711_5_DT, HX711_5_SCK);

  // MAX30100 init (use your installed variant)
  pox_ok = pox.begin();
  if (!pox_ok) Serial.println("MAX30100 init failed or not present");

  // short wait then run startup checks
  delay(300);
  startupCheck();
  // show ready
  display.clearDisplay();
  display.setCursor(0,0);
  display.println("System Ready");
  display.display();
  beepOK();
  delay(600);
}

// ---------------- STARTUP CHECK ----------------
void startupCheck() {
  display.clearDisplay();
  display.setCursor(0,0);
  display.println("Sensor Check...");
  display.display();
  delay(200);

  // DHT22
  float t22 = dht22.readTemperature();
  float h22 = dht22.readHumidity();
  dht22_ok = (!isnan(t22) && !isnan(h22));

  // DHT11
  float t11 = dht11.readTemperature();
  float h11 = dht11.readHumidity();
  dht11_ok = (!isnan(t11) && !isnan(h11));

  // DS18B20
  ds18b20.requestTemperatures();
  float tInf = ds18b20.getTempCByIndex(0);
  ds18_ok = (tInf != DEVICE_DISCONNECTED_C && !isnan(tInf));

  // HX711
  hx20_ok = hx20.is_ready();
  hx5_ok  = hx5.is_ready();

  // Pox already set into pox_ok from setup()

  // ACS read quick: just ensure ADC works (no library)
  float cur = readCurrent_mA(); // will return noise if not wired; okay

  // write results on display
  display.clearDisplay();
  display.setCursor(0,0);
  display.print("DHT22: "); display.println(dht22_ok ? "OK" : "FAIL");
  display.print("DHT11: "); display.println(dht11_ok ? "OK" : "FAIL");
  display.print("DS18B20: "); display.println(ds18_ok ? "OK" : "FAIL");
  display.print("MAX30100: "); display.println(pox_ok ? "OK" : "FAIL");
  display.print("HX711s: "); display.println((hx20_ok && hx5_ok) ? "OK" : "FAIL");
  display.display();

  // audible
  if (dht22_ok && (ds18_ok) && pox_ok && hx20_ok && hx5_ok) {
    beepOK();
  } else {
    beepFail();
  }
  delay(2000);
}

// ---------------- MAIN LOOP ----------------
void loop() {
  // poll MAX30100
  if (pox_ok) pox.update();

  // handle buttons (MODE long press detection etc.)
  handleButtons();

  // sensor read interval
  if (millis() - lastSensorMillis >= SENSOR_INTERVAL) {
    lastSensorMillis = millis();
    readSensors();
    checkSafety();
  }

  controlOutputs();
  updateDisplay();
}

// ---------------- READ SENSORS ----------------
void readSensors() {
  // Read DHT22 primary
  float t22 = dht22.readTemperature();
  float h22 = dht22.readHumidity();

  if (!isnan(t22) && !isnan(h22)) {
    envTemp = t22;
    envHum = h22;
    dht22_ok = true;
  } else {
    // fallback to DHT11 for both temp & hum
    float t11 = dht11.readTemperature();
    float h11 = dht11.readHumidity();
    if (!isnan(t11) && !isnan(h11)) {
      envTemp = t11;
      envHum = h11;
      dht22_ok = false;
      dht11_ok = true;
      // warn once
      Serial.println("DHT22 fail — using DHT11 fallback");
      beepWarn();
    } else {
      // both failed
      dht22_ok = false;
      dht11_ok = false;
      envTemp = NAN;
      envHum = NAN;
      alertSensorFail();
    }
  }

  // DS18B20 infant temp
  ds18b20.requestTemperatures();
  float tInf = ds18b20.getTempCByIndex(0);
  if (tInf != DEVICE_DISCONNECTED_C && !isnan(tInf)) {
    infantTemp = tInf;
    ds18_ok = true;
  } else {
    ds18_ok = false;
    infantTemp = NAN;
    Serial.println("DS18B20 fail");
    alertSensorFail();
  }

  // MAX30100
  if (pox_ok) {
    spo2 = pox.getSpO2();
    hr   = pox.getHeartRate();
    // some libraries return 0 if invalid — treat 0 or NAN as invalid
    if (isnan(spo2) || spo2<=0) pox_ok = false;
  }

  // HX711 values (use get_units if dev library supports; otherwise get_value)
  if (hx20_ok) {
    weight20 = hx20.get_units(5); // calibrate scale factor separately
  } else weight20 = NAN;
  if (hx5_ok) {
    weight5 = hx5.get_units(5);
  } else weight5 = NAN;

  // ACS712 current reading
  heaterCurrent_mA = readCurrent_mA();
}

// ---------------- ACS712 analog read (mA) ----------------
#define ACS_SENSITIVITY_V_PER_A 0.185  // V/A for ACS712 5A
float readCurrent_mA() {
  int raw = analogRead(ACS_PIN);
  float voltage = (raw / 1023.0) * 5.0;
  float amps = (voltage - 2.5) / ACS_SENSITIVITY_V_PER_A; // signed amps
  return fabs(amps) * 1000.0; // mA absolute
}

// ---------------- SAFETY / ALERT CHECKS ----------------
void alertSensorFail() {
  // Visual + audible sensor fail
  display.clearDisplay();
  display.setCursor(0,12);
  display.setTextSize(1);
  display.println("⚠ SENSOR FAILURE");
  display.println("Check DHT/DS18/HX711/POX");
  display.display();
  beepFail();
  delay(800);
}

void checkSafety() {
  // Overcurrent
  if (heaterCurrent_mA > OVERCURRENT_THRESHOLD_mA) {
    // cut heater immediately and alert
    digitalWrite(HEATER_PIN, LOW);
    display.clearDisplay();
    display.setCursor(0,12);
    display.println("⚡ POWER HIGH!");
    display.print("I: "); display.print(heaterCurrent_mA/1000.0,2); display.println(" A");
    display.display();
    beepLong();
    delay(1000);
  }

  // Overheat environmental
  if (!isnan(envTemp) && envTemp > OVERHEAT_THRESHOLD_C) {
    digitalWrite(HEATER_PIN, LOW);
    display.clearDisplay();
    display.setCursor(0,12);
    display.println("🔥 OVERHEAT!");
    display.print("Env: "); display.print(envTemp,1); display.println(" C");
    display.display();
    beepLong();
    delay(1000);
  }

  // Infant vitals critical
  if (pox_ok && (spo2 < SPO2_CRIT || hr < HR_LOW || hr > HR_HIGH)) {
    display.clearDisplay();
    display.setCursor(0,12);
    display.println("💓 INFANT ALERT!");
    display.print("SpO2: "); display.print(spo2,1); display.print("% ");
    display.print("HR: "); display.println(hr,0);
    display.display();
    // urgent pattern
    for (int i=0;i<4;i++){ tone(BUZZER_PIN, 900, 150); delay(180); }
  }
}

// ---------------- CONTROL HEATER & HUMIDIFIER ----------------
void controlOutputs() {
  // heater simple hysteresis control based on setTemp
  if (!isnan(envTemp) && !inManualEdit) {
    if (envTemp < setTemp - 0.3) digitalWrite(HEATER_PIN, HIGH);
    else if (envTemp > setTemp + 0.3) digitalWrite(HEATER_PIN, LOW);
  }
  // If DHT sensors failed, keep heater off for safety
  if (!dht22_ok && !dht11_ok) digitalWrite(HEATER_PIN, LOW);

  // Humidifier control (simple hysteresis)
  if (!isnan(envHum)) {
    if (envHum < setHum - 2.0) digitalWrite(HUMIDIFIER_PIN, HIGH);
    else if (envHum > setHum + 2.0) digitalWrite(HUMIDIFIER_PIN, LOW);
  } else digitalWrite(HUMIDIFIER_PIN, LOW);
}

// ---------------- DISPLAY ----------------
void drawHeaderStatusIcons() {
  // small icons to indicate sensor health row
  display.setTextSize(1);
  display.setCursor(0,0);
  display.print(dht22_ok ? "🌡" : "⚠"); display.print(" ");
  display.print(ds18_ok ? "👶" : "⚠"); display.print(" ");
  display.print(pox_ok ? "❤️" : "⚠"); display.print(" ");
  display.print((hx20_ok && hx5_ok) ? "⚖" : "⚠");
  display.println();
}

void updateDisplay() {
  display.clearDisplay();
  display.setTextSize(1);
  drawHeaderStatusIcons();

  // Main readings block
  display.setCursor(0,12);
  // Env Temp/Hum
  display.print("Temp: ");
  if (isnan(envTemp)) display.print("--.-");
  else display.print(envTemp,1);
  display.print("C  Hum: ");
  if (isnan(envHum)) display.print("--");
  else display.print(envHum,0);
  display.println("%");

  // Infant temp
  display.print("Infant: ");
  if (isnan(infantTemp)) display.print("--.-");
  else display.print(infantTemp,1);
  display.println("C");

  // SpO2 & HR
  display.print("SpO2: ");
  if (!pox_ok || isnan(spo2) || spo2<=0) display.print("--");
  else display.print(spo2,0);
  display.print("% HR: ");
  if (!pox_ok || isnan(hr) || hr<=0) display.print("--");
  else display.print(hr,0);
  display.println();

  // Weights
  display.print("W20: ");
  if (isnan(weight20)) display.print("--");
  else display.print(weight20,1);
  display.print("  W5: ");
  if (isnan(weight5)) display.print("--");
  else display.print(weight5,1);
  display.println(" kg");

  // Current & setpoints
  display.print("I: ");
  display.print(heaterCurrent_mA/1000.0,2); display.print("A  ");
  display.print("Tset: "); display.print(setTemp,1); display.print("C ");
  display.print("Hset: "); display.print(setHum,0); display.println("%");

  // Mode line
  display.print("Mode: ");
  if (currentMode==INCUBATOR_MODE_NEONATAL) display.print("Neonatal");
  else if (currentMode==INCUBATOR_MODE_PREEMIE) display.print("Preemie");
  else if (currentMode==INCUBATOR_MODE_WARM) display.print("Warm");
  else display.print("Manual");

  // If in manual edit, show indicator and which field
  if (inManualEdit) {
    display.print("  [EDIT ");
    display.print(editFieldIsTemp ? "T" : "H");
    display.print("]");
  }

  display.display();
}

// ---------------- BUTTON HANDLING ----------------
void handleButtons() {
  static bool lastModeState = HIGH;
  static bool lastUpState = HIGH;
  static bool lastDownState = HIGH;

  bool modeState = digitalRead(BUTTON_MODE);
  bool upState = digitalRead(BUTTON_UP);
  bool downState = digitalRead(BUTTON_DOWN);

  // MODE long-press detection
  if (modeState == LOW && lastModeState == HIGH) {
    modePressedTime = millis();
  } else if (modeState == HIGH && lastModeState == LOW) {
    unsigned long held = millis() - modePressedTime;
    if (held >= LONG_PRESS_MS) {
      // toggle manual edit mode
      inManualEdit = !inManualEdit;
      if (!inManualEdit) {
        // exiting manual edit -> save or clamp
        clampSetpoints();
      } else {
        // entering manual edit -> switch to manual mode
        currentMode = INCUBATOR_MODE_MANUAL;
      }
      beepOK();
      delay(200);
    } else {
      // short press: cycle modes (only when not in manual edit)
      if (!inManualEdit) {
        cycleMode();
      }
    }
  }
  lastModeState = modeState;

  // UP button
  if (upState == LOW && lastUpState == HIGH) {
    if (inManualEdit) {
      if (editFieldIsTemp) setTemp += 0.1;
      else setHum += 1.0;
      beepOK();
    } else {
      // quick fine adjust even in auto
      setTemp += 0.1;
      beepOK();
    }
    delay(120);
  }
  lastUpState = upState;

  // DOWN button
  if (downState == LOW && lastDownState == HIGH) {
    if (inManualEdit) {
      if (editFieldIsTemp) setTemp -= 0.1;
      else setHum -= 1.0;
      beepOK();
    } else {
      setTemp -= 0.1;
      beepOK();
    }
    delay(120);
  }
  lastDownState = downState;

  // If in manual edit, long-press MODE switches which field to edit (T <-> H)
  static unsigned long modeHoldStart = 0;
  if (inManualEdit) {
    if (modeState == LOW && modeHoldStart==0) modeHoldStart = millis();
    if (modeState == LOW && (millis() - modeHoldStart) >= 1200) {
      // long-ish press while in edit toggles field
      editFieldIsTemp = !editFieldIsTemp;
      beepWarn();
      modeHoldStart = millis() + 2000; // avoid repeated toggles
    }
    if (modeState == HIGH) modeHoldStart = 0;
  }
}

// ---------------- MODE HELPERS ----------------
void cycleMode() {
  int n = (int)currentMode;
  n = (n + 1) % 4;
  currentMode = (IncubatorMode)n;
  if (currentMode == INCUBATOR_MODE_MANUAL) {
    // keep setpoints as is
  } else {
    // apply preset
    setTemp = presets[(int)currentMode].temp;
    setHum  = presets[(int)currentMode].hum;
  }
  beepOK();
}

void clampSetpoints() {
  if (setTemp < 20.0) setTemp = 20.0;
  if (setTemp > 40.0) setTemp = 40.0;
  if (setHum < 20.0) setHum = 20.0;
  if (setHum > 95.0) setHum = 95.0;
}
