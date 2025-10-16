// ==== INCLUDE ====
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <esp_now.h>
#include <WiFi.h>

// ====== OLED CONFIG ======
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define OLED_SDA 21
#define OLED_SCL 22
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ====== ENUM ======
enum class GearPosition { P, N, D };
enum class SystemState { OFF, OLED_ON, POWER_ON };

// ====== TRẠNG THÁI HỆ THỐNG ======
struct SystemStatus {
  bool brakePressed;
  bool startStopPressed;
  GearPosition gear;
  float rpm;
  float current;
  float voltage;
  SystemState state;
};
SystemStatus status = {false, false, GearPosition::N, 0.0, 0.0, 0.0, SystemState::OFF};

// ==== GỬI DỮ LIỆU QUA ESP-NOW ====
typedef struct struct_message {
  bool brakePressed;
  bool startStopPressed;
  bool gearP;
  bool gearN;
  bool gearD;
  float rpm;
  float current;
  float voltage;
  float power;
  bool relayActive;
  bool ledSys1;
  bool ledSys2;
  bool ledSys3;
  int state; // 0=OFF, 1=OLED_ON, 2=POWER_ON
} struct_message;

struct_message txData;
esp_now_peer_info_t peerInfo;

// Địa chỉ MAC ESP32 nhận
uint8_t receiverMac[] = {0xD0, 0xEF, 0x76, 0x5C, 0xB6, 0x28};  // <-- MAC Address: D0:EF:76:5C:B6:28

unsigned long lastSendESPNow = 0;
const unsigned long sendIntervalESPNow = 50; // ms

// ====== PIN ======
#define PIN_BRAKE              13
#define PIN_ENGINE_START_STOP  14
#define PIN_GEAR_P             26
#define PIN_GEAR_D             25
#define ENCODER_A              34
#define ENCODER_B              35
#define PIN_LED_SYS_1          5
#define PIN_LED_SYS_2          18
#define PIN_LED_SYS_3          19
#define PIN_ENGINE_RELAY       2
#define CURRENT_SENSOR_PIN     32
#define VOLTAGE_SENSOR_PIN     33

// ====== ENCODER ======
const int PULSES_PER_REV = 514;
volatile long encoder_value = 0;
#define RPM_SAMPLE_COUNT 5
float rpmBuffer[200];
int rpmIndex = 0;
bool rpmFilled = false;

// ====== RELAY ======
bool relayActive = false;

// ====== DEBOUNCE ======
const unsigned long debounceDelay = 50;
bool lastButtonReading = HIGH;
bool stableButtonState = HIGH;
unsigned long lastDebounceTime = 0;

// ====== EMERGENCY SHUTDOWN ======
unsigned long pressStartTime = 0;
bool emergencyHandled = false;

// ====== ERROR DISPLAY ======
String errorCode = "";
unsigned long errorStartTime = 0;

// ====== SPLASH SCREEN ======
bool splashShown = false;
unsigned long splashStart = 0;

// ====== DÒNG ĐIỆN ======
const float VCC = 3.3;
const float sensitivity = 0.066;
const float ADC_SCALE = VCC / 4095.0;
const float V_OFFSET = 1889.4 * ADC_SCALE;
float adcAvgCurrent = 0;
unsigned long lastCurrentRead = 0;

// ====== ĐIỆN ÁP ======
const float V_REF = 3.3;
const int ADC_MAX = 4095;
const float R1 = 11998.0;
const float R2 = 2867.0;
const float VOLTAGE_DIVIDER_RATIO = (R1 + R2) / R2;
float adcAvgVoltage = 0;
unsigned long lastVoltageRead = 0;

// ====== LỌC TRUNG BÌNH ĐỘNG ======
#define FILTER_SIZE 10
float currentBuffer[FILTER_SIZE] = {0};
float powerBuffer[FILTER_SIZE] = {0};
int filterIndex = 0;

// ====== HÀM ======
void controlSystemPower(bool on) {
  digitalWrite(PIN_LED_SYS_1, on);
  digitalWrite(PIN_LED_SYS_2, on);
  digitalWrite(PIN_LED_SYS_3, on);
}

void IRAM_ATTR encoder_isr() {
  encoder_value++;
}

void readInputs() {
  status.brakePressed = (digitalRead(PIN_BRAKE) == LOW);
  status.startStopPressed = (digitalRead(PIN_ENGINE_START_STOP) == LOW);
  bool gearP = (digitalRead(PIN_GEAR_P) == LOW);
  bool gearD = (digitalRead(PIN_GEAR_D) == LOW);
  status.gear = gearP ? GearPosition::P : gearD ? GearPosition::D : GearPosition::N;
}

// ---- RPM ----
void updateRPM() {
  static long last_encoder_value = 0;
  static unsigned long last_time_us = 0;
  static float rpmBuffer[RPM_SAMPLE_COUNT];
  static int rpmIndex = 0;
  static bool filled = false;

  unsigned long now_us = micros();

  if (now_us - last_time_us >= 100000) {
    long current_encoder_value = encoder_value;
    long delta = current_encoder_value - last_encoder_value;
    last_encoder_value = current_encoder_value;

    float dt = (now_us - last_time_us) / 1e6;
    last_time_us = now_us;

    float rpm = (delta / (float)PULSES_PER_REV) * (60.0 / dt);

    rpmBuffer[rpmIndex++] = rpm;
    if (rpmIndex >= RPM_SAMPLE_COUNT) {
      rpmIndex = 0;
      filled = true;
    }

    int count = filled ? RPM_SAMPLE_COUNT : rpmIndex;
    float sum = 0;
    for (int i = 0; i < count; i++) {
      sum += rpmBuffer[i];
    }

    status.rpm = sum / count;

    if (abs(status.rpm) < 1.0) {
      status.rpm = 0;
    }
  }
}

// ---- Dòng điện ----
float readCurrentRaw(float &adcOut) {
  long sum = 0;
  for (int i = 0; i < 200; i++) {
    sum += analogRead(CURRENT_SENSOR_PIN);
  }
  adcOut = sum / 200.0;
  float Vout = adcOut * ADC_SCALE;
  float current = -(Vout - V_OFFSET) / sensitivity;
  return current;
}

void updateCurrent() {
  if (millis() - lastCurrentRead >= 100) {
    status.current = readCurrentRaw(adcAvgCurrent);
    lastCurrentRead = millis();
  }
}

// ---- Điện áp ----
float readVoltageRaw(float &adcOut) {
  long sum = 0;
  for (int i = 0; i < 200; i++) {
    sum += analogRead(VOLTAGE_SENSOR_PIN);
  }
  adcOut = sum / 200.0;
  float Vout = (adcOut / ADC_MAX) * V_REF;
  float Vin = Vout * VOLTAGE_DIVIDER_RATIO;
  return Vin;
}

void updateVoltage() {
  if (millis() - lastVoltageRead >= 100) {
    status.voltage = readVoltageRaw(adcAvgVoltage);
    lastVoltageRead = millis();
  }
}

String checkEngineStartErrors() {
  if (abs(status.rpm) > 0) return "RPM>0";
  if (!status.brakePressed) return "BRAKE";
  if (!(status.gear == GearPosition::P || status.gear == GearPosition::N)) return "GEAR ERR";
  return "";
}

// ====== HIỂN THỊ OLED ======
void updateDisplay() {
  display.clearDisplay();

  if (status.state == SystemState::OFF) {
    display.display();
    return;
  }

  if (status.state == SystemState::OLED_ON && !splashShown) {
    splashShown = true;
    splashStart = millis();
  }

  if (splashShown && millis() - splashStart < 1000) {
    display.setTextSize(2);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(20, 20);
    display.println("HCMUTE");
    display.setCursor(40, 45);
    display.println("CKD");
    display.display();
    return;
  }

  if (errorCode != "" && millis() - errorStartTime < 2000) {
    display.setTextSize(2);
    display.setTextColor(SSD1306_WHITE);
    int16_t x1, y1;
    uint16_t w, h;
    display.getTextBounds(errorCode, 0, 0, &x1, &y1, &w, &h);
    int x = (SCREEN_WIDTH - w) / 2;
    int y = (SCREEN_HEIGHT - h) / 2;
    if ((millis() / 500) % 2 == 0) {
      display.setCursor(x, y);
      display.println(errorCode);
    }
    display.display();
    return;
  }

  // --- TÍNH & LỌC CÔNG SUẤT ---
  float rawPower = status.voltage * status.current;
  currentBuffer[filterIndex] = status.current;
  powerBuffer[filterIndex] = rawPower;
  filterIndex = (filterIndex + 1) % FILTER_SIZE;

  float currentSum = 0;
  float powerSum = 0;
  for (int i = 0; i < FILTER_SIZE; i++) {
    currentSum += currentBuffer[i];
    powerSum += powerBuffer[i];
  }
  float currentAvg = currentSum / FILTER_SIZE;
  float powerAvg = powerSum / FILTER_SIZE;

  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  // Hàng đầu: I & U
  display.setCursor(0, 0);
  display.print("I:");
  display.print(currentAvg, 4);
  display.print("A  U:");
  display.print(status.voltage, 2);
  display.println("V");

  display.setCursor(0, 16);
  display.print("BRK: ");
  display.print(status.brakePressed ? "ON" : "OFF");
  display.print(" GEAR: ");
  switch (status.gear) {
    case GearPosition::P: display.print("P"); break;
    case GearPosition::N: display.print("N"); break;
    case GearPosition::D: display.print("D"); break;
  }

  // RPM + Công suất
  display.setCursor(0, 32);
  display.print("RPM: ");
  display.print(abs(status.rpm), 1);
  display.print("  P: ");
  display.print(powerAvg, 3);
  display.println("W");

  display.setCursor(0, 48);
  display.print("State: ");
  switch (status.state) {
    case SystemState::OFF: display.print("OFF"); break;
    case SystemState::OLED_ON: display.print("OLED"); break;
    case SystemState::POWER_ON: display.print("POWER"); break;
  }

  display.display();
}

// ====== IN RA UART ======
void printStatus() {
  Serial.print("BRAKE: ");
  Serial.print(status.brakePressed ? "NHẤN\t" : "THẢ\t");
  Serial.print("START/STOP: ");
  Serial.print(status.startStopPressed ? "NHẤN\t" : "THẢ\t");

  Serial.print("GEAR: ");
  switch (status.gear) {
    case GearPosition::P: Serial.print("P\t"); break;
    case GearPosition::N: Serial.print("N\t"); break;
    case GearPosition::D: Serial.print("D\t"); break;
  }

  Serial.print("RPM: ");
  Serial.print(abs(status.rpm), 1);
  Serial.print(" | I: ");
  Serial.print(status.current, 4);
  Serial.print(" A | U: ");
  Serial.print(status.voltage, 2);
  Serial.print(" V\tTRẠNG THÁI: ");
  switch (status.state) {
    case SystemState::OFF: Serial.println("TẮT"); break;
    case SystemState::OLED_ON: Serial.println("OLED"); break;
    case SystemState::POWER_ON: Serial.println("POWER"); break;
  }
}

// ====== NÚT START/STOP ======
void handleStartStopButton() {
  bool currentReading = digitalRead(PIN_ENGINE_START_STOP);

  if (currentReading != lastButtonReading) {
    lastDebounceTime = millis();
    lastButtonReading = currentReading;
  }

  if ((millis() - lastDebounceTime) > debounceDelay) {
    if (stableButtonState == HIGH && currentReading == LOW) {
      switch (status.state) {
        case SystemState::OFF:
          status.state = SystemState::OLED_ON;
          splashShown = false;
          Serial.println("[TRẠNG THÁI] OLED bật");
          break;

        case SystemState::OLED_ON:
          status.state = SystemState::POWER_ON;
          Serial.println("[TRẠNG THÁI] Hệ thống điện bật");
          controlSystemPower(true);
          break;

        case SystemState::POWER_ON:
          if (!status.brakePressed) {
            if (abs(status.rpm) < 1.0) {
              Serial.println("⚠️ Không đạp phanh & xe đứng yên => Tắt hệ thống");
              status.state = SystemState::OFF;
              controlSystemPower(false);
              digitalWrite(PIN_ENGINE_RELAY, LOW);
              display.clearDisplay();
              display.display();
            } else {
              Serial.println("🚫 Không đạp phanh nhưng xe đang chạy => Chờ xử lý khẩn cấp");
            }
          } else {
            String err = checkEngineStartErrors();
            if (err == "") {
              Serial.println("==> ✅ Máy khởi động!");
              relayActive = true;
            } else {
              Serial.print("==> ❌ Không thể khởi động: ");
              Serial.println(err);
              errorCode = err;
              errorStartTime = millis();
            }
          }
          break;
      }
    }
    stableButtonState = currentReading;
  }
}

// ====== TẮT KHẨN CẤP ======
void handleEmergencyShutdown() {
  bool held = (digitalRead(PIN_ENGINE_START_STOP) == LOW);
  if (status.state == SystemState::POWER_ON && abs(status.rpm) > 1) {
    if (held) {
      if (pressStartTime == 0) {
        pressStartTime = millis();
        emergencyHandled = false;
      } else if (!emergencyHandled && millis() - pressStartTime > 3000) {
        status.state = SystemState::OFF;
        Serial.println("❗ Tắt khẩn cấp!");
        controlSystemPower(false);
        digitalWrite(PIN_ENGINE_RELAY, LOW);
        emergencyHandled = true;
      }
    } else {
      pressStartTime = 0;
      emergencyHandled = false;
    }
  } else {
    pressStartTime = 0;
    emergencyHandled = false;
  }
}

// ====== RELAY ======
void updateRelay() {
  if (relayActive) {
    if (digitalRead(PIN_ENGINE_START_STOP) == LOW) {
      digitalWrite(PIN_ENGINE_RELAY, HIGH);
    } else {
      digitalWrite(PIN_ENGINE_RELAY, LOW);
      relayActive = false;
      Serial.println("🔄 Relay tắt do nút đã thả");
    }
  }
}

void sendESPNowData() {
  float power = status.voltage * status.current;

  txData.brakePressed     = status.brakePressed;
  txData.startStopPressed = status.startStopPressed;
  txData.gearP            = (status.gear == GearPosition::P);
  txData.gearN            = (status.gear == GearPosition::N);
  txData.gearD            = (status.gear == GearPosition::D);
  txData.rpm              = status.rpm;
  txData.current          = status.current;
  txData.voltage          = status.voltage;
  txData.power            = power;
  txData.relayActive      = relayActive;
  txData.ledSys1          = digitalRead(PIN_LED_SYS_1);
  txData.ledSys2          = digitalRead(PIN_LED_SYS_2);
  txData.ledSys3          = digitalRead(PIN_LED_SYS_3);
  txData.state            = (int)status.state;

  esp_now_send(receiverMac, (uint8_t *) &txData, sizeof(txData));
}

// ====== SETUP ======
void setup() {
  Serial.begin(115200);
  Wire.begin(OLED_SDA, OLED_SCL);
  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay(); display.display();

  pinMode(PIN_BRAKE, INPUT_PULLUP);
  pinMode(PIN_ENGINE_START_STOP, INPUT_PULLUP);
  pinMode(PIN_GEAR_P, INPUT_PULLUP);
  pinMode(PIN_GEAR_D, INPUT_PULLUP);
  pinMode(ENCODER_A, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), encoder_isr, RISING);
  pinMode(PIN_LED_SYS_1, OUTPUT);
  pinMode(PIN_LED_SYS_2, OUTPUT);
  pinMode(PIN_LED_SYS_3, OUTPUT);
  pinMode(PIN_ENGINE_RELAY, OUTPUT);
  pinMode(CURRENT_SENSOR_PIN, INPUT);
  pinMode(VOLTAGE_SENSOR_PIN, INPUT);

  controlSystemPower(false);
  digitalWrite(PIN_ENGINE_RELAY, LOW);

  // ==== KHỞI TẠO ESP-NOW ====
  WiFi.mode(WIFI_STA);
  if (esp_now_init() == ESP_OK) {
    memcpy(peerInfo.peer_addr, receiverMac, 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;
    esp_now_add_peer(&peerInfo);
  } else {
    Serial.println("❌ ESP-NOW Init thất bại!");
  }

  Serial.println("=== HỆ THỐNG BẮT ĐẦU ===");
}

// ====== LOOP ======
void loop() {
  readInputs();
  updateRPM();
  updateCurrent();
  updateVoltage();
  printStatus();
  handleStartStopButton();
  handleEmergencyShutdown();
  updateRelay();
  updateDisplay();
  // ==== Gửi ESP-NOW mỗi 100ms ====
  if (millis() - lastSendESPNow >= sendIntervalESPNow) {
    sendESPNowData();
    lastSendESPNow = millis();
  }
}
