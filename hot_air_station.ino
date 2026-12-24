#include <Arduino.h>
#include <SPI.h>
#include <max6675.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

// ==========================================
// 1. PIN DEFINITIONS (From Your Schematic)
// ==========================================
#define PIN_HEATER_PWM   4   // GPIO4 -> R1 -> MOC3041
#define PIN_FAN_PWM      5   // GPIO5 -> R4 -> IRLZ44N
#define PIN_REED_SW      6   // GPIO6 -> SW3 (LOW = In Stand / Sleep)

#define PIN_ENC_TEMP_CLK 15  // GPIO15 -> SW1 A
#define PIN_ENC_TEMP_DT  16  // GPIO16 -> SW1 B
#define PIN_ENC_TEMP_SW  17  // GPIO17 -> SW1 S1

#define PIN_ENC_FAN_CLK  1   // GPIO1  -> SW2 A
#define PIN_ENC_FAN_DT   2   // GPIO2  -> SW2 B
#define PIN_ENC_FAN_SW   7   // GPIO7  -> SW2 S1

#define PIN_DISP_CS      9   // GPIO9
#define PIN_DISP_DC      8   // GPIO8
#define PIN_DISP_RST     18  // GPIO18

#define PIN_TC_CS        10  // GPIO10 -> MAX6675 CS
#define PIN_SPI_SCK      12  // GPIO12 -> Shared SCK
#define PIN_SPI_MISO     13  // GPIO13 -> Shared MISO
#define PIN_SPI_MOSI     11  // GPIO11 -> Display MOSI

// ==========================================
// 2. CONFIGURATION & LIMITS
// ==========================================
const int TEMP_MIN       = 100;   // °C
const int TEMP_MAX       = 480;   // °C
const int TEMP_SLEEP_CUT = 50;    // Fan turns off below 50°C in stand
const int TEMP_OVERTEMP  = 520;   // Emergency cutoff

const int FAN_MIN_PCT    = 20;    // Minimum active fan speed (%)
const int FAN_MAX_PCT    = 100;

// Slow PWM window for MOC3041 Zero-Cross TRIAC (ms)
const unsigned long HEATER_WINDOW_MS = 1000;

// PID Gains
float Kp = 4.0f;
float Ki = 0.25f;
float Kd = 1.5f;

// ==========================================
// 3. OBJECTS & STATE
// ==========================================
MAX6675 thermocouple(PIN_SPI_SCK, PIN_TC_CS, PIN_SPI_MISO);
Adafruit_ST7735 tft = Adafruit_ST7735(&SPI, PIN_DISP_CS, PIN_DISP_DC, PIN_DISP_RST);

volatile int setTemp = 320;
volatile int setFanPct = 60;
volatile bool heaterEnabled = true;

float currentTemp = 0.0f;
bool inStand = false;
bool fault = false;

float pidIntegral = 0.0f;
float lastError = 0.0f;
float heaterDuty = 0.0f; // 0.0 to 100.0 %

unsigned long lastTempRead = 0;
unsigned long lastUiDraw = 0;
unsigned long windowStartTime = 0;

// Encoder tracking
int lastTempClk = HIGH;
int lastFanClk  = HIGH;
unsigned long lastBtnTemp = 0;
unsigned long lastBtnFan  = 0;

// ==========================================
// 4. HELPER FUNCTIONS
// ==========================================
void setFanSpeed(int percent) {
  percent = constrain(percent, 0, 100);
  int duty = map(percent, 0, 100, 0, 255);
  ledcWrite(PIN_FAN_PWM, duty);
}

void readEncoders() {
  // Temperature Encoder (SW1)
  int tempClk = digitalRead(PIN_ENC_TEMP_CLK);
  if (tempClk != lastTempClk && tempClk == LOW) {
    if (digitalRead(PIN_ENC_TEMP_DT) != tempClk) {
      setTemp += 5;
    } else {
      setTemp -= 5;
    }
    setTemp = constrain(setTemp, TEMP_MIN, TEMP_MAX);
  }
  lastTempClk = tempClk;

  // Fan Encoder (SW2)
  int fanClk = digitalRead(PIN_ENC_FAN_CLK);
  if (fanClk != lastFanClk && fanClk == LOW) {
    if (digitalRead(PIN_ENC_FAN_DT) != fanClk) {
      setFanPct += 5;
    } else {
      setFanPct -= 5;
    }
    setFanPct = constrain(setFanPct, FAN_MIN_PCT, FAN_MAX_PCT);
  }
  lastFanClk = fanClk;

  // Temp Push Button (Toggle Heater ON/OFF)
  if (digitalRead(PIN_ENC_TEMP_SW) == LOW && (millis() - lastBtnTemp > 250)) {
    heaterEnabled = !heaterEnabled;
    lastBtnTemp = millis();
  }

  // Fan Push Button (Quick jump to 100% cooldown or 60%)
  if (digitalRead(PIN_ENC_FAN_SW) == LOW && (millis() - lastBtnFan > 250)) {
    setFanPct = (setFanPct < 100) ? 100 : 60;
    lastBtnFan = millis();
  }
}

void updatePID(float dt) {
  float error = (float)setTemp - currentTemp;

  // Integral with anti-windup
  if (abs(error) < 40.0f) {
    pidIntegral += error * dt;
    pidIntegral = constrain(pidIntegral, -100.0f, 100.0f);
  } else {
    pidIntegral = 0.0f;
  }

  float derivative = (error - lastError) / dt;
  lastError = error;

  float output = (Kp * error) + (Ki * pidIntegral) + (Kd * derivative);
  heaterDuty = constrain(output, 0.0f, 100.0f);
}

void drawUI() {
  tft.fillRect(0, 0, 160, 128, ST77XX_BLACK);

  // Header
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(8, 6);
  tft.print("SMD HOT AIR STATION");

  // Status badge
  tft.setCursor(8, 22);
  if (fault) {
    tft.setTextColor(ST77XX_RED);
    tft.print("STATUS: FAULT / CUTOFF");
  } else if (inStand) {
    tft.setTextColor(ST77XX_YELLOW);
    tft.print("STATUS: SLEEP / COOL");
  } else if (!heaterEnabled) {
    tft.setTextColor(ST77XX_ORANGE);
    tft.print("STATUS: PAUSED");
  } else {
    tft.setTextColor(ST77XX_GREEN);
    tft.print("STATUS: HEATING");
  }

  // Current Temperature
  tft.setTextSize(3);
  tft.setTextColor(fault ? ST77XX_RED : ST77XX_WHITE);
  tft.setCursor(8, 42);
  if (isnan(currentTemp)) {
    tft.print("ERR");
  } else {
    tft.printf("%3d C", (int)currentTemp);
  }

  // Set Temperature
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_YELLOW);
  tft.setCursor(8, 78);
  tft.printf("SET TEMP: %d C", setTemp);

  // Fan Speed
  tft.setTextColor(ST77XX_GREEN);
  tft.setCursor(8, 94);
  tft.printf("FAN SPD : %d %%", inStand && currentTemp > TEMP_SLEEP_CUT ? 100 : (inStand ? 0 : setFanPct));

  // Heater Power Bar
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(8, 110);
  tft.printf("PWR: %3d%%", (int)heaterDuty);
  tft.drawRect(68, 108, 82, 10, ST77XX_WHITE);
  int barW = map((int)heaterDuty, 0, 100, 0, 80);
  tft.fillRect(69, 109, barW, 8, (heaterDuty > 0) ? ST77XX_RED : ST77XX_BLACK);
}

// ==========================================
// 5. SETUP & MAIN LOOP
// ==========================================
void setup() {
  Serial.begin(115200);

  // Safety first: ensure heater is OFF immediately at boot
  pinMode(PIN_HEATER_PWM, OUTPUT);
  digitalWrite(PIN_HEATER_PWM, LOW);

  // Inputs with internal pull-ups (switches pull to GND)
  pinMode(PIN_REED_SW, INPUT_PULLUP);
  pinMode(PIN_ENC_TEMP_CLK, INPUT_PULLUP);
  pinMode(PIN_ENC_TEMP_DT,  INPUT_PULLUP);
  pinMode(PIN_ENC_TEMP_SW,  INPUT_PULLUP);
  pinMode(PIN_ENC_FAN_CLK,  INPUT_PULLUP);
  pinMode(PIN_ENC_FAN_DT,   INPUT_PULLUP);
  pinMode(PIN_ENC_FAN_SW,   INPUT_PULLUP);

  // Fan PWM setup (ESP32 Core 3.x API)
  ledcAttach(PIN_FAN_PWM, 25000, 8);
  setFanSpeed(0);

  // Shared SPI Bus (Display + MAX6675)
  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI);

  // Display Init
  tft.initR(INITR_BLACKTAB);
  tft.setRotation(1);
  tft.fillScreen(ST77XX_BLACK);

  windowStartTime = millis();
  lastTempRead = millis();
}

void loop() {
  readEncoders();
  inStand = (digitalRead(PIN_REED_SW) == LOW);

  // 1. Read MAX6675 every 250 ms
  if (millis() - lastTempRead >= 250) {
    float dt = (millis() - lastTempRead) / 1000.0f;
    lastTempRead = millis();

    currentTemp = thermocouple.readCelsius();

    // Fault detection: disconnected thermocouple or over-temp
    if (isnan(currentTemp) || currentTemp > TEMP_OVERTEMP) {
      fault = true;
    } else {
      fault = false;
    }

    if (fault) {
      heaterDuty = 0.0f;
      setFanSpeed(100);
    } else if (inStand) {
      heaterDuty = 0.0f;
      if (currentTemp > TEMP_SLEEP_CUT) {
        setFanSpeed(100);
      } else {
        setFanSpeed(0);
      }
    } else if (!heaterEnabled) {
      heaterDuty = 0.0f;
      setFanSpeed(setFanPct);
    } else {
      updatePID(dt);
      setFanSpeed(setFanPct);
    }
  }

  // 2. Drive MOC3041 Zero-Cross TRIAC using 1-second time-proportioning window
  unsigned long now = millis();
  if (now - windowStartTime >= HEATER_WINDOW_MS) {
    windowStartTime += HEATER_WINDOW_MS;
  }
  unsigned long onTime = (unsigned long)((heaterDuty / 100.0f) * HEATER_WINDOW_MS);
  if (!fault && !inStand && heaterEnabled && (now - windowStartTime < onTime)) {
    digitalWrite(PIN_HEATER_PWM, HIGH);
  } else {
    digitalWrite(PIN_HEATER_PWM, LOW);
  }

  // 3. Refresh TFT Display every 250 ms
  if (millis() - lastUiDraw >= 250) {
    lastUiDraw = millis();
    drawUI();
  }
}