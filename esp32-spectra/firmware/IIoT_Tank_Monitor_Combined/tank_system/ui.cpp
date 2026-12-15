#include "ui.h"
#include "actuators.h" // killSwitchEngaged()

#include <Wire.h>
#include <LiquidCrystal_I2C.h>   // Library Manager: "LiquidCrystal I2C" (Frank de Brabander)
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>    // Library Manager: "Blynk"

// Common backpack address — if the LCD prints garbage/nothing, scan the I2C
// bus (0x27 and 0x3F are the two usual suspects) and fix this.
#define LCD_ADDR 0x27
#define LCD_COLS 16
#define LCD_ROWS 2

static LiquidCrystal_I2C lcd(LCD_ADDR, LCD_COLS, LCD_ROWS);

static unsigned long lastLcdDraw = 0;
static const unsigned long LCD_DRAW_INTERVAL_MS = 500;   // avoid flicker/I2C traffic every 150ms tick

static unsigned long lastBlynkPush = 0;
static const unsigned long BLYNK_PUSH_INTERVAL_MS = 1000;

void uiInit() {
  // Shares the bus with the MPU6050 in sensors.cpp (Wire.begin already
  // called there with PIN_SDA/PIN_SCL) — don't call Wire.begin() again here.
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("Tank System");
  lcd.setCursor(0, 1);
  lcd.print("Booting...");

  WiFi.mode(WIFI_STA);
  Blynk.config(BLYNK_AUTH_TOKEN);
  Blynk.connect(5000); // 5s timeout so a dead WiFi/router doesn't hang boot
}

static void drawLCD(const SensorData &d, SystemState state) {
  char line0[LCD_COLS + 1];
  snprintf(line0, sizeof(line0), "L:%3.0f%% B:%4.1fV", d.liquidLevelPercent, d.batteryVoltage);
  lcd.setCursor(0, 0);
  lcd.print(line0);

  char line1[LCD_COLS + 1];
  // 0xDF is the degree symbol on the HD44780's built-in character set.
  snprintf(line1, sizeof(line1), "%-9s%5.1f\xDF", stateName(state), d.tiltAngle);
  lcd.setCursor(0, 1);
  lcd.print(line1);
}

static void pushBlynk(const SensorData &d, SystemState state) {
  if (!Blynk.connected()) return; // don't waste the poll cycle retrying a dead link

  Blynk.virtualWrite(VPIN_LEVEL, d.liquidLevelPercent);
  Blynk.virtualWrite(VPIN_GAS, d.gasLevel);
  Blynk.virtualWrite(VPIN_BATTERY, d.batteryVoltage);
  Blynk.virtualWrite(VPIN_TILT, d.tiltAngle);
  Blynk.virtualWrite(VPIN_STATE, stateName(state));
  Blynk.virtualWrite(VPIN_KILLSWITCH, killSwitchEngaged() ? 1 : 0);
}

void uiUpdate(const SensorData &d, SystemState state) {
  Blynk.run(); // handles heartbeat/incoming events — must run every tick regardless of push interval

  unsigned long now = millis();

  if (now - lastLcdDraw >= LCD_DRAW_INTERVAL_MS) {
    lastLcdDraw = now;
    drawLCD(d, state);
  }

  if (now - lastBlynkPush >= BLYNK_PUSH_INTERVAL_MS) {
    lastBlynkPush = now;
    pushBlynk(d, state);
  }
}
