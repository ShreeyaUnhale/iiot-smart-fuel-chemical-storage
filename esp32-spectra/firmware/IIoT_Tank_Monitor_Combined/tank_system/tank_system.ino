// Libraries needed (Library Manager):
//   "Adafruit MPU6050" + "Adafruit Unified Sensor" (used by sensors.cpp)
//   "LiquidCrystal I2C" by Frank de Brabander
//   "Blynk" by Volodymyr Shymanskyy
// Board: ESP32 (uses Wire, ledc, attachInterrupt — see actuators.cpp / sensors.cpp)

#include "sensors.h"
#include "logic.h"
#include "actuators.h"
#include "ui.h"

// Fast poll cadence for sensors/logic/actuators. ui.cpp throttles its own
// LCD/Blynk writes internally (see LCD_DRAW_INTERVAL_MS / BLYNK_PUSH_INTERVAL_MS
// in ui.cpp), so it's safe to call uiUpdate() every tick here.
static const unsigned long POLL_INTERVAL_MS = 150;
static unsigned long lastPoll = 0;

// sensors.cpp exposes individual read*() calls rather than one aggregator
// (unlike the earlier sensors.h), so this assembles the struct each poll.
static float lastGasLevel = 0.0f;
static unsigned long lastGasReadMs = 0;

static SensorData readAllSensors() {
  SensorData d = {};

  d.liquidLevelPercent = readLiquidLevel();   // -1 on ultrasonic timeout (fault)
  d.gasLevel = readGasRaw();
  d.irObjectDetected = readIR();
  d.voltage = readVoltage();
  d.batteryVoltage = readBatteryVoltage();
  readGyro(d.tiltAngle, d.angularRate, d.impactDetected);

  unsigned long now = millis();
  float dtSec = (lastGasReadMs == 0) ? 0.0f : (now - lastGasReadMs) / 1000.0f;
  d.gasRate = (dtSec > 0.0f) ? (d.gasLevel - lastGasLevel) / dtSec : 0.0f;
  lastGasLevel = d.gasLevel;
  lastGasReadMs = now;

  // sensors.cpp's own comment on readLiquidLevel(): "-1 ... treated as
  // sensor fault upstream" — this is that upstream. Extend this if other
  // sensors gain their own fault signal later.
  d.sensorFault = (d.liquidLevelPercent < 0.0f);
  if (d.sensorFault) d.liquidLevelPercent = 0.0f; // clamp so UI doesn't show -1%

  d.timestamp = now;
  return d;
}

void setup() {
  Serial.begin(115200);

  sensorsInit();
  actuatorsInit();
  logicInit();
  uiInit();
}

void loop() {
  unsigned long now = millis();
  if (now - lastPoll < POLL_INTERVAL_MS) return;
  lastPoll = now;

  SensorData data = readAllSensors();
  SystemState state = logicUpdate(data);

  actuatorsUpdate(state); // hardware kill-switch override handled inside
  uiUpdate(data, state);  // LCD every tick, Blynk push throttled internally

  if (killSwitchEngaged()) {
    Serial.println("KILL SWITCH ENGAGED - hard reset required to clear.");
  }
}
