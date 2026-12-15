#ifndef UI_H
#define UI_H

#include "sensors.h"
#include "logic.h"

// ---- Blynk credentials ----
// Template ID/Name: Blynk.Console -> your template -> Info.
// Auth token: Blynk.Console -> your device -> Device Info tab.
// Fill these in locally — don't commit real values to a shared/public repo.
#define BLYNK_TEMPLATE_ID   "YOUR_TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "Tank Monitor"
#define BLYNK_AUTH_TOKEN    "YOUR_AUTH_TOKEN"

#define WIFI_SSID     "YOUR_WIFI_SSID"
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"

// ---- Blynk virtual pin map (wire these to widgets in Blynk.Console) ----
#define VPIN_LEVEL      V0  // gauge, 0-100 %
#define VPIN_GAS        V1  // gauge, raw ADC
#define VPIN_BATTERY    V2  // gauge/value, volts
#define VPIN_TILT       V3  // gauge/value, degrees
#define VPIN_STATE      V4  // labeled value, NORMAL/WARNING/CRITICAL/SAFE_MODE/LOCKOUT
#define VPIN_KILLSWITCH V5  // LED widget, 0/1

// LCD ownership note: this module drives the 16x2 status display only.
// The tri-color alarm LEDs (PIN_LED_GREEN/YELLOW/RED) live in actuators.cpp
// per COMMON_VARIABLES.docx — don't redefine those pins here.

void uiInit();
// Call every loop tick; internally throttles both the LCD redraw and the
// Blynk push so it never blocks the fast sensor/actuator poll.
void uiUpdate(const SensorData &d, SystemState state);

#endif
