#ifndef ACTUATORS_H
#define ACTUATORS_H

#include "logic.h"

// ---- Pin map ----
#define PIN_SERVO       13
#define PIN_RELAY       14
#define PIN_KILL_SWITCH 19  // button to GND, internal pullup + hardware interrupt
#define PIN_BUZZER      23

// LEDs owned by Member 4 per COMMON_VARIABLES.docx. Pin numbers match what
// ui.cpp was already driving (25/26/27) — if you take ownership of these,
// pull the matching pinMode/digitalWrite/#define block OUT of ui.cpp so two
// files aren't fighting over the same GPIOs. See patch notes.
#define PIN_LED_GREEN   25
#define PIN_LED_YELLOW  26
#define PIN_LED_RED     4

void actuatorsInit();
void actuatorsUpdate(SystemState state);
bool killSwitchEngaged();

#endif
