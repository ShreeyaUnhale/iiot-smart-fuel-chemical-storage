#ifndef LOGIC_H
#define LOGIC_H

#include "sensors.h"

// STUB — Leader/logic owner should replace thresholds and priority order
// with whatever's actually in the spec. Wired up just enough for
// actuators.cpp and ui.cpp to compile and behave sensibly against real
// sensor data in the meantime.
enum SystemState {
  STATE_NORMAL,
  STATE_WARNING,
  STATE_CRITICAL,
  STATE_SAFE_MODE,
  STATE_LOCKOUT
};

// TODO(Leader): actuators.cpp wants a reason enum/bitmask (see its TODO in
// the WARNING case) so it can branch per-scenario instead of treating every
// WARNING/CRITICAL the same way. Not done here — flagging forward.

void logicInit();
SystemState logicUpdate(const SensorData &d);
const char* stateName(SystemState s); // used by ui.cpp for LCD + Blynk

#endif
