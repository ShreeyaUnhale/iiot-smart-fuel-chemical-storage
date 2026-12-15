#include "logic.h"

// ---- Tunable thresholds (stub values — confirm against spec) ----
// Previously lived as extern floats in sensors.h/.cpp (TILT_CRITICAL_THRESHOLD,
// BATTERY_LOW_THRESHOLD); the rewritten sensors module dropped those, so they
// now live here since this is the module that actually applies them.
static const float TILT_CRITICAL_DEG = 25.0f;
static const float BATTERY_LOW_V = 3.3f;
static const unsigned long CRITICAL_LOCKOUT_MS = 10000; // sustained CRITICAL before latching LOCKOUT

static unsigned long criticalSince = 0;
static bool inCritical = false;
static bool lockoutLatched = false;

void logicInit() {
  criticalSince = 0;
  inCritical = false;
  lockoutLatched = false;
}

SystemState logicUpdate(const SensorData &d) {
  // LOCKOUT is latched, same philosophy as the kill switch in actuators.cpp:
  // only a deliberate hard reset (power cycle / logicInit()) clears it.
  if (lockoutLatched) return STATE_LOCKOUT;

  // A sensor fault means we can no longer trust the hazard checks below, so
  // it outranks everything else and drops us into SAFE_MODE (not CRITICAL —
  // see the driveAlarm() comment in actuators.cpp on why those are kept
  // visually distinct: a broken sensor isn't the same as a confirmed hazard).
  if (d.sensorFault) {
    inCritical = false;
    return STATE_SAFE_MODE;
  }

  bool hazard = (d.tiltAngle > TILT_CRITICAL_DEG) || d.impactDetected;

  if (hazard) {
    unsigned long now = millis();
    if (!inCritical) {
      inCritical = true;
      criticalSince = now;
    } else if (now - criticalSince >= CRITICAL_LOCKOUT_MS) {
      lockoutLatched = true;
      return STATE_LOCKOUT;
    }
    return STATE_CRITICAL;
  }
  inCritical = false;

  if (d.batteryVoltage < BATTERY_LOW_V || d.irObjectDetected) {
    return STATE_WARNING;
  }

  return STATE_NORMAL;
}

const char* stateName(SystemState s) {
  switch (s) {
    case STATE_NORMAL:    return "NORMAL";
    case STATE_WARNING:   return "WARNING";
    case STATE_CRITICAL:  return "CRITICAL";
    case STATE_SAFE_MODE: return "SAFE_MODE";
    case STATE_LOCKOUT:   return "LOCKOUT";
  }
  return "UNKNOWN";
}
