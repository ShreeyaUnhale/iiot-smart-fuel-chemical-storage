#include "actuators.h"

// ESP32 Arduino core 3.x dropped the old channel-based LEDC API
// (ledcSetup/ledcAttachPin) in favor of a pin-based one (ledcAttach/
// ledcWrite by pin, no explicit channel). This targets core 3.x — if your
// board still uses core 2.x, swap back to ledcSetup+ledcAttachPin+
// ledcWrite(SERVO_CHANNEL, ...).
#define SERVO_FREQ_HZ 50
#define SERVO_RES_BITS 13

volatile bool killSwitchFlag = false;

void IRAM_ATTR onKillSwitch() {
  killSwitchFlag = true; // keep ISRs tiny — no Serial, no delay, just the flag
}

static void servoWriteAngle(int angle) {
  int pulseUs = map(angle, 0, 180, 500, 2500);
  int duty = (pulseUs * 8192L) / 20000; // 13-bit duty cycle at 50Hz
  ledcWrite(PIN_SERVO, duty);
}

static void setLEDs(bool g, bool y, bool r) {
  digitalWrite(PIN_LED_GREEN, g);
  digitalWrite(PIN_LED_YELLOW, y);
  digitalWrite(PIN_LED_RED, r);
}

void actuatorsInit() {
  ledcAttach(PIN_SERVO, SERVO_FREQ_HZ, SERVO_RES_BITS);

  pinMode(PIN_RELAY, OUTPUT);
  digitalWrite(PIN_RELAY, LOW); // verify against your relay module's active-high/low wiring

  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  setLEDs(LOW, LOW, LOW);

  pinMode(PIN_KILL_SWITCH, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_KILL_SWITCH), onKillSwitch, FALLING);

  servoWriteAngle(0); // valve open at boot = NORMAL position
}

bool killSwitchEngaged() {
  return killSwitchFlag; // only a deliberate hard reset should clear this
}

// ---- Non-blocking alarm patterns ----
// One cadence per state so LED + buzzer are distinguishable at a glance,
// all timed off millis() so this never blocks the 150/300ms poll loop.
//   NORMAL     - green solid, silent
//   WARNING    - yellow blink ~1Hz, short chirp every 2s
//   CRITICAL   - red fast flash ~3Hz, buzzer follows the same fast toggle
//   SAFE_MODE  - red slow blink ~1Hz (deliberately distinct from CRITICAL's
//                fast flash so a sensor fault doesn't look like a hazard),
//                brief chirp every 3s
//   LOCKOUT    - red/yellow alternate fast, buzzer solid on
// Kill-switch override (solid red, solid tone) is handled in actuatorsUpdate
// before this ever runs.
static void driveAlarm(SystemState state) {
  unsigned long now = millis();

  static unsigned long lastFastToggle = 0; static bool fastOn = false; // ~150ms period
  static unsigned long lastSlowToggle = 0; static bool slowOn = false; // ~500ms period
  if (now - lastFastToggle >= 150) { lastFastToggle = now; fastOn = !fastOn; }
  if (now - lastSlowToggle >= 500) { lastSlowToggle = now; slowOn = !slowOn; }

  switch (state) {
    case STATE_NORMAL: {
      setLEDs(HIGH, LOW, LOW);
      digitalWrite(PIN_BUZZER, LOW);
      break;
    }
    case STATE_WARNING: {
      setLEDs(LOW, slowOn, LOW);
      static unsigned long chirpStart = 0;
      bool inChirp = (now - chirpStart) < 120;
      if (now - chirpStart >= 2000) chirpStart = now;
      digitalWrite(PIN_BUZZER, inChirp ? HIGH : LOW);
      break;
    }
    case STATE_CRITICAL: {
      setLEDs(LOW, LOW, fastOn);
      digitalWrite(PIN_BUZZER, fastOn ? HIGH : LOW);
      break;
    }
    case STATE_SAFE_MODE: {
      setLEDs(LOW, LOW, slowOn);
      static unsigned long chirpStart = 0;
      bool inChirp = (now - chirpStart) < 240;
      if (now - chirpStart >= 3000) chirpStart = now;
      digitalWrite(PIN_BUZZER, inChirp ? HIGH : LOW);
      break;
    }
    case STATE_LOCKOUT: {
      setLEDs(LOW, fastOn, !fastOn);
      digitalWrite(PIN_BUZZER, HIGH); // continuous tone — full lockout needs a hard reset anyway
      break;
    }
  }
}

void actuatorsUpdate(SystemState state) {
  if (killSwitchEngaged()) {
    servoWriteAngle(180);           // force valve closed
    digitalWrite(PIN_RELAY, HIGH);  // force pump isolated
    setLEDs(LOW, LOW, HIGH);        // solid red = hard emergency stop
    digitalWrite(PIN_BUZZER, HIGH); // continuous alarm
    return;                         // hardware override beats every software state
  }

  switch (state) {
    case STATE_NORMAL:
      servoWriteAngle(0);
      digitalWrite(PIN_RELAY, LOW);
      break;
    case STATE_WARNING:
      servoWriteAngle(180);
      digitalWrite(PIN_RELAY, LOW); // TODO: some WARNING cases should trip the relay too —
                                     // needs a reason enum/bitmask out of logic.cpp (see its
                                     // TODO) before this can branch per-scenario. Flag to Leader.
      break;
    case STATE_CRITICAL:
    case STATE_LOCKOUT:
    case STATE_SAFE_MODE:
      servoWriteAngle(180);
      digitalWrite(PIN_RELAY, HIGH);
      break;
  }

  driveAlarm(state);
}
