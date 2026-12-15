#include "sensors.h"

Adafruit_MPU6050 mpu;

void sensorsInit() {
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_IR, INPUT);
  analogReadResolution(12);

  Wire.begin(21, 22); // SDA, SCL
  if (!mpu.begin()) {
    Serial.println("WARNING: MPU6050 not found - check wiring/address");
  } else {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }
}

float readLiquidLevel() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  long duration = pulseIn(PIN_ECHO, HIGH, 25000UL); // 25ms timeout
  if (duration == 0) return -1; // treated as sensor fault upstream

  float distanceCm = duration * 0.0343f / 2.0f;
  float pct = (TANK_EMPTY_DIST_CM - distanceCm) /
              (TANK_EMPTY_DIST_CM - TANK_FULL_DIST_CM) * 100.0f;
  return constrain(pct, 0.0f, 100.0f);
}

float readGasRaw() {
  return analogRead(PIN_GAS_A0); // 0-4095; recalibrate baseline at boot
}

bool readIR() {
  return digitalRead(PIN_IR) == LOW; // most IR modules pull LOW when object detected - verify on your module
}

float readVoltage() {
  int raw = analogRead(PIN_VOLT_A0);
  float vAtPin = (raw / ADC_RES) * ADC_VREF;
  return vAtPin * VOLT_DIVIDER_RATIO;
}

float readBatteryVoltage() {
  int raw = analogRead(PIN_BATT_A0);
  float vAtPin = (raw / ADC_RES) * ADC_VREF;
  return vAtPin * BATT_DIVIDER_RATIO;
}

void readGyro(float &tiltAngle, float &angularRate, bool &impact) {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  float ax = a.acceleration.x;
  float ay = a.acceleration.y;
  float az = a.acceleration.z;
  tiltAngle = atan2(sqrt(ax * ax + ay * ay), az) * 180.0f / PI;

  angularRate = sqrt(g.gyro.x * g.gyro.x + g.gyro.y * g.gyro.y + g.gyro.z * g.gyro.z) * 180.0f / PI;

  float accelMag = sqrt(ax * ax + ay * ay + az * az);
  impact = (accelMag > 20.0f); // ~2g spike; tune on the bench with a real tap test
}
