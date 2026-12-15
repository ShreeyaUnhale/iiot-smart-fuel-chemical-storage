#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ---------------- PIN MAP (edit to match your wiring) ----------------
#define PIN_TRIG        5     // Ultrasonic trigger
#define PIN_ECHO        18    // Ultrasonic echo
#define PIN_GAS_A0      34    // MQ gas sensor analog out  (ADC1 pin only)
#define PIN_VOLT_A0     35    // Supply voltage sense (through divider) (ADC1 pin only)
#define PIN_BATT_A0     32    // Aux battery voltage sense (through divider)
#define PIN_IR          27    // IR object/perimeter sensor digital out
// MPU6050 uses I2C: SDA=21, SCL=22 (set in initSensors)

// ---------------- CALIBRATION CONSTANTS ----------------
// Ultrasonic distance-to-percent mapping. MEASURE these on your actual tank.
#define TANK_EMPTY_DIST_CM   20.0
#define TANK_FULL_DIST_CM    2.0

// Voltage divider ratios -> (R1+R2)/R2. Recalculate for your resistor values.
#define VOLT_DIVIDER_RATIO   5.0
#define BATT_DIVIDER_RATIO   2.0
#define ADC_VREF              3.3
#define ADC_RES               4095.0

struct SensorData {
  float liquidLevelPercent;   // %
  float gasLevel;             // raw ADC units (0-4095)
  float gasRate;               // units/sec, computed by caller
  float tiltAngle;             // degrees
  float angularRate;           // deg/s
  bool  impactDetected;
  float voltage;               // V, main supply
  bool  irObjectDetected;
  float batteryVoltage;        // V, aux battery
  bool  sensorFault;
  unsigned long timestamp;
};

extern Adafruit_MPU6050 mpu;

void  sensorsInit();
float readLiquidLevel();      // returns -1 on ultrasonic timeout (fault)
float readGasRaw();
bool  readIR();
float readVoltage();
float readBatteryVoltage();
void  readGyro(float &tiltAngle, float &angularRate, bool &impact);

#endif
