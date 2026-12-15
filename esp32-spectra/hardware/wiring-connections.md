# ESP32 Wiring and Pin Configuration

## 1. Hardware Connections

| Component | Signal | ESP32 GPIO |
|---|---|---|
| HC-SR04 Ultrasonic Sensor | TRIG | GPIO 5 |
| HC-SR04 Ultrasonic Sensor | ECHO | GPIO 18 |
| MQ Gas Sensor | Analog Output | GPIO 34 |
| MPU6050 | SDA | GPIO 21 |
| MPU6050 | SCL | GPIO 22 |
| IR Sensor | Digital Output | GPIO 27 |
| Main Supply Voltage Sensor | Analog Output | GPIO 35 |
| Auxiliary Battery Voltage Sensor | Analog Output | GPIO 32 |
| 16x2 I2C LCD | SDA | GPIO 21 |
| 16x2 I2C LCD | SCL | GPIO 22 |
| Servo Motor | PWM Signal | GPIO 13 |
| Relay Module | Control Input | GPIO 12 |
| Green LED | Digital Output | GPIO 14 |
| Yellow LED | Digital Output | GPIO 26 |
| Red LED | Digital Output | GPIO 25 |
| Buzzer | Control Signal | GPIO 33 |
| Emergency Kill Switch | Digital Input | GPIO 4 |

## 2. Power Supply Connections

| Component | Supply |
|---|---|
| HC-SR04 | 5V |
| MQ Gas Sensor | 5V |
| MPU6050 | 3.3V |
| IR Sensor | Module-dependent |
| I2C LCD | 5V |
| Servo Motor | External regulated 5V |
| Relay Module | External regulated 5V |

All interconnected modules must share a common ground.

The servo motor and relay should use an appropriately rated external power supply to avoid overloading the ESP32 onboard regulator.

## 3. Communication Interfaces

### I2C

The MPU6050 and LCD share the same I2C bus:

- SDA: GPIO 21
- SCL: GPIO 22

### ADC

- GPIO 34: Gas concentration monitoring
- GPIO 35: Main supply voltage monitoring
- GPIO 32: Auxiliary battery voltage monitoring

### PWM

- GPIO 13: Servo-based valve actuation

### Digital GPIO

Digital GPIO pins are used for ultrasonic triggering and echo measurement, perimeter detection, relay control, LED indicators, buzzer control and emergency switch input.

## 4. Emergency Kill Switch

The emergency switch is connected between GPIO 4 and GND.

The firmware uses the internal pull-up resistor.

- Released: HIGH
- Pressed: LOW

This provides a firmware-controlled emergency override.

## 5. Voltage Sensing

Separate resistor-divider circuits are used for main supply and auxiliary battery voltage measurement.

Voltage divider equation:

Vout = Vin x R2 / (R1 + R2)

The resistor values must be selected according to the maximum monitored voltage and ESP32 ADC input limits.

The firmware voltage-divider constants must match the actual resistor-divider ratios.

## 6. Electrical Design Considerations

- ESP32 GPIO operates at 3.3V logic levels.
- Use appropriate level conversion for the HC-SR04 ECHO signal.
- Ensure MQ sensor analog output remains within ESP32 ADC input limits.
- Verify IR sensor and relay module logic-level compatibility.
- Use suitable I2C level shifting if the LCD backpack has 5V pull-ups.
- GPIO 34 and GPIO 35 are input-only pins.
- GPIO 32 supports both input and output and is used here for ADC measurement.
- Use approximately 220-ohm series resistors with the LEDs.
- Verify buzzer current requirements and use a suitable driver circuit when necessary.
- GPIO 12 and GPIO 5 are ESP32 strapping pins; connected circuitry must not interfere with startup.

## 7. Validation Note

This document records the original project pin assignments with additional electrical design precautions.

The system is an educational prototype and is not a certified industrial safety system. Electrical compatibility and hardware operation must be verified before deployment.
