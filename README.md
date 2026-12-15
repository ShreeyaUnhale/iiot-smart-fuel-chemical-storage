# IIoT Smart Fuel & Chemical Storage System

![Domain](https://img.shields.io/badge/Domain-Embedded%20Systems-blue)
![ESP32](https://img.shields.io/badge/Platform-ESP32-red)
![ATmega328P](https://img.shields.io/badge/Platform-ATmega328P-green)
![Language](https://img.shields.io/badge/Language-Embedded%20C%2FC%2B%2B-orange)
![Application](https://img.shields.io/badge/Application-Industrial%20IoT-purple)
![Status](https://img.shields.io/badge/Status-Educational%20Prototype-yellow)

## Project Overview

An embedded industrial monitoring and automated hazard response system developed to address operational safety challenges in industrial fuel, chemical and material storage applications.

The project explores two distinct microcontroller implementations of a common industrial monitoring concept:

- ESP32-based Industrial IoT implementation.
- ATmega328P-based register-level embedded implementation.

Both implementations integrate multiple sensors, embedded decision logic, actuator control and local monitoring to detect abnormal operating conditions and initiate appropriate responses.

## Achievement

Recognized as one of the winning teams in the Industrial IoT domain at SPECTRA 2026, organized at Cummins College of Engineering for Women, Pune.

## Project Implementations

### 1. ESP32 – SPECTRA 2026

Developed by Team Vector during the SPECTRA 2026 Industrial IoT Hackathon.

The implementation focuses on autonomous edge-based monitoring, multi-sensor integration and automated hazard response.

#### Key Features

- Liquid level monitoring
- Gas concentration monitoring
- Tilt and impact detection
- Perimeter intrusion detection
- Main supply and auxiliary battery monitoring
- Servo-based valve control
- Relay-based pump isolation
- Emergency override
- Local LCD, LED and buzzer alerts
- Combined and modular firmware architectures

#### System Architecture

![ESP32 System Architecture](esp32-spectra/hardware/block-diagram.jpeg)

[Explore ESP32 Implementation](esp32-spectra/)

### 2. ATmega328P – Microcontroller Applications Lab ISE

Developed during the Microcontroller Applications Lab ISE Hackathon on 8 October 2026.

The implementation emphasizes low-level embedded programming through direct configuration of ATmega328P hardware registers and peripherals.

#### Key Features

- Register-level Embedded C programming
- Direct GPIO register configuration
- ADC-based analog sensor acquisition
- Hardware timer configuration
- PWM-based servo control
- I2C/TWI communication
- Interrupt-based system timing
- Adaptive sensor monitoring
- Power-on self-test design
- Power management considerations
- Multi-sensor integration

#### System Architecture

![ATmega328P System Architecture](atmega328p-ma-ise/hardware/block-diagram.png)

[Explore ATmega328P Implementation](atmega328p-ma-ise/)

## Implementation Comparison

| Parameter | ESP32 – SPECTRA | ATmega328P – MA ISE |
|---|---|---|
| Microcontroller | ESP32 | ATmega328P |
| Architecture | 32-bit | 8-bit AVR |
| Programming | Embedded C/C++ | Register-level Embedded C |
| Development Environment | Arduino IDE | Arduino IDE / AVR-GCC |
| Primary Focus | Industrial IoT and edge monitoring | Low-level embedded programming |
| GPIO | Arduino/ESP32 APIs | Direct register configuration |
| ADC | ESP32 ADC interface | AVR ADC registers |
| I2C | Library-based communication | Hardware TWI configuration |
| Servo Control | PWM-based control | Hardware Timer1 PWM |
| Firmware Architecture | Combined and modular | Integrated register-level firmware |
| Power Management | Battery monitoring | Adaptive sampling and power analysis |
| Local Monitoring | LCD, LEDs and buzzer | LCD and LED indicators |
| Application | Fuel and chemical storage | Industrial material monitoring |

## System Working

    Sensor Data Acquisition
              |
              v
    Microcontroller Processing
              |
              v
    Hazard Detection and Decision Logic
              |
              v
    Operating State Classification
              |
              v
    Automated Actuator Response
              |
              v
    Local Monitoring and Alerts

## Hardware Components

The two implementations collectively utilize the following components:

| Component | Application |
|---|---|
| ESP32 | Embedded processing |
| Arduino UNO / ATmega328P | Register-level embedded processing |
| HC-SR04 | Distance and liquid level monitoring |
| MQ Gas Sensor | Gas concentration monitoring |
| MPU6050 | Tilt, orientation and impact detection |
| IR Sensor | Object and perimeter detection |
| DHT11 | Temperature and humidity monitoring |
| Voltage Sensors | Power supply monitoring |
| Servo Motor | Automated mechanical actuation |
| Relay Module | Equipment isolation |
| I2C LCD | Local system monitoring |
| LEDs | Operating state indication |
| Buzzer | Audible alerts |
| Kill Switch | Emergency override |

Component configurations differ between the two implementations.

## Hardware Prototype

The following photographs document the ATmega328P implementation developed during the MA ISE Hackathon.

![Hardware Prototype 1](atmega328p-ma-ise/results/prototype-01.jpg)

![Hardware Prototype 2](atmega328p-ma-ise/results/prototype-02.jpg)

![Hardware Prototype 3](atmega328p-ma-ise/results/prototype-03.jpeg)

[View Prototype Results](atmega328p-ma-ise/results/)

## Demonstration Videos

- [Prototype Demonstration 1](atmega328p-ma-ise/demonstrations/demonstration-01.mp4)
- [Prototype Demonstration 2](atmega328p-ma-ise/demonstrations/demonstration-02.mp4)

## Technical Skills Demonstrated

### Embedded Systems

- Embedded C/C++ programming
- ESP32 and ATmega328P microcontrollers
- Register-level programming
- GPIO configuration
- ADC and analog sensor interfacing
- Hardware timers and interrupts
- PWM generation
- I2C/TWI communication
- UART-based debugging
- Embedded decision logic

### Hardware Development

- System architecture and circuit design
- Sensor and actuator interfacing
- Multi-sensor integration
- Hardware-software integration
- Hardware prototyping
- Power consumption analysis
- Hardware testing and debugging

### Engineering Practices

- Modular firmware architecture
- Technical documentation
- System-level problem-solving
- Industrial IoT prototyping
- Collaborative engineering development

These skills describe the overall project implementations. Individual responsibilities are listed separately below.

## Individual Contributions

### Shreeya Unhale

#### SPECTRA 2026 – ESP32

- MPU6050 interfacing for tilt and impact detection.
- IR sensor interfacing for perimeter intrusion detection.
- Voltage sensor interfacing for power supply monitoring.
- Development of sensor data acquisition modules.
- Contribution to multi-sensor system integration.
- Participation in prototype development and demonstration.

[Detailed SPECTRA Contributions](esp32-spectra/documentation/contributions.md)

#### MA Lab ISE – ATmega328P

- System architecture and planning.
- Hardware connections and circuit design.
- GPIO register configuration.
- Power consumption calculations.
- System integration.
- Hardware testing and debugging.
- Project documentation.
- Final prototype demonstration.

[Detailed MA ISE Contributions](atmega328p-ma-ise/documentation/contributions.md)

## Repository Structure

    iiot-smart-fuel-chemical-storage/
    |
    |-- esp32-spectra/
    |   |-- firmware/
    |   |   |-- IIoT_Tank_Monitor_Combined/
    |   |   |-- tank_system/
    |   |-- hardware/
    |   |-- documentation/
    |   |-- README.md
    |
    |-- atmega328p-ma-ise/
    |   |-- firmware/
    |   |   |-- MA_hack/
    |   |-- hardware/
    |   |-- documentation/
    |   |-- results/
    |   |-- demonstrations/
    |   |-- README.md
    |
    |-- README.md

## Project Resources

| Resource | ESP32 | ATmega328P |
|---|---|---|
| Detailed README | [View](esp32-spectra/) | [View](atmega328p-ma-ise/) |
| Firmware | [View](esp32-spectra/firmware/) | [View](atmega328p-ma-ise/firmware/) |
| Hardware Documentation | [View](esp32-spectra/hardware/) | [View](atmega328p-ma-ise/hardware/) |
| Problem Statement | [View](esp32-spectra/documentation/problem-statement.pdf) | [View](atmega328p-ma-ise/documentation/problem-statement.pdf) |
| Project Documentation | [View](esp32-spectra/documentation/) | [View](atmega328p-ma-ise/documentation/) |
| Power Calculations | -- | [View](atmega328p-ma-ise/documentation/power-calculations.docx) |
| Prototype Results | -- | [View](atmega328p-ma-ise/results/) |
| Demonstrations | -- | [View](atmega328p-ma-ise/demonstrations/) |

## Future Scope

- Real-time operating system integration
- Custom PCB development
- Enhanced sensor calibration
- Improved power optimization
- Persistent event logging
- Industrial communication protocols
- Predictive maintenance
- Watchdog-based fault recovery
- Enhanced sensor redundancy
- Comprehensive industrial environment testing

## Project Status and Limitations

This repository documents two educational hardware prototypes and preserves their original firmware, hardware diagrams and supporting project documentation.

The modular ESP32 firmware contains unresolved development-stage integration inconsistencies.

Fresh compilation, electrical verification, power measurements and comprehensive hardware validation of the archived firmware remain pending.

These prototypes are intended for educational and demonstration purposes and are not certified industrial safety systems.

## Acknowledgements

Developed collaboratively during SPECTRA 2026 and the Microcontroller Applications Lab ISE Hackathon at Cummins College of Engineering for Women, Pune.

## Author

**Shreeya Unhale**

Electronics and Telecommunication Engineering

MKSSS's Cummins College of Engineering for Women, Pune

- [GitHub](https://github.com/ShreeyaUnhale)
- [LinkedIn](https://www.linkedin.com/in/shreeya-unhale-81723a331/)
