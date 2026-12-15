# Industrial Supply Line – Adaptive Material Monitoring System

![Platform](https://img.shields.io/badge/Platform-Arduino%20UNO-blue)
![Microcontroller](https://img.shields.io/badge/Microcontroller-ATmega328P-green)
![Language](https://img.shields.io/badge/Language-Embedded%20C-orange)
![Architecture](https://img.shields.io/badge/Architecture-8--bit%20AVR-purple)
![Programming](https://img.shields.io/badge/Programming-Register%20Level-red)

## 1. Project Overview

An industrial monitoring and automated hazard response system developed during the Microcontroller Applications Lab ISE Hackathon at Cummins College of Engineering for Women, Pune, on 8 October 2026.

The project uses an ATmega328P microcontroller to integrate multiple sensors, monitor operating conditions, identify abnormalities and initiate appropriate actuator responses.

Unlike conventional Arduino library-based implementations, this project emphasizes direct register-level peripheral configuration and low-level embedded programming.

## 2. Project Objectives

- Develop an autonomous industrial monitoring prototype.
- Interface multiple sensors using the ATmega328P.
- Implement register-level peripheral configuration.
- Detect abnormal environmental and operating conditions.
- Implement automated hazard response mechanisms.
- Explore adaptive sampling and power management.
- Integrate hardware and firmware into a functional prototype.

[Original Hackathon Problem Statement](documentation/problem-statement.pdf)

## 3. System Architecture

![System Block Diagram](hardware/block-diagram.png)

The system consists of five major functional layers:

1. Sensor data acquisition
2. Microcontroller peripheral interfacing
3. Data processing and decision logic
4. Actuator control
5. Local monitoring and status indication

## 4. Hardware Components

| Component | Function |
|---|---|
| Arduino UNO | Development platform |
| ATmega328P | Central processing and control |
| HC-SR04 | Distance and material level monitoring |
| MQ6 Gas Sensor | Gas concentration monitoring |
| MPU6050 | Orientation and motion monitoring |
| DHT11 | Temperature and humidity monitoring |
| IR Sensor | Object and perimeter detection |
| Voltage Sensor | Supply voltage monitoring |
| Servo Motor | Automated mechanical actuation |
| 16x2 I2C LCD | System information display |
| Green LED | Normal status indication |
| Yellow LED | Warning status indication |
| Red LED | Critical status indication |
| Buzzer | Audible alert provision |
| Kill Switch | Emergency override provision |

## 5. Key Features

- Register-level embedded programming
- Multi-sensor data acquisition
- Temperature and humidity monitoring
- Gas concentration monitoring
- Ultrasonic distance measurement
- Tilt and motion detection
- Supply voltage monitoring
- Object and perimeter detection
- Automated servo control
- Local LCD status monitoring
- Normal, warning and critical operating states
- Adaptive monitoring
- Power-on self-test design
- Power management considerations
- Sensor fault handling provisions

## 6. Register-Level Programming

The firmware emphasizes direct manipulation of ATmega328P hardware registers instead of relying on conventional Arduino peripheral libraries.

### GPIO Configuration

- DDRx: Data direction configuration
- PORTx: Digital output and internal pull-up configuration
- PINx: Digital input reading

### Analog-to-Digital Converter

The internal ADC is used for analog sensor measurements, including gas concentration and supply voltage monitoring.

Relevant registers include:

- ADMUX
- ADCSRA
- ADCL
- ADCH

### Hardware Timers

| Timer | Application |
|---|---|
| Timer0 | System timing and periodic scheduling |
| Timer1 | PWM generation for servo control |
| Timer2 | Ultrasonic echo timing |

### Two-Wire Interface (TWI)

The ATmega328P hardware TWI peripheral is used for communication with the MPU6050 and I2C LCD.

### Interrupts

Interrupt-based timing supports periodic system operations and embedded task scheduling.

## 7. Pin Configuration

| Component | Signal | Arduino Pin | AVR Pin |
|---|---|---|---|
| DHT11 | Data | D2 | PD2 |
| HC-SR04 | TRIG | D3 | PD3 |
| HC-SR04 | ECHO | D4 | PD4 |
| Green LED | Output | D5 | PD5 |
| Yellow LED | Output | D6 | PD6 |
| Red LED | Output | D7 | PD7 |
| IR Sensor | Digital Output | D8 | PB0 |
| Servo Motor | PWM | D9 | PB1 |
| Buzzer | Output | D10 | PB2 |
| Kill Switch | Input | D12 | PB4 |
| MQ6 Gas Sensor | Analog Output | A0 | PC0 |
| Voltage Sensor | Analog Output | A1 | PC1 |
| MPU6050 and LCD | SDA | A4 | PC4 |
| MPU6050 and LCD | SCL | A5 | PC5 |

The buzzer and kill switch are provisions defined in the firmware and are not shown in the original handwritten interfacing diagrams.

### Hardware Documentation

- [Pin Connections](hardware/pin-connections.pdf)
- [Interfacing Diagram](hardware/interfacing-diagram.pdf)
- [System Block Diagram](hardware/block-diagram.png)

## 8. System Working

1. The microcontroller initializes hardware peripherals.
2. The firmware performs initialization and sensor availability checks.
3. Sensors acquire environmental and operational parameters.
4. Sensor readings are processed and evaluated against configured conditions.
5. Decision logic determines the appropriate system state.
6. LEDs, LCD and actuators respond according to the operating condition.
7. The monitoring cycle repeats using the configured timing and sampling logic.

## 9. System Operating States

| State | Description |
|---|---|
| NORMAL | Monitoring under acceptable operating conditions |
| WARNING | Detection of potentially abnormal conditions |
| CRITICAL | Detection of hazardous conditions requiring corrective action |

The firmware also includes provisions for abnormal sensor readings and fault-handling conditions.

## 10. Power Management

Power consumption was considered during system development.

The project explores:

- Adaptive sensor sampling
- Peripheral-level control
- Idle-mode operation
- Efficient hardware timer utilization
- Component-level power estimation

[View Original Power Consumption Calculations](documentation/power-calculations.docx)

The calculations are original project estimates and have not been independently verified through fresh measurements.

## 11. Firmware

The original integrated firmware is preserved in the repository.

[View ATmega328P Source Code](firmware/MA_hack/MA_hack.ino)

### Development Environment

- Arduino IDE
- AVR-GCC toolchain
- ATmega328P
- Register-level Embedded C
- AVR hardware peripherals

## 12. Hardware Prototype

### Prototype Photograph 1

![Prototype 1](results/prototype-01.jpg)

### Prototype Photograph 2

![Prototype 2](results/prototype-02.jpg)

### Prototype Photograph 3

![Prototype 3](results/prototype-03.jpeg)

## 13. Experimental Outputs

The following images document the original prototype testing and demonstration.

![Output 1](results/output-01.png)

![Output 2](results/output-02.png)

![Output 3](results/output-03.png)

[View All Prototype Results](results/)

## 14. Demonstration Videos

- [Prototype Demonstration 1](demonstrations/demonstration-01.mp4)
- [Prototype Demonstration 2](demonstrations/demonstration-02.mp4)

These videos document the original hardware prototype and its operation during project development and demonstration.

## 15. Individual Contributions

### Shreeya Unhale

- System architecture and functional planning.
- Hardware connections and circuit design.
- Register-level GPIO configuration.
- Power consumption calculations.
- Hardware and firmware integration.
- Hardware testing and debugging.
- Technical project documentation.
- Final prototype demonstration.

[Detailed Individual Contributions](documentation/contributions.md)

## 16. Technical Skills Demonstrated

- Embedded Systems Development
- Register-Level Embedded C Programming
- ATmega328P Microcontroller Architecture
- AVR Peripheral Configuration
- GPIO Register Programming
- ADC and Analog Sensor Interfacing
- Hardware Timers and Interrupts
- PWM Generation
- I2C/TWI Communication
- Multi-Sensor Integration
- Circuit Design
- Power Consumption Analysis
- Hardware Testing and Debugging
- Hardware-Software Integration
- Technical Documentation

The skills above describe the overall team implementation. Individual responsibilities are documented separately.

## 17. Repository Structure

    atmega328p-ma-ise/
    ├── firmware/
    │   └── MA_hack/
    │       ├── MA_hack.ino
    │       └── README.md
    ├── hardware/
    │   ├── block-diagram.png
    │   ├── pin-connections.pdf
    │   ├── interfacing-diagram.pdf
    │   └── README.md
    ├── documentation/
    │   ├── problem-statement.pdf
    │   ├── project-report.docx
    │   ├── power-calculations.docx
    │   ├── contributions.md
    │   └── README.md
    ├── results/
    │   ├── prototype-01.jpg
    │   ├── prototype-02.jpg
    │   ├── prototype-03.jpeg
    │   ├── output-01.png
    │   ├── output-02.png
    │   ├── output-03.png
    │   └── README.md
    ├── demonstrations/
    │   ├── demonstration-01.mp4
    │   ├── demonstration-02.mp4
    │   └── README.md
    └── README.md

## 18. Project Documentation

- [Original Problem Statement](documentation/problem-statement.pdf)
- [Technical Project Report](documentation/project-report.docx)
- [Power Consumption Calculations](documentation/power-calculations.docx)
- [Hardware Documentation](hardware/)
- [Original Firmware](firmware/MA_hack/)
- [Prototype Results](results/)
- [Demonstration Videos](demonstrations/)
- [Individual Contributions](documentation/contributions.md)

## 19. Future Scope

- Improved sensor calibration
- Enhanced low-power operation
- Persistent event logging
- Watchdog-based fault recovery
- Improved sensor redundancy
- Custom PCB development
- Industrial communication interfaces
- Comprehensive hardware validation

## 20. Project Status and Limitations

This repository preserves the original educational hardware prototype, firmware and supporting documentation developed during the Microcontroller Applications Lab ISE Hackathon.

Fresh compilation, electrical verification, power measurements and comprehensive testing of the archived firmware remain pending.

The system is an educational prototype and is not a certified industrial safety system.
