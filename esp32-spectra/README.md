# IIoT Smart Fuel & Chemical Storage System – ESP32

![Platform](https://img.shields.io/badge/Platform-ESP32-blue)
![Language](https://img.shields.io/badge/Language-Embedded%20C%2B%2B-orange)
![Domain](https://img.shields.io/badge/Domain-Industrial%20IoT-green)
![Event](https://img.shields.io/badge/Event-SPECTRA%202026-purple)

## 1. Project Overview

The IIoT Smart Fuel & Chemical Storage System is an autonomous embedded monitoring and hazard response prototype developed by Team Vector during SPECTRA 2026 at Cummins College of Engineering for Women, Pune.

The system integrates multiple sensors with an ESP32 microcontroller to monitor industrial storage conditions, identify potential hazards and initiate automated safety responses without depending on cloud connectivity for core operations.

## 2. Problem Statement

Industrial fuel and chemical storage facilities require continuous monitoring to identify hazardous conditions such as:

- Liquid overflow
- Gas leakage
- Pump dry-run
- Tank tilt and mechanical impact
- Unauthorized perimeter intrusion
- Power supply abnormalities
- Sensor failures
- Low auxiliary battery voltage

The objective was to develop an intelligent edge-based monitoring system capable of detecting abnormal conditions and initiating appropriate corrective actions.

[Original Hackathon Problem Statement](documentation/problem-statement.pdf)

## 3. System Architecture

![System Block Diagram](hardware/block-diagram.jpeg)

The system architecture consists of four major layers:

1. Sensor data acquisition
2. Embedded processing and decision-making
3. Automated actuator control
4. Local monitoring and alert generation

## 4. Hardware Components

| Component | Function |
|---|---|
| ESP32 | Central processing and control |
| HC-SR04 | Liquid level monitoring |
| MQ Gas Sensor | Gas concentration monitoring |
| MPU6050 | Tilt and impact detection |
| IR Sensor | Perimeter intrusion detection |
| Voltage Sensors | Main supply and auxiliary battery monitoring |
| Servo Motor | Valve actuation |
| Relay Module | Pump isolation |
| 16x2 I2C LCD | Real-time system information |
| LEDs | System status indication |
| Buzzer | Audible hazard alerts |
| Kill Switch | Emergency override input |

## 5. Key Features

- Multi-sensor data acquisition
- Liquid level monitoring
- Gas concentration and variation monitoring
- Tank orientation and impact detection
- Perimeter intrusion monitoring
- Dual voltage monitoring
- Automated valve actuation
- Relay-based pump isolation
- Local LCD status display
- Visual and audible alerts
- Firmware-controlled emergency override
- Local edge-based decision-making

## 6. System Working

1. Sensors continuously acquire environmental and operational parameters.
2. The ESP32 processes the acquired sensor readings.
3. Decision logic evaluates readings against configured thresholds.
4. The system determines the appropriate operating condition.
5. Actuators respond according to the detected condition.
6. The LCD, LEDs and buzzer provide local system feedback.

## 7. Hazard Detection Requirements

The original problem statement defines the following operating scenarios:

| Scenario | Intended Response |
|---|---|
| Normal operation | Periodic monitoring and green indication |
| Liquid overflow | Warning indication and valve closure |
| Rapid gas increase | Critical alert and equipment isolation |
| Tank tilt or impact | Emergency response |
| Pump dry-run | Pump isolation |
| Perimeter intrusion | Warning and countdown |
| Multiple simultaneous hazards | System lockout |
| Gradual leakage | Persistent warning |
| Sensor failure | Safe operating mode |
| Low auxiliary battery | Reduced-power operation |

These scenarios represent the original design requirements. Complete implementation and validation of every scenario have not been independently established.

## 8. Firmware Architecture

Two firmware versions are preserved in this repository.

### Combined Firmware

An integrated Arduino IDE sketch containing sensor acquisition, decision logic, actuator control and local monitoring.

[View Combined Firmware](firmware/IIoT_Tank_Monitor_Combined/)

### Modular Firmware

An earlier development-stage implementation organized into separate functional modules.

| Module | Responsibility |
|---|---|
| tank_system.ino | Main program coordination |
| sensors.h / sensors.cpp | Sensor data acquisition |
| actuators.h / actuators.cpp | Actuator control |
| logic.h / logic.cpp | System decision logic |
| ui.h / ui.cpp | User interface |

[View Modular Firmware](firmware/tank_system/)

The modular version is preserved for documentation of the development process and contains unresolved integration inconsistencies.

## 9. Communication Interfaces

| Interface | Application |
|---|---|
| I2C | MPU6050 and LCD communication |
| ADC | Gas and voltage monitoring |
| PWM | Servo motor control |
| GPIO | Sensors, LEDs, relay and emergency switch |
| UART | Serial monitoring and debugging |

## 10. Hardware Connections

Detailed GPIO assignments, wiring information and electrical design precautions are available in the hardware documentation.

[View Wiring Connections](hardware/wiring-connections.md)

## 11. Development Tools

- Arduino IDE
- ESP32 Arduino Core
- Embedded C/C++
- Serial Monitor
- Hardware prototyping and sensor interfacing

## 12. Individual Contributions

### Shreeya Unhale

- MPU6050 interfacing for tilt and impact detection.
- IR sensor interfacing for perimeter intrusion detection.
- Voltage sensor interfacing for power supply monitoring.
- Development of sensor data acquisition modules.
- Contribution to multi-sensor integration.
- Participation in prototype development and demonstration.

[Detailed Contributions](documentation/contributions.md)

## 13. Achievement

Recognized as one of the winning teams in the Industrial IoT domain at SPECTRA 2026.

- Team: Team Vector
- Team Size: 5 members
- Institution: Cummins College of Engineering for Women, Pune

## 14. Technical Skills Demonstrated

- Embedded Systems Development
- Embedded C/C++ Programming
- ESP32 Microcontroller Programming
- Sensor Interfacing
- Multi-Sensor Integration
- I2C Communication
- ADC and GPIO Configuration
- PWM-Based Actuator Control
- Embedded Decision Logic
- Hardware-Software Integration
- Industrial IoT Prototyping
- Team-Based Engineering Development

## 15. Repository Structure

    esp32-spectra/
    ├── firmware/
    │   ├── IIoT_Tank_Monitor_Combined/
    │   └── tank_system/
    ├── hardware/
    │   ├── block-diagram.jpeg
    │   ├── wiring-connections.md
    │   └── README.md
    ├── documentation/
    │   ├── problem-statement.pdf
    │   ├── project-summary.pdf
    │   ├── contributions.md
    │   └── README.md
    └── README.md

## 16. Project Documentation

- [Original Problem Statement](documentation/problem-statement.pdf)
- [Project Summary](documentation/project-summary.pdf)
- [Hardware Block Diagram](hardware/block-diagram.jpeg)
- [Wiring and Pin Configuration](hardware/wiring-connections.md)
- [Combined Firmware](firmware/IIoT_Tank_Monitor_Combined/)
- [Modular Firmware](firmware/tank_system/)
- [Individual Contributions](documentation/contributions.md)

## 17. Future Scope

- Improved sensor calibration and fault detection
- Real-time operating system integration
- Optimized power management
- Persistent event logging
- Industrial communication protocols
- Custom PCB development
- Predictive maintenance algorithms
- Improved environmental protection

## 18. Project Status and Limitations

This repository preserves the educational hackathon prototype and its development-stage firmware.

Fresh compilation, electrical verification and hardware validation of the archived firmware remain pending.

The prototype is intended for educational and demonstration purposes and is not a certified industrial safety system.
