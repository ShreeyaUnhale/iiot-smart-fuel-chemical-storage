# Modular ESP32 Firmware

This directory preserves the modular firmware developed during SPECTRA 2026.

## Software Architecture

| Module | Responsibility |
|---|---|
| tank_system.ino | Main program and system coordination |
| sensors.h / sensors.cpp | Sensor interfacing and data acquisition |
| actuators.h / actuators.cpp | Actuator control and emergency response |
| logic.h / logic.cpp | System state management and decision logic |
| ui.h / ui.cpp | LCD display and Blynk interface |

## Development Status

This is an original development-stage firmware version.

The modular implementation is preserved to demonstrate the software architecture and development process. It contains integration inconsistencies and has not been verified as a standalone compilable sketch.

Refer to the combined firmware directory for the integrated implementation.
