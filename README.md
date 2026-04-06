# LawnMover ESP32 Firmware

Firmware for an ESP32-based LawnMover with Bluetooth Serial control and Compass logic.

## Features
- **Bluetooth Control**: Control the mover via a Bluetooth serial client (Android app).
- **Stepper Control**: Dual stepper motors (L/R) with acceleration and direction syncing.
- **Compass Guidance**: QMC5883L support for maintaining heading.
- **Safety**: Automated timeouts for Bluetooth commands.

## Pins
- **L Motor**: STEP (14), DIR (12)
- **R Motor**: STEP (27), DIR (26)
- **Relay/EN**: RELAY (25), EN (13)
- **Sensors**: QMC5883L (I2C), Ultrasonic (TRIG: 5, ECHO: 18)

## Getting Started
1. Open this folder in PlatformIO.
2. Build and Upload to your ESP32-Dev board.
3. Use a Bluetooth Serial terminal and scan for `ESP32_Mower`.
