# Rocketry Avionics PCB

Team project for the ISRO rocketry competition (2024): a flight-computer board designed in EasyEDA that carries the rocket's sensors, GNSS and telemetry radio on one two-layer board.

## Flight computer board (Sheet 1 + PCB)

| Ref | Part | Role |
|---|---|---|
| U5 | Teensy 4.1 | Main flight computer |
| U48 | ESP32 (38-pin dev board) | Co-processor / Wi-Fi |
| U3 | Adafruit ICM-20948 | 9-DOF IMU (accelerometer, gyroscope, magnetometer) |
| U2 | Adafruit BMP390 | Barometric pressure sensor for altitude |
| U1 | MS4525DO | Differential pressure sensor (airspeed) |
| U31 | Bharat Pi NavIC module | GNSS position (India's NavIC system) |
| U24 | XBee S2C (802.15.4, 2 mW) | Telemetry radio link to the ground station |
| CON13–CON16 | 3-pin connectors | Power and peripheral headers |

**PCB:** 2 layers (tracks on top and bottom), about 120 × 125 mm, 60 vias, through-hole module sockets.

## Camera / payload board (Sheet 2, schematic only)

- 2 × ESP32-CAM modules for onboard video
- Adafruit BMP390 barometer
- Micro SD card reader for data logging

## Files (`hardware/`)

| File | What it is |
|---|---|
| `rocketry_schematic_easyeda.json` | Schematic (both sheets) |
| `rocketry_pcb_v1_easyeda.json` | Routed PCB layout of the flight computer board |
| `rocketry_pcb_v2_easyeda.json` | Second PCB layout (early, unrouted) |

To open them in [EasyEDA](https://easyeda.com/editor): **File → Open → EasyEDA…** and choose the file.

<!-- TODO: add board renders, photos and flight data -->
