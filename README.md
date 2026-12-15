# Rocketry Avionics PCB

**My role:** team lead and PCB designer.

Team project for the ISRO rocketry competition (2024): a round flight-computer board, designed in EasyEDA to fit inside the rocket body, that carries the sensors, GNSS and telemetry radio on one two-layer board.

![Routed PCB layout](https://image.easyeda.com/histories/bc0f1f5504b74e828acaabe02af233a3.png)

## Flight computer board (Sheet 1 + PCB)

![Schematic, sheet 1: flight computer](https://image.easyeda.com/histories/b06ad1caefbd4f5181da27896ba20eb5.png)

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

**PCB:** round, about 120 mm across, 2 layers (tracks on top and bottom), 60 vias, through-hole module sockets.

## Camera / payload board (Sheet 2)

![Schematic, sheet 2: camera and logging](https://image.easyeda.com/histories/b877397e8a3944e1af4f3ecaca1be026.png)

- 2 × ESP32-CAM modules for onboard video
- Adafruit BMP390 barometer
- Micro SD card reader for data logging

## Layout version 2 (component placement)

![PCB layout v2, placement](https://image.easyeda.com/histories/2ba4a22e55f04ade9bc40366a4040a75.png)

## Files (`hardware/`)

| File | What it is |
|---|---|
| `rocketry_schematic_easyeda.json` | Schematic (both sheets) |
| `rocketry_pcb_v1_easyeda.json` | Routed PCB layout of the flight computer board |
| `rocketry_pcb_v2_easyeda.json` | Second PCB layout (placement, unrouted) |

To open them in [EasyEDA](https://easyeda.com/editor): **File → Open → EasyEDA…** and choose the file.

## Simulation (added December 2026)

A MATLAB simulation and a Simulink model of the flight computer's job were added later, in December 2026, and are not part of the original competition files: 1-D flight, BMP390, ICM-20948 and MS4525DO sensor models, a Kalman filter for altitude and speed, and the state machine that fires the drogue at apogee and the main at 300 m. With an assumed rocket, the filter detected apogee 0.04 s after the true apogee, against 0.37 s using the barometer alone. The sim also shows that a 1 psi MS4525DO would sit at full scale for about 6 s of the flight.

![Simulink model](simulation/simulink/results/rocket_simulink_model.png)

![Flight simulation](simulation/simulink/results/rocket_simulink_results.png)

Details, results and how to run it: [`simulation/`](simulation/README.md)
