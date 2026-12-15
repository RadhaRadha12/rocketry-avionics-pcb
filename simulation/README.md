# Flight and avionics-logic simulation (MATLAB)

> **Added in December 2026.** This simulation was written after the project, to model what the flight computer has to do. It is not part of the original competition files, and the numbers are not flight data.

`rocket_flight_sim.m` simulates a 1-D vertical flight and the logic the avionics board would run:

1. **Flight:** motor thrust curve (~890 N s, J-class), changing mass, drag with air density falling with altitude, drogue at apogee, main parachute at 300 m.
2. **Sensors:** BMP390 barometric altitude (0.4 m noise) and ICM-20948 accelerometer (noise, bias, ±16 g limit), sampled at 100 Hz.
3. **On-board logic at 100 Hz** (as it would run on the Teensy 4.1):
   - a **Kalman filter** that fuses accelerometer and barometer into altitude and vertical speed,
   - a **flight state machine**: PAD → BOOST → COAST → DROGUE → MAIN → LANDED, which detects launch (> 3 g for 50 ms), burnout, apogee (filtered speed below zero for 50 ms) and the main-deploy altitude.
4. A comparison with a simple apogee detector that uses raw barometer readings only.

Rocket, motor and parachute values are typical assumptions for a small competition rocket. They are set at the top of the script.

## Run it

```matlab
rocket_flight_sim
```

Plain MATLAB, no toolboxes needed. Tested on MATLAB R2025b. Plots are saved to `results/`.

## Results (with the assumed rocket)

| | |
|---|---|
| Max speed / acceleration | 206 m/s (Mach 0.6) / 13.2 g |
| Apogee | 1452 m at 16.4 s |
| Apogee detected by the Kalman filter | **0.09 s** after true apogee |
| Apogee detected from raw barometer | 0.45 s after true apogee |
| Main deployed at | 300 m (true altitude) |
| Descent rate on drogue / main | 20 m/s / 5.5 m/s |

![Flight](results/rocket_flight.png)

![Apogee detection](results/rocket_apogee_detection.png)

The Kalman filter detects apogee faster because it uses the accelerometer to know the rocket is slowing down, while a barometer-only detector has to wait until the altitude has clearly dropped below the noise.
