# Flight and avionics-logic simulation (MATLAB)

> **Added in December 2026.** This simulation was written after the project, to model what the flight computer has to do. It is not part of the original competition files, and the numbers are not flight data.

`rocket_flight_sim.m` simulates a 1-D vertical flight and the logic the avionics board would run:

1. **Flight:** motor thrust curve (~890 N s, J-class), mass that drops as propellant burns (in step with the thrust), drag with air density falling with altitude, drogue at apogee, main parachute at 300 m.
2. **Sensors:** BMP390 barometric altitude (0.4 m noise) and ICM-20948 accelerometer (noise, bias, ±16 g limit), sampled at 100 Hz.
3. **On-board logic at 100 Hz** (as it would run on the Teensy 4.1):
   - a **Kalman filter** that fuses accelerometer and barometer into altitude, vertical speed and the accelerometer's bias,
   - a **flight state machine**: PAD → BOOST → COAST → DROGUE → MAIN → LANDED, which detects launch (> 3 g for 50 ms), burnout, apogee (filtered speed below zero for 50 ms) and the main-deploy altitude.
4. A comparison with a simple apogee detector that uses raw barometer readings only.

Rocket, motor and parachute values are typical assumptions for a small competition rocket. They are set at the top of the script.

## Hardware → simulation parameters

The board is built from modules, so the schematic fixes *which* sensors are used, not their numbers. The numbers below come from the modules' datasheets or are assumed.

| Part (schematic ref) | Role on the board | Simulation parameter | Source |
|---|---|---|---|
| U5 Teensy 4.1 | runs the filter and state machine | 100 Hz loop, `Ts` | rate assumed |
| U2 / U8 BMP390 | barometric altitude | `baro_sd` = 0.4 m | datasheet-based, includes margin for flight conditions |
| U3 ICM-20948 | accelerometer | `acc_range` = ±16 g, `acc_sd`, `acc_bias` | range from datasheet; noise and bias assumed |
| U1 MS4525DO | airspeed (pitot) | not used in this sim | — |
| U24 XBee S2C, U31 NavIC, M1 SD card | telemetry, GPS, logging | not modelled | — |
| Rocket, motor, parachutes | — | `r.*`, `mot.*`, `drogue.*`, `main.*` | assumed (no flight data) |

## Design changes suggested by the simulation

These are recommendations for the flight software, not tested in flight.

1. **Fuse the accelerometer and barometer** (a Kalman filter) rather than detecting apogee from the barometer alone. In the sim that made apogee detection about 0.3 s faster.
2. **Estimate the accelerometer offset** as part of the filter, and start the filter on the pad so the offset settles before launch.
3. **Use the MS4525DO airspeed sensor** (already on the board) as a Mach lockout and as a second speed reading. That matters if a bigger motor takes the rocket near Mach 0.8, where barometer readings become unreliable.
4. **Log at the filter rate (≥ 100 Hz) on the SD card**, so real flight data can replace the assumed values in this sim.

## Run it

```matlab
rocket_flight_sim
```

Plain MATLAB, no toolboxes needed. Tested on MATLAB R2025b. Plots are saved to `results/`.

## Results (with the assumed rocket)

| | |
|---|---|
| Max speed / acceleration | 208 m/s (Mach 0.6) / 13.2 g |
| Apogee | 1472 m at 16.5 s |
| Apogee detected by the Kalman filter | **0.04 s** after true apogee |
| Apogee detected from raw barometer | 0.36 s after true apogee |
| Accelerometer bias: true / estimated | 0.39 / 0.37 m/s² |
| Main deployed at | 300 m (true altitude) |
| Descent rate on drogue / main | 20 m/s / 5.5 m/s |

![Flight](results/rocket_flight.png)

![Apogee detection](results/rocket_apogee_detection.png)

The Kalman filter detects apogee faster because it uses the accelerometer to know the rocket is slowing down, while a barometer-only detector has to wait until the altitude has clearly dropped below the noise.

## Model and equations

- **Flight (1-D, vertical):** `m·a = T − ½·ρ(h)·Cd·A·v·|v| − m·g`. Air density from the standard atmosphere, `ρ = 1.225·(1 − 2.2558e-5·h)^4.256`. Mass drops in proportion to the impulse already delivered. Parachutes add their `Cd·A` to the drag.
- **Accelerometer:** measures specific force, `a + g` along the rocket's axis (+1 g on the pad, and slightly negative during coast because only drag acts on the rocket), plus bias and noise.
- **Kalman filter:** state `[h, v, b]`. Prediction uses the measured acceleration: `h += v·Δt + ½(u − b)Δt²`, `v += (u − b)Δt`, where `u` is the accelerometer reading minus `g`. The barometer altitude corrects it. Process noise uses the standard form `G·Gᵀ·σ²` with `G = [½Δt², Δt]`.
- **State machine:** launch when the accelerometer reads > 3 g for 50 ms; burnout when it drops below 0.5 g; apogee when the filtered speed stays below zero for 50 ms; main when the filtered altitude drops below 300 m; landed when speed ≈ 0 near the ground for 2 s.

## Limitations

- 1-D only: no wind, weathercocking, tilt or rotation, so the accelerometer is assumed to point straight up.
- Constant drag coefficient (fine below Mach ~0.8). Above that, shock waves also upset barometer readings, and real flight computers lock out apogee detection.
- The touchdown impact isn't modelled as an acceleration spike.
