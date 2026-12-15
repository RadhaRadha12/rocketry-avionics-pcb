# Flight and avionics-logic simulation (MATLAB)

> **Added in December 2026.** This simulation was written after the project, to model what the flight computer has to do. It is not part of the original competition files, and the numbers are not flight data.

There are two versions of the same model, and they give the same results:

- `rocket_flight_sim.m`: a plain MATLAB script.
- `simulink/rocket_model.slx`: a **Simulink model** with one block per part of the board (see [Simulink model](#simulink-model) below).

Both use the same rocket and sensor values (`rocket_params.m`) and the same flight software (`flight_computer.m`), so the code that would run on the Teensy is written once.

The model covers a 1-D vertical flight and the logic the avionics board would run:

1. **Flight:** motor thrust curve (~890 N s, J-class), mass that drops as propellant burns (in step with the thrust), drag with air density falling with altitude, drogue at apogee, main parachute at 300 m.
2. **Sensors:** BMP390 barometric altitude (0.4 m noise), ICM-20948 accelerometer (noise, bias, ±16 g limit) and MS4525DO pitot (dynamic pressure, saturates at its full-scale range), all sampled at 100 Hz.
3. **On-board logic at 100 Hz** (as it would run on the Teensy 4.1):
   - a **Kalman filter** that fuses accelerometer and barometer into altitude, vertical speed and the accelerometer's bias, and also uses the pitot speed during boost and coast while the pitot is inside its range,
   - a **flight state machine**: PAD → BOOST → COAST → DROGUE → MAIN → LANDED, which detects launch (> 3 g for 50 ms), burnout, apogee (filtered speed below zero for 50 ms) and the main-deploy altitude.
4. A comparison with a simple apogee detector that uses raw barometer readings only.

Rocket, motor and parachute values are typical assumptions for a small competition rocket. They are set in `rocket_params.m`.

## Hardware → simulation parameters

The board is built from modules, so the schematic fixes *which* sensors are used, not their numbers. The numbers below come from the modules' datasheets or are assumed.

| Part (schematic ref) | Role on the board | Simulation parameter | Source |
|---|---|---|---|
| U5 Teensy 4.1 | runs the filter and state machine | 100 Hz loop, `Ts` | rate assumed |
| U2 / U8 BMP390 | barometric altitude | `baro_sd` = 0.4 m | datasheet-based, includes margin for flight conditions |
| U3 ICM-20948 | accelerometer | `acc_range` = ±16 g, `acc_sd` = 0.06 g, `acc_bias` = 0.04 g | range from datasheet; the noise is set far above the datasheet's (~2 mg at 100 Hz) on purpose, to cover motor vibration; bias is within the datasheet's ±50 mg offset |
| U1 MS4525DO | airspeed (pitot): reads total minus static pressure, compressible formula | `q_max` = 6895 Pa (1 psi), `q_sd` = 0.25% of full scale | the schematic doesn't give the pressure range: the 1 psi version is **assumed** |
| U24 XBee S2C, U31 NavIC, M1 SD card | telemetry, GPS, logging | not modelled | — |
| Rocket, motor, parachutes | — | `r.*`, `mot.*`, `drogue.*`, `main.*` | assumed (no flight data) |

## Design changes suggested by the simulation

These are recommendations for the flight software, not tested in flight.

1. **Fuse the accelerometer and barometer** (a Kalman filter) rather than detecting apogee from the barometer alone. In the sim that made apogee detection about 0.3 s faster.
2. **Estimate the accelerometer offset** as part of the filter, and start the filter on the pad so the offset settles before launch.
3. **Check which MS4525DO range is fitted.** The 1 psi version reads up to about 105 m/s at sea level, but the rocket reaches 208 m/s, so the sensor sits at full scale for about 6 s of the flight. The flight software must ignore it at full scale (the sim does), or the board needs the 5 psi version (up to about 225 m/s at sea level, a small margin over 208 m/s). Convert the reading to speed with the compressible formula: at Mach 0.6 the simple `½ρv²` is about 10 % off. Inside its range it is a useful second speed reading and a Mach lockout if a bigger motor takes the rocket near Mach 0.8, where barometer readings become unreliable.
4. **Log at the filter rate (≥ 100 Hz) on the SD card**, so real flight data can replace the assumed values in this sim.

## Run it

```matlab
rocket_flight_sim            % script version, plain MATLAB
cd simulink
build_rocket_model           % builds and saves rocket_model.slx (already in the repo)
run_rocket_model             % runs the Simulink model and saves its plots
```

The script needs plain MATLAB only; the Simulink model needs Simulink. Tested on MATLAB R2025b. Plots are saved to `results/` and `simulink/results/`.

## Results (with the assumed rocket)

| | |
|---|---|
| Max speed / acceleration | 208 m/s (Mach 0.6) / 13.2 g |
| Apogee | 1472 m at 16.5 s |
| Apogee detected by the Kalman filter | **0.04 s** after true apogee |
| Apogee detected from raw barometer | 0.37 s after true apogee |
| Accelerometer bias: true / estimated | 0.39 / 0.37 m/s² |
| Main deployed at | 300 m (true altitude) |
| Descent rate on drogue / main | 20 m/s / 5.3 m/s |
| MS4525DO (1 psi) at full scale | 6.0 s of the flight |

![Flight](results/rocket_flight.png)

![Apogee detection](results/rocket_apogee_detection.png)

The Kalman filter detects apogee faster because it uses the accelerometer to know the rocket is slowing down, while a barometer-only detector has to wait until the altitude has clearly dropped below the noise.

## Simulink model

![Simulink model](simulink/results/rocket_simulink_model.png)

| Block | What it is on the real system |
|---|---|
| Thrust curve, Impulse delivered, Mass | the motor: thrust against time, and mass falling as propellant burns |
| Flight dynamics (MATLAB Function) + integrators `v`, `h` | the rocket in the air: thrust, drag with standard-atmosphere density, gravity, parachute drag |
| BMP390 noise + BMP390 altitude | U2/U8 barometer |
| ICM-20948 noise, g + offset, ±16 g range | U3 accelerometer: reads `a + g`, with bias, noise and its range limit |
| hv, Pitot pressure, MS4525DO noise, 1 psi range | U1 pitot: total minus static pressure (subsonic compressible formula, `pitot_dp.m`), clipped at the sensor's full scale |
| I2C sample 1–3 (zero-order holds, 100 Hz) | the sensors being read over I2C by the Teensy |
| Teensy 4.1 flight computer (MATLAB Function) | U5: calls `flight_computer.m` (Kalman filter + state machine), the same code the script uses |
| Pyro channel (unit delay) | the deploy output: one 10 ms loop between the decision and the charge firing |
| LANDED? + Stop | ends the run when the state machine reaches LANDED |

Results from the Simulink model match the script: apogee 1472 m at 16.48 s, detected 0.04 s after true apogee by the Kalman filter and 0.45 s by raw barometer, main at 300 m, bias 0.392 true and 0.391 estimated, pitot at full scale for 6.0 s. The small differences from the script come from the different random noise.

![Simulink results](simulink/results/rocket_simulink_results.png)

## Model and equations

- **Flight (1-D, vertical):** `m·a = T − ½·ρ(h)·Cd·A·v·|v| − m·g`. Air density from the standard atmosphere, `ρ = 1.225·(1 − 2.2558e-5·h)^4.256`. Mass drops in proportion to the impulse already delivered. Parachutes add their `Cd·A` to the drag.
- **Accelerometer:** measures specific force, `a + g` along the rocket's axis (+1 g on the pad, and slightly negative during coast because only drag acts on the rocket), plus bias and noise.
- **Kalman filter:** state `[h, v, b]`. Prediction uses the measured acceleration: `h += v·Δt + ½(u − b)Δt²`, `v += (u − b)Δt`, where `u` is the accelerometer reading minus `g`. The barometer altitude corrects it. Process noise uses the standard form `G·Gᵀ·σ²` with `G = [½Δt², Δt]`.
- **Pitot:** the sensor reads `Δp = p·((1 + 0.2·M²)^3.5 − 1)` (subsonic isentropic flow, `pitot_dp.m`), with `p` and the speed of sound from the standard atmosphere. At low speed this equals `½ρv²`; at Mach 0.6 it is about 10 % higher. The filter inverts the same formula (`pitot_speed.m`) at its estimated altitude and uses the result only while 50 Pa < Δp < 95 % of full scale.
- **State machine:** launch when the accelerometer reads > 3 g for 50 ms; burnout when it drops below 0.5 g; apogee when the filtered speed stays below zero for 50 ms; main when the filtered altitude drops below 300 m; landed when speed ≈ 0 near the ground for 2 s.

## Limitations

- 1-D only: no wind, weathercocking, tilt or rotation, so the accelerometer is assumed to point straight up.
- Constant drag coefficient (fine below Mach ~0.8). Above that, shock waves also upset barometer readings, and real flight computers lock out apogee detection.
- The touchdown impact isn't modelled realistically. In the Simulink model the ground is a hard stop, which gives a false 51 g spike at touchdown; it is left out of the reported peak.
- Parachutes open instantly (no inflation time), so the opening shock is a step.
- The pitot is treated as pointing along the flight path and the MS4525DO range is assumed.
- The barometer noise (0.4 m) is above the BMP390's datasheet figure, to allow for airflow over the static port in flight.
