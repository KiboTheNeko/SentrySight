# SentrySight simulation report

**The tracker kept the link in all 25 flights (signal above -75 dBm 100 % of the flight time); the worst flight was `plain_gps` seed 3, with 90.7 % of the time in beam.** All signal strengths are from a model, not measured.

One thing needs attention: `windy_roof` seed 3 **lost 68 motor steps** (expected: 0). See section 5.

## 2. Connection strength

Averages over 3 seeds per scenario.

| Scenario | Mean dBm | Weakest 5 % below dBm | Time above -75 dBm |
|---|---|---|---|
| mission | -33.1 | -42.6 | 100 % |
| orbit | -34.9 | -40.8 | 100 % |
| overhead | -33.1 | -38.6 | 100 % |
| link_cut | -34.5 | -39.8 | 100 % |
| windy_roof | -33.0 | -41.4 | 100 % |
| slow_link | -33.2 | -42.5 | 100 % |
| plain_gps | -33.6 | -42.4 | 100 % |
| long_range (to 800 m) | -46.3 | -58.8 | 100 % |

## 3. Response time

**Drive alone**, time to settle within 0.5 degrees:

| Jump | Pan | Tilt |
|---|---|---|
| 5 deg | 0.30 s | 0.25 s |
| 30 deg | 0.95 to 1.00 s | 0.65 s |
| 90 deg (tilt: 60 deg) | 2.00 s | 0.90 s |

**Following the drone:**

| Scenario | Lag behind drone ms | Back in beam, mean s | Longest s |
|---|---|---|---|
| mission | 29 | 0.51 | 0.62 |
| orbit | 22 | 1.24 | 1.50 |
| overhead | 23 | 0.91 | 1.50 |
| link_cut | 36 | 1.28 | 1.48 |
| windy_roof | 33 | 0.47 | 0.70 |
| slow_link | 75 | 0.71 | 0.92 |
| plain_gps | 33 | 1.56 | 2.08 |
| long_range | 36 | 0.87 | 0.87 |

**Telemetry cut (5 s):** the drone stayed in the beam 93 % of the cut, and the tracker was back on target 0.27 s after telemetry returned (means of 3 seeds).

## 4. Pointing

| Scenario | In beam %, mean (worst flight) | Error, 95 % of time below, deg |
|---|---|---|
| mission | 99.3 (98.3) | 1.49 |
| orbit | 95.1 (94.1) | 3.63 |
| overhead | 97.3 (96.9) | 2.33 |
| link_cut | 95.1 (94.5) | 3.51 |
| windy_roof | 99.3 (98.5) | 1.79 |
| slow_link | 98.8 (98.2) | 2.29 |
| plain_gps | 94.0 (90.7) | 4.28 |
| long_range | 99.4 (98.3) | 1.59 |

## 5. Differences from the reference table, failures and repeats

- No flight failed, so none had to be repeated to complete the campaign.
- No scenario's time in beam is more than 4 points below the reference, and link ok is 100 % everywhere.
- **Lost steps:** `windy_roof` averages 23 (reference 0), all from seed 3. They happened on the pan axis at about 113.5 s, while the drone passed almost overhead (80 degrees up) and the head had to swing very fast, in a modelled wind of 22 to 26 m/s. The computer was not overloaded (157 s simulated, 160 s real) and PX4 is v1.18.0, the two usual causes. Two extra flights of seed 3 (one unchanged, one with `wind=5`) lost no steps. So it is intermittent, and the cause is **not proven**: a fast swing combined with a gust is the likely explanation. It is worth checking motor torque margin before relying on the drive in strong wind. These extra flights are not in the tables.
- Better than the reference: in beam during the cut (93 % against 73 %), and `plain_gps` time to get back into the beam (1.56 s against 3.01 s). `plain_gps` has a random position error, and the reference used 2 seeds, this run 3.
- Large turns of the head differ by a few per scenario.

## 6. Changes and unchecked items

- The build and the campaign used the project as delivered.
- **Changed after the campaign:** the keyboard mode now flies in PX4 Position mode (`scripts/pilot.py`, `scripts/run_sim.py`, `README.md`). Before, each `q`/`e` press added turn rate without limit and the drone flew loops. Automatic flights are not affected.
- One flight at a time (4 processor cores).
- The Gazebo window flight finished without graphics errors in the log, but nobody has confirmed by eye that the antenna, gears and drone were visible.
- Keyboard mode was tested with simulated key presses, not a person at the keyboard. QGroundControl and the ROS 2 topics were not tested.

## 7. What is real and what is modelled

| Part | Source |
|---|---|
| Shape, gears | Both STEP files, converted to meshes |
| Mass, inertia | `cad/mass_properties.json` |
| Kalman filters, planner, PID | The firmware's code, 1000 times a second |
| Drone | PX4 v1.18.0, unmodified source, stock x500 model |
| Telemetry | Real MAVLink from PX4, held back by the radio model (150 ms down, 50 ms up, jitter) |
| Motors, backlash, lost steps | Model; Gazebo moves the panel |
| Signal strength | Free-space loss, CPE710 beam, fading. 20 dBm and 5 dBi on the drone are **assumptions**. No reflections, no obstacles |
| Wind on the panel | Hand estimate from the CAD notes |
| Encoders, gyro, accelerometer | Modelled with noise and bias |
| RTK | PX4's simulated GPS, relabelled as RTK fixed. `plain_gps` adds errors of about 1 m instead |

## Best flight: `long_range` seed 2 (100 % in beam, 95 % error 1.45 degrees)

![Best flight](long_range_seed2/report.png)

## Worst flight: `plain_gps` seed 3 (90.7 % in beam, 95 % error 5.02 degrees)

![Worst flight](plain_gps_seed3/report.png)
