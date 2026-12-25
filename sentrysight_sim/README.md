# SentrySight Gazebo simulation

The ground tracker from the project's STEP files follows a stock PX4 quadcopter (x500) in Gazebo Harmonic.
The tracker runs the Teensy firmware's own control code (`../firmware/lib/tracker_core`), not a copy.

## Commands

Run from this folder. Your shell is fish, so keep the `bash` in front.

| Command | What it does |
|---|---|
| `bash sentrysight.sh check` | Looks for everything it needs |
| `bash sentrysight.sh build` | Makes the Podman image with PX4 (once) and compiles the simulation |
| `bash sentrysight.sh keyboard` | You fly, with the Gazebo window |
| `bash sentrysight.sh watch orbit` | Automatic flight, with the window |
| `bash sentrysight.sh fly mission --seed 2` | Automatic flight, no window |
| `bash sentrysight.sh campaign` | All flights with seeds 1, 2, 3 and one result table |
| `bash sentrysight.sh qgc` | You fly with QGroundControl on the same computer |
| `bash sentrysight.sh ros orbit` | Flight with ROS 2 topics |

After a change to the firmware's `tracker_core` run `build` again.

Keyboard: `t` take off, `w a s d` move, `r f` up and down, `q e` turn, `c` cuts the telemetry
radio for 5 s, `g` lands, `x` ends. The drone flies in PX4 Position mode: hold a key to move (up to 8 m/s,
60 degrees per second), release it and the drone brakes and holds its position. One held key at a time, as
a terminal repeats only the last one. Click the terminal first, not the Gazebo window.

## Flights (`config/scenarios.yaml`)

| Name | What it tests |
|---|---|
| `step_response` | The drive alone: jumps of 5, 30 and 90 degrees, no drone |
| `mission` | Finds level and north by itself (about 160 s), then random legs, hover overhead, landing |
| `orbit` | Circles at 10 m/s, 60 m away |
| `overhead` | Six fast passes over the tracker |
| `link_cut` | Telemetry stops for 5 s |
| `windy_roof` | 9 m roof, 11 m/s wind plus gusts |
| `slow_link` | Telemetry is 300 ms old |
| `plain_gps` | No RTK, position wanders by about 1 m |
| `long_range` | Out to 800 m and back |

`--seed N` changes the mast's lean and heading, the pad, the wind, the noise and the route.
`--set wind=8` changes one value for one run.

## Results (`../results/<flight>_seed<N>/`)

| File | Content |
|---|---|
| `report.md`, `report.png` | Connection strength, pointing and response time of this flight |
| `summary.json` | The same numbers for programs |
| `flight.csv` | Everything, 20 times a second |
| `events.csv` | Mode changes, take-off, landing, telemetry cuts |
| `world.sdf`, `run.json` | Exactly what was simulated |
| `gazebo.log`, `px4.log`, `px4_flight.ulg` | Logs, and PX4's own flight log |

`campaign.md` and `campaign.csv` in `../results/` put all flights in one table.

How the main numbers are defined, always against Gazebo's true positions:

- **In beam:** the drone is inside the half-power ellipse of the CPE710.
- **Lag:** how far the antenna trails the drone's motion. Negative means it leads.
- **Back in beam:** time from leaving the beam to being in it again, mostly large turns of the head.
- **After cut:** time from the return of telemetry until the drone is in the beam and normal tracking runs.
- **Link ok:** signal above -75 dBm, the limit from the SkyLock report.

## ROS 2 topics

`/sentrysight/signal_dbm`, `pointing_error_deg`, `range_m`, `in_beam`, `status` (JSON), `joint_states`, and `/clock`, at 20 Hz.
`/sentrysight/command` takes a string: `cut 5`, `start`, `start stored`, `stop`, `goto PAN TILT`.
Gazebo's own tools need `GZ_PARTITION=sentrysight_0 GZ_IP=127.0.0.1` in front.

## What is real and what is modelled

| Part | Source |
|---|---|
| Shape, gears | Both STEP files, converted by `tools/step_to_meshes.py` |
| Mass, inertia | `cad/mass_properties.json` |
| Kalman filters, planner, PID | The firmware's code, 1000 times a second |
| Drone | PX4 v1.18.0, unmodified source, stock x500 model |
| Telemetry | Real MAVLink from PX4, held back by the radio model (150 ms down, 50 ms up, jitter) |
| Motors, backlash, lost steps | Model from `firmware/sim`; Gazebo moves the panel |
| Signal strength | Free-space loss, CPE710 beam, fading. 20 dBm and 5 dBi on the drone are **assumptions**. No reflections, no obstacles |
| Wind on the panel | Hand estimate from the CAD notes |
| Encoders, gyro, accelerometer | Modelled with noise and bias |
| RTK | PX4's simulated GPS has about 2 cm of noise but calls itself plain 3D. The radio model relabels it as RTK fixed. `plain_gps` adds errors of about 1 m instead |

`SENS_GPS0_DELAY` is 0 only because Gazebo's GPS has no delay. On the real drone set it for your receiver.

`Failed to load system plugin [MotorFailurePlugin]` in `gazebo.log` is harmless: that optional PX4 add-on is left out.

## When the CAD changes

    pip install cadquery
    python3 tools/step_to_meshes.py ../cad/CPE710_antenna.step ../cad/SentrySight_gears_and_drive.step models/cpe710_tracker/meshes
    python3 tools/make_model.py ../cad/mass_properties.json models/cpe710_tracker/model.sdf
