# SentrySight

2-axis antenna tracker that keeps a TP-Link CPE710 pointed at a drone using GPS + signal strength, Kalman fusion and PID. Includes CAD, Teensy 4.1 firmware and a Gazebo/PX4 simulation.

![The tracker in the Gazebo simulation](docs/preview_tracker.png)

## Demo video

**Coming soon:** https://youtu.be/mcAUUaKp_PQ

## What is here

| Folder | Content |
|---|---|
| [cad/](cad/) | STEP files, printable STL files, [print guide](cad/stl/PRINT_GUIDE.md) and [design notes](cad/design_notes.md) |
| [firmware/](firmware/) | Teensy 4.1 project (PlatformIO), [wiring and first start](firmware/README.md) |
| [sentrysight_sim/](sentrysight_sim/) | Gazebo Harmonic + PX4 simulation, [commands and model limits](sentrysight_sim/README.md) |
| [docs/results/](docs/results/REPORT.md) | Report of the simulated test flights |

The hardware and firmware have been tested in simulation only.

## Run the simulation

Needs Linux, Podman, and a base image with Gazebo Harmonic and ROS 2 Jazzy
(default `localhost/spray-sim:gz`; set `BASE` to use your own).

    cd sentrysight_sim
    bash sentrysight.sh check
    bash sentrysight.sh build       # downloads and compiles PX4 once
    bash sentrysight.sh keyboard    # fly it yourself: t takes off, hold w a s d to move

## Simulated results

25 flights: the signal stayed above -75 dBm all the time, and the drone was inside the antenna beam
94 to 99 % of the time (average per scenario). Signal strength is a model, not a measurement.
One flight in strong wind lost motor steps; see the [report](docs/results/REPORT.md).
