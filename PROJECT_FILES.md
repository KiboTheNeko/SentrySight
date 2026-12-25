# Where every file goes

Clone the repository. Everything is inside that one folder:

    git clone https://github.com/KiboTheNeko/SentrySight

```
SentrySight/
├── PROJECT_FILES.md              this list
├── COLCON_IGNORE                 keeps your normal colcon builds from touching this folder
│
├── cad/                          the hardware design
│   ├── CPE710_antenna.step       antenna
│   ├── SentrySight_gears_and_drive.step   gears, gearboxes, yoke, mast
│   ├── mass_properties.json      masses and inertias, used by the simulation
│   ├── design_notes.md
│   ├── source/                   CadQuery scripts that make the STEP and STL files
│   └── stl/                      parts to print, and PRINT_GUIDE.md
│
├── firmware/                     Teensy 4.1 project: open THIS folder in VS Code with PlatformIO
│   ├── platformio.ini
│   ├── README.md                 wiring, first start
│   ├── src/                      Teensy-only code: pins, drivers, console
│   ├── lib/tracker_core/         Kalman filters, planner, PID: also compiled into the simulation
│   ├── sim/  checks/             quick PC simulation and unit checks
│   └── tools/                    signal-strength bridge, gain tuning
│
├── sentrysight_sim/              the Gazebo simulation (a ROS 2 package)
│   ├── sentrysight.sh            the only command you need
│   ├── README.md                 commands, flights, what the numbers mean
│   ├── docker/                   Containerfile and PX4 build script
│   ├── models/cpe710_tracker/    tracker model; meshes/ are made from the two STEP files
│   ├── worlds/sentrysight.sdf.in world: ground, pad, wind, tracker
│   ├── src/                      Gazebo plugin: runs the firmware core, motors, radio, signal, logging
│   ├── scripts/                  run_sim.py, pilot.py, analyze.py, campaign.py
│   ├── config/                   scenarios.yaml (all settings), bridge.yaml (ROS 2 topics)
│   ├── launch/sim.launch.py
│   └── tools/                    STEP to mesh, model writer
│
└── results/                      made by the first run: reports, CSV files, logs
```

`firmware/` and `sentrysight_sim/` must stay side by side: the simulation compiles the firmware's code.

Outside this folder the setup creates only two things, both inside Podman:

| Name | What | Remove with |
|---|---|---|
| `localhost/sentrysight-sim:latest` | your `spray-sim:gz` image plus PX4 | `podman rmi localhost/sentrysight-sim:latest` |
| `sentrysight_build` (volume) | the compiled simulation | `podman volume rm sentrysight_build` |

Your existing images, containers and colcon workspace stay as they are.
