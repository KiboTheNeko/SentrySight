# SentrySight tracker firmware (Teensy 4.1)

Points the CPE710 at a drone using RTK position, signal strength and a Kalman filter, with a
1 kHz PID loop on each axis. Tested in simulation only. It has not run on a real Teensy yet.

## Open and upload

1. In VS Code install the extension **PlatformIO IDE**, then restart VS Code.
2. Unzip this project. Choose **File > Open Folder** and pick the `firmware` folder (the one with `platformio.ini`).
3. Wait for the first download of the Teensy tools. Linux also needs PJRC's `00-teensy.rules` file for USB access.
4. Click the tick in the bottom bar to build. Connect the Teensy by USB and click the arrow to upload.
   If it does not start, press the white button on the Teensy once.
5. Click the plug icon for the serial monitor and type `help`.

## Wiring

**The Teensy's pins take 3.3 V only.** Measure the TX voltage of the HM30 and the other modules before connecting them.
All grounds are common. Power the Teensy from 5 V on VIN. Cut the VIN/VUSB trace if USB is connected at the same time.

| Part | Teensy pin |
|---|---|
| Pan driver STEP, DIR | 2, 3 |
| Tilt driver STEP, DIR | 4, 5 |
| Both drivers EN | 6 (add 10 kOhm to 3.3 V, so the motors stay off during reset) |
| TMC2209 PDN_UART, shared | 16 directly, 17 through 1 kOhm |
| TMC2209 address | pan: MS1, MS2 low. tilt: MS1 high, MS2 low |
| HM30 ground unit UART (115200) | its TX to 7, its RX to 8 |
| LG290P UART (460800) | its TX to 15, its RX to 14 |
| Sensor bus: SCK, MISO, MOSI | 27, 1, 26 |
| Chip selects: gyro, pan encoder, second pan encoder, tilt encoder | 28, 29, 30, 31 |
| W5500: SCK, MISO, MOSI, CS | 13, 12, 11, 10 |
| Start/stop button to ground | 21 |

Run the AS5048A boards from 3.3 V. The TMC2209s run at 1.55 A, so give them heatsinks and moving air.

## Drone settings (ArduPilot)

- RTK rover on the drone with fix type 6, and `EK3_SRC1_POSZ = 3` so that height comes from GPS and not the barometer.
- The tracker asks for position at 10 Hz itself and sends the RTK corrections up the link as `GPS_RTCM_DATA`.

## First start

Do this with the panel free to move and nobody near it. The button or `stop` turns the motors off.

1. Measure the GNSS antenna position from the point where the axes cross and enter it in `lib/tracker_core/src/tc_config.h` (`gnssAntenna`).
2. Motors off, cable centred, panel level by eye: `sethome`.
3. `test` moves each axis 5 degrees and says which sign in `src/board.h` to flip. Repeat until it says PASS.
4. `gnss setup` once.
5. Start the signal strength feed (next section). Stand the drone on the pad, 6 m away or more, and type `start`.
   It finds level (55 s), waits for the base survey, averages the pad position (30 s) and sweeps for north (75 s).
   Take off when it says TRACK.

`start stored` skips all that if the mast has not moved. `status` shows everything, `log` prints CSV.

## Signal strength needs a computer on the network

I found no documented SNMP value for the CPE710's signal strength. The way that others use is SSH, which the Teensy cannot run. So a small
computer on the same network (a laptop or a Raspberry Pi) runs `tools/rssi_bridge.py`. It reads the
CPE710 over SSH and sends each reading to the tracker at 192.168.0.50. Try it first with `--dry-run`:
the script follows another project's code for the CPE220/CPE510 and has not been tried on a CPE710.
Without a feed the tracker still follows GPS, but `start` cannot find north. Use `north P B` instead.

## How it works

| File in `lib/tracker_core/src` | Job |
|---|---|
| `tc_config.h` | every setting |
| `tc_estimator` | clock sync, then a Kalman filter for position, speed and acceleration |
| `tc_signal` | a Kalman filter on signal strength: learns errors in north, tilt and delay, and steers alone if telemetry stops |
| `tc_planner` | looks 2.5 s ahead: overhead passes, flips, cable unwinding |
| `tc_axis` | PID with gyro damping and rate feed-forward |
| `tc_calib` | level fit and north sweep |
| `tc_tracker` | puts it together. No hardware calls, so Webots can use it as it is |

**Delay.** SkyLock tried to learn the telemetry delay from signal strength and stayed 70 ms wrong. Here the tracker
asks the autopilot for its clock (MAVLink TIMESYNC) and works out the age of every fix. This assumes both directions
take equally long. If they do not, half the difference stays as an error, and signal strength removes only a little of it.

**Gains.** `tools/tune_gains.py` repeats SkyLock's axis model. Pan keeps 12 / 30 / 0.034. Tilt changes from
15 / 45 / 0.013 to 25 / 75 / 0.010 because your new CAD halves the tilt inertia: gain margin 14 dB, phase margin 66 degrees.

## Simulation

`pio run -e sim -t exec` flies 96 simulated flights in about half a minute (needs g++). Results are in `sim/results.txt`.
`pio run -e checks -t exec` runs the 38 unit checks. The wind load is the CAD hand estimate, the signal
model is a simple beam plus fading, and the drone is not a full flight model. In-beam time counts every
large turn of the head (flip or unwind), which costs 1.5 to 2 s.
