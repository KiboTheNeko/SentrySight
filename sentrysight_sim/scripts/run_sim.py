#!/usr/bin/env python3
"""One simulated flight from start to report.

    run_sim.py --scenario orbit                      automatic flight, no window
    run_sim.py --scenario orbit --gui true           the same with the Gazebo window
    run_sim.py --scenario mission --fly keyboard --gui true     you fly
    run_sim.py --scenario mission --fly qgc --gui true          you fly with QGroundControl, Ctrl-C ends it

Starts Gazebo and PX4, waits until the tracker is ready, flies, lands, stops everything and calls analyze.py.
Results: OUT/<scenario>_seed<N>/ with flight.csv, events.csv, summary.json, report.md, report.png and the logs.
"""
import argparse
import json
import math
import os
import random
import shutil
import signal
import socket
import string
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))


def share():
    """models/, worlds/ and config/: beside scripts/ in the source tree, or in the installed share folder."""
    for p in (HERE.parent, HERE.parent.parent / "share" / "sentrysight_sim"):
        if (p / "worlds" / "sentrysight.sdf.in").exists():
            return p
    sys.exit("cannot find the worlds folder next to " + str(HERE))


def plugin_dir():
    tries = [HERE] + [p / "install/sentrysight_sim/lib/sentrysight_sim" for p in HERE.parents]
    tries += [Path(p) / "lib/sentrysight_sim" for p in os.environ.get("AMENT_PREFIX_PATH", "").split(":") if p]
    for p in tries:
        if (p / "libSentrySightTracker.so").exists():
            return p
    sys.exit("libSentrySightTracker.so not found. Build first: colcon build --packages-select sentrysight_sim")


def load(name):
    every = yaml.safe_load((share() / "config" / "scenarios.yaml").read_text())
    if name not in every["scenarios"]:
        sys.exit(f"no scenario '{name}'. There are: {', '.join(every['scenarios'])}")
    s = dict(every["defaults"])
    s.update(every["scenarios"][name])
    return s


def make_world(sc, seed, out, ports):
    """Draws the installation the tracker does not know about, and writes world.sdf."""
    r = random.Random(1000 + seed)
    lean, about, yaw = math.radians(r.uniform(0, 2)), r.uniform(-math.pi, math.pi), r.uniform(-math.pi, math.pi)
    roof = sc["roof"]
    b, d = r.uniform(-math.pi, math.pi), r.uniform(8 + roof, 30)
    pad = (d * math.cos(b), d * math.sin(b), 0.0)
    wdir = r.uniform(-math.pi, math.pi)
    p = {k: sc[k] for k in ("stored", "stored_north_error_deg", "stored_tilt_error_deg", "delay_down", "delay_up", "jitter", "assumed_delay",
                            "timesync", "rtk", "cut_at", "cut_for", "beam_az_deg", "beam_el_deg", "antenna_gain_dbi", "freq_mhz", "tx_power_dbm",
                            "drone_gain_dbi", "losses_db", "fading_db", "min_signal_dbm", "signal_works", "wind")}
    p.update(ports)
    p.update(seed=seed, tilt_zero_deg=round(r.uniform(-3, 3), 3), beam_skew_deg=round(r.gauss(0, 0.2), 3), wind_dir_deg=round(math.degrees(wdir), 1),
             wind_gain=1.2 if roof else 1.0, start_pan_deg=round(r.uniform(-170, 170), 1), start_tilt_deg=round(r.uniform(0, 40), 1),
             log_dir=str(out), autostart=sc["flight"] != "none")
    xml = lambda v: str(v).lower() if isinstance(v, bool) else str(v)
    building = "" if not roof else f"""
    <model name="building"><static>true</static><pose>0 0 {roof / 2} 0 0 0</pose><link name="link">
      <collision name="c"><geometry><box><size>8 8 {roof}</size></box></geometry></collision>
      <visual name="v"><geometry><box><size>8 8 {roof}</size></box></geometry>
        <material><ambient>.7 .65 .6 1</ambient><diffuse>.75 .7 .64 1</diffuse></material></visual>
    </link></model>"""
    values = dict(rtf=1.0, update_rate=1000, wind_x=round(sc["wind"] * math.cos(wdir), 3), wind_y=round(sc["wind"] * math.sin(wdir), 3),
                  pad_x=round(pad[0], 3), pad_y=round(pad[1], 3), pad_z=0, roof=building, axis_z=roof + sc["axis_height"],
                  lean_roll=round(lean * math.cos(about), 6), lean_pitch=round(lean * math.sin(about), 6), mast_yaw=round(yaw, 6),
                  plugin="\n".join(f"        <{k}>{xml(v)}</{k}>" for k, v in p.items()))
    world = out / "world.sdf"
    world.write_text(string.Template((share() / "worlds" / "sentrysight.sdf.in").read_text()).substitute(values))
    return world, (round(pad[0], 3), round(pad[1], 3), 0.04)


class Session:
    def __init__(self, out, instance):
        self.out, self.instance, self.running = out, instance, []

    def start(self, name, cmd, env, cwd=None):
        log = open(self.out / f"{name}.log", "w")
        p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, env=env, cwd=cwd, start_new_session=True)
        self.running.append((name, p))
        return p

    def stop(self):
        """Ends only the programs that this run started."""
        signal.signal(signal.SIGINT, signal.SIG_IGN)           # a second Ctrl-C must not leave Gazebo behind
        for sig, wait in ((signal.SIGINT, 6), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
            left = [p for _, p in self.running if p.poll() is None]
            for p in left:
                try:
                    os.killpg(p.pid, sig)
                except ProcessLookupError:
                    pass
            end = time.time() + wait
            while time.time() < end and any(p.poll() is None for p in left):
                time.sleep(0.1)
        self.running = []

    def check(self):
        for name, p in self.running:
            if name != "gui" and p.poll() is not None:
                raise RuntimeError(f"{name} stopped by itself (code {p.returncode}): see {self.out / (name + '.log')}")


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--scenario", default="orbit")
    a.add_argument("--seed", type=int, default=1, help="changes the installation, the weather, the noise and the route")
    a.add_argument("--fly", choices=["auto", "keyboard", "qgc"], default="auto")
    a.add_argument("--gui", type=lambda s: s.lower() in ("1", "true", "yes"), default=False)
    a.add_argument("--out", default="sentrysight_results")
    a.add_argument("--px4", default=os.environ.get("PX4_DIR", "/opt/PX4-Autopilot"))
    a.add_argument("--instance", type=int, default=0, help="0 to 9; lets several runs share one computer")
    a.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", help="override a scenario value, e.g. --set wind=8")
    o = a.parse_args()

    sc = load(o.scenario)
    for kv in o.set:
        k, v = kv.split("=", 1)
        if k not in sc:
            sys.exit(f"unknown setting {k}")
        sc[k] = yaml.safe_load(v)
    out = Path(o.out).resolve() / f"{o.scenario}_seed{o.seed}"
    if out.exists() and any(out.iterdir()):
        if not (out / "world.sdf").exists():
            sys.exit(f"{out} exists and was not made by this program: choose another --out")
        shutil.rmtree(out)
    out.mkdir(parents=True, exist_ok=True)

    n = o.instance
    ports = dict(px4_port=14590 + 10 * n, link_port=14591 + 10 * n, status_port=14800 + 10 * n, command_port=14801 + 10 * n)
    ports["drone_model"] = f"x500_{n}"
    world, pad = make_world(sc, o.seed, out, ports)
    models = f"{share()}/models"
    px4 = Path(o.px4)
    build = next((px4 / "build" / b for b in ("px4_sitl_sentrysight", "px4_sitl_default") if (px4 / "build" / b / "bin" / "px4").exists()), None)
    bench = sc["flight"] == "none"
    if build is None and not bench:
        sys.exit(f"no PX4 build in {px4}. Set PX4_DIR or --px4")

    env = dict(os.environ, GZ_PARTITION=f"sentrysight_{n}", GZ_IP="127.0.0.1", PYTHONUNBUFFERED="1")
    gzm = px4 / "Tools/simulation/gz"
    env["GZ_SIM_RESOURCE_PATH"] = ":".join([models, f"{gzm}/models", f"{gzm}/worlds", os.environ.get("GZ_SIM_RESOURCE_PATH", "")])
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = f"{plugin_dir()}:{os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')}"

    s = Session(out, n)
    status = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    status.bind(("127.0.0.1", ports["status_port"]))
    status.settimeout(1.0)
    say = lambda text: status.sendto(text.encode(), ("127.0.0.1", ports["command_port"]))
    last = {}

    def tracker(patience=60):
        """Next status line of the tracker."""
        end = time.time() + patience
        while time.time() < end:
            s.check()
            try:
                last.update(json.loads(status.recv(2048)))
                return last
            except socket.timeout:
                pass
        raise RuntimeError("the tracker is silent: see gazebo.log")

    def drain():
        status.setblocking(False)
        try:
            while True:
                last.update(json.loads(status.recv(2048)))
        except BlockingIOError:
            pass
        status.settimeout(1.0)
        return last

    code, failure, wall, work = 0, None, time.time(), None
    try:
        print(f"[{o.scenario}, seed {o.seed}] {sc['about']}", flush=True)
        s.start("gazebo", ["gz", "sim", "-r", "-s", "-v", "3", str(world)], env)
        if o.gui:
            s.start("gui", ["gz", "sim", "-g"], env)
        tracker()
        if bench:
            step_test(tracker, say)
        else:
            e = dict(env, PX4_GZ_STANDALONE="1", PX4_SYS_AUTOSTART="4001", PX4_SIM_MODEL="gz_x500", PX4_GZ_WORLD="sentrysight",
                     PX4_GZ_MODELS=f"{gzm}/models", PX4_GZ_WORLDS=str(out), PX4_GZ_NO_FOLLOW="1",
                     PX4_GZ_MODEL_POSE=f"{pad[0]},{pad[1]},{pad[2]},0,0,0", HEADLESS="1")
            e.update({f"PX4_PARAM_{k}": str(v) for k, v in dict(
                NAV_DLL_ACT=0, NAV_RCL_ACT=0, COM_RC_IN_MODE=4 if o.fly == "auto" else 1, MPC_XY_VEL_MAX=16, MPC_Z_VEL_MAX_UP=5, MPC_Z_VEL_MAX_DN=3,
                COM_DISARM_PRFLT=-1,
                SENS_GPS0_DELAY=0,      # Gazebo's GPS has no delay; with the default 110 ms PX4 puts the drone 1 m ahead at 10 m/s
                ).items()})
            if o.fly == "keyboard":                 # full stick on a key: 8 m/s, turning 60 deg/s
                e.update(PX4_PARAM_MPC_VEL_MANUAL="8", PX4_PARAM_MPC_MAN_Y_MAX="60")
            # PX4 makes symbolic links in its folder, which some external drives cannot hold.
            work = Path(tempfile.mkdtemp(prefix="sentrysight_px4_"))
            s.start("px4", [str(build / "bin/px4"), "-i", str(n), "-d", str(build / "etc")], e, cwd=work)
            radio_on(s, build, n, ports, e, out, work)
            print(f"  take-off point: {pad[0]} {pad[1]} {pad[2]} (east north up)", flush=True)
            shown = ""
            while not (last.get("mode") == "TRACK" and last["in_beam"]):
                st = tracker()
                if f"{st['mode']}: {st['note']}" != shown:
                    shown = f"{st['mode']}: {st['note']}"
                    print(f"  {st['t']:6.1f} s  {shown}", flush=True)
                if st["mode"] == "FAULT" or st["t"] > 500:
                    raise RuntimeError("the tracker did not get ready")
            if o.fly == "qgc":
                print("  ready. Fly with QGroundControl; Ctrl-C here ends the run.", flush=True)
                try:
                    while True:
                        tracker()
                except KeyboardInterrupt:
                    pass
            else:
                import pilot
                d = pilot.Drone(pad, n)
                d.connect()
                if o.fly == "keyboard":
                    status.close()
                    pilot.keyboard(d, ports["status_port"], ports["command_port"])
                else:
                    pilot.fly(d, sc["flight"], o.seed, sc["roof"], sc["axis_height"])
                    st, t0 = drain(), last["t"]
                    while tracker()["t"] < t0 + 2:
                        pass
                    print(f"  landed after {last['t']:.0f} s of simulated time, {time.time() - wall:.0f} s real", flush=True)
    except (RuntimeError, OSError) as x:
        failure, code = str(x), 1
        print("  FAILED:", x, file=sys.stderr, flush=True)
    except KeyboardInterrupt:
        failure, code = "stopped by hand", 130
    finally:
        s.stop()
        if work:
            for i, log in enumerate(sorted(work.glob("log/**/*.ulg"))):
                shutil.copy(log, out / f"px4_flight{i or ''}.ulg")
            shutil.rmtree(work, ignore_errors=True)
    (out / "run.json").write_text(json.dumps(dict(
        scenario=o.scenario, seed=o.seed, fly=o.fly, settings=sc, pad=pad, failure=failure, simulated_s=last.get("t"), real_s=round(time.time() - wall, 1)), indent=1))
    r = subprocess.run([sys.executable, str(HERE / "analyze.py"), str(out)])
    sys.exit(code or r.returncode)


def radio_on(s, build, n, ports, env, out, work):
    """Adds the tracker's own MAVLink port to PX4, at the speed of the real radio (115200 baud)."""
    cmd = [str(build / "bin/px4-mavlink"), "--instance", str(n), "start", "-x", "-u", str(ports["px4_port"]), "-r", "11520",
           "-m", "custom", "-t", "127.0.0.1", "-o", str(ports["link_port"])]
    for _ in range(60):
        time.sleep(1)
        s.check()
        if "Startup script returned successfully" in (out / "px4.log").read_text(errors="replace"):
            r = subprocess.run(cmd, env=env, capture_output=True, text=True, cwd=work)
            if r.returncode == 0:
                return
            raise RuntimeError("PX4 did not open the tracker's telemetry port: " + r.stdout + r.stderr)
    raise RuntimeError("PX4 did not start: see px4.log")


def step_test(tracker, say):
    """Both axes jump by known angles while nothing else happens."""
    say("goto 0 20")
    t = tracker()["t"]
    while tracker()["t"] < t + 6:
        pass
    for pan, tilt in ((5, 25), (0, 20), (30, 50), (0, 20), (90, 80), (0, 20)):
        say(f"goto {pan} {tilt}")
        t = tracker()["t"]
        while tracker()["t"] < t + 4.5:
            pass


if __name__ == "__main__":
    main()
