#!/usr/bin/env python3
"""Flies the PX4 drone. Used by run_sim.py, or by hand in a second terminal:

    python3 pilot.py keyboard            fly it yourself
    python3 pilot.py orbit --seed 3      one of the automatic flights

Positions are metres east, north, up from the ground under the tracker. Everything is paced by the
drone's own clock, so a slow computer changes nothing but the waiting time.
"""
import argparse
import math
import os
import random
import select
import socket
import sys
import time

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil  # noqa: E402

M = mavutil.mavlink
RATE = 20.0


class Drone:
    def __init__(self, pad, instance=0):
        self.system = instance + 1                      # PX4 numbers its drones from 1
        self.pad = pad                                  # east, north, up of the take-off point
        self.link = mavutil.mavlink_connection(f"udpin:127.0.0.1:{14540 + instance}", source_system=245, source_component=190)
        self.p, self.v, self.t = None, (0, 0, 0), 0.0
        self.armed, self.mode = False, 0
        self.beat = 0.0
        self.said = {}
        self.stick = None                               # MANUAL_CONTROL to stream, once sticks() was called

    def pump(self, timeout=2.0):
        """Waits for the next position. False if PX4 went quiet."""
        end = time.time() + timeout
        while time.time() < end:
            if time.time() - self.beat > 1:
                self.beat = time.time()
                self.link.mav.heartbeat_send(M.MAV_TYPE_ONBOARD_CONTROLLER, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            if self.stick:                              # never stop, or PX4 calls the joystick lost
                self.link.mav.manual_control_send(self.system, *self.stick, 0)
            m = self.link.recv_match(blocking=True, timeout=0.2)
            if m is None:
                continue
            k = m.get_type()
            if k == "HEARTBEAT" and m.autopilot == M.MAV_AUTOPILOT_PX4:
                self.armed = bool(m.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
                self.mode = (m.custom_mode >> 16) & 0xFF
            elif k == "STATUSTEXT":
                if m.text not in self.said:
                    self.said[m.text] = 1
                    print("  PX4:", m.text, flush=True)
            elif k == "LOCAL_POSITION_NED":
                t = m.time_boot_ms * 1e-3
                self.p = (m.y + self.pad[0], m.x + self.pad[1], -m.z + self.pad[2])
                self.v = (m.vy, m.vx, -m.vz)
                if t - self.t >= 0.9 / RATE:
                    self.t = t
                    return True
        return False

    def command(self, cmd, *a):
        a = list(a) + [0] * (7 - len(a))
        self.link.mav.command_long_send(self.system, 1, cmd, 0, *a)

    def velocity(self, v, yaw=None, yaw_rate=0.0):
        mask = 0b010111000111 if yaw is None else 0b100111000111       # velocity, and yaw rate or yaw
        self.link.mav.set_position_target_local_ned_send(
            0, self.system, 1, M.MAV_FRAME_LOCAL_NED, mask, 0, 0, 0, v[1], v[0], -v[2], 0, 0, 0, yaw or 0.0, yaw_rate)

    def sticks(self, x, y, z, r):
        """Joystick input, each -1..1. z = 0 holds the height."""
        self.stick = int(1000 * x), int(1000 * y), int(500 + 500 * z), int(1000 * r)

    def connect(self, wait=60):
        end = time.time() + wait
        self.link.wait_heartbeat(timeout=wait)
        self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, M.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 1e6 / 50)
        while not self.pump() or self.p is None:
            if time.time() > end:
                raise RuntimeError("PX4 sends no position")

    def take_control(self, wait=90):
        """Offboard mode and motors on. Repeats until PX4 is ready to fly."""
        start = last = self.t
        while not (self.armed and self.mode == 6):
            if not self.pump():
                raise RuntimeError("lost PX4")
            self.velocity((0, 0, 0), yaw=0.0)
            if self.t - last > 1.0:
                last = self.t
                if self.mode != 6:
                    self.command(M.MAV_CMD_DO_SET_MODE, 1, 6)
                else:
                    self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            if self.t - start > wait:
                raise RuntimeError("PX4 refuses to arm: see px4.log")

    def go(self, to, speed, hold=0.0, accel=2.5, near=1.0, limit=240):
        """Straight line to a point, slowing down before it."""
        held, start, last = 0.0, self.t, self.t
        while True:
            if not self.pump():
                raise RuntimeError("lost PX4")
            dt, last = self.t - last, self.t
            e = [to[i] - self.p[i] for i in range(3)]
            d = math.sqrt(sum(x * x for x in e))
            s = min(speed, math.sqrt(2 * accel * d) * 0.8, 1.2 * d)
            v = [x / d * s for x in e] if d > 0.05 else [0, 0, 0]
            v[2] = max(-3.0, min(5.0, v[2]))
            self.velocity(v, yaw=0.0)
            if d < near:
                held += dt
                if held >= hold:
                    return
            if self.t - start > limit:
                raise RuntimeError(f"did not reach {to}")

    def circle(self, radius, height, speed, seconds, centre=(0, 0)):
        end = self.t + seconds
        while self.t < end:
            if not self.pump():
                raise RuntimeError("lost PX4")
            x, y = self.p[0] - centre[0], self.p[1] - centre[1]
            r, a = math.hypot(x, y), math.atan2(y, x)
            inward = max(-3, min(3, 0.6 * (radius - r)))
            along = speed
            # steer towards where the circle goes next, so that the turn does not drift outwards
            a += speed / radius * 0.35
            v = (inward * math.cos(a) - along * math.sin(a), inward * math.sin(a) + along * math.cos(a),
                 max(-2, min(2, height - self.p[2])))
            self.velocity(v, yaw=0.0)

    def land(self, limit=90):
        start = last = self.t
        self.command(M.MAV_CMD_NAV_LAND, 0, 0, 0, float("nan"), float("nan"), float("nan"), float("nan"))
        while self.armed:
            if not self.pump():
                return
            if self.t - last > 2 and self.mode != 4:
                last = self.t
                self.command(M.MAV_CMD_DO_SET_MODE, 1, 4, 6)
            if self.t - start > limit:
                raise RuntimeError("landing took too long")


def fly(d, flight, seed, roof=0.0, axis_height=1.84):
    rng = random.Random(seed)
    top, pad = roof + axis_height, d.pad
    over = (pad[0], pad[1], max(top, pad[2]) + 10)
    d.take_control()
    d.go(over, 3, 2)
    if flight == "mission":                               # same kind of flight as firmware/sim
        d.go((rng.uniform(-2, 2), rng.uniform(-2, 2), top + 25), 8, 8)
        for _ in range(4):
            b, r = rng.uniform(-math.pi, math.pi), rng.uniform(30, 150)
            d.go((r * math.cos(b), r * math.sin(b), top + rng.uniform(10, 60)), rng.uniform(8, 14), 1, near=2)
        passes(d, rng, 1, 12, top)
    elif flight == "orbit":
        d.go((60, 0, top + 30), 10, 0, near=3)
        d.circle(60, top + 30, 10, 90)
    elif flight == "overhead":
        passes(d, rng, 6, 14, top)
    elif flight == "long_range":
        b = rng.uniform(-math.pi, math.pi)
        d.go((800 * math.cos(b), 800 * math.sin(b), top + 100), 14, 5, near=3)
    d.go(over, 12, 2)
    d.go((pad[0], pad[1], pad[2] + 1.5), 1.5, 1)
    d.land()


def passes(d, rng, n, speed, top):
    """Straight across, a few metres beside the point exactly overhead."""
    for _ in range(n):
        b, off, h = rng.uniform(-math.pi, math.pi), rng.uniform(-6, 6), top + rng.uniform(20, 40)
        for s in (1, -1):
            d.go((s * 70 * math.cos(b) - off * math.sin(b), s * 70 * math.sin(b) + off * math.cos(b), h), speed, 0, near=3)


KEYS = """
  t take off     w s forward / back      a d left / right     SPACE let go of the sticks
  g land         r f up / down           q e turn             c cut the telemetry radio for 5 s
  x quit (land first)
  HOLD a key to move. Release it and the drone brakes and holds its position (PX4 Position mode).
"""
# key: (stick, deflection). MANUAL_CONTROL: x forward, y right, z climb, r turn right.
STICKS = {"w": ("x", 1), "s": ("x", -1), "d": ("y", 1), "a": ("y", -1), "r": ("z", 1), "f": ("z", -1), "e": ("r", 1), "q": ("r", -1)}
# A terminal reports no key release: a stick stays out this long after the last repeat. Must exceed the
# keyboard's auto-repeat delay (usually 0.6 s or less), or the drone stutters when a key is first held.
RELEASE = 0.7


def keyboard(d, status_port, command_port):
    import termios
    import tty
    print(KEYS)
    say = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    held, shown, asked, control = {}, 0.0, 0.0, False
    try:
        tty.setcbreak(fd)
        d.sticks(0, 0, 0, 0)                                # PX4 refuses Position mode without a joystick
        while d.pump():
            keys = os.read(fd, 1024).decode(errors="ignore").lower() if select.select([fd], [], [], 0)[0] else ""
            for k in keys:                                  # all of them, or auto-repeat piles up and lags
                if k in STICKS:
                    held[STICKS[k][0]] = (STICKS[k][1], time.monotonic() + RELEASE)
                elif k == " ":
                    held.clear()
                elif k == "c":
                    say.sendto(b"cut 5", ("127.0.0.1", command_port))
                elif k == "t" and not d.armed:
                    d.sticks(0, 0, 0, 0)
                    d.take_control()
                    d.go((d.p[0], d.p[1], d.p[2] + 6), 2, 0.5)
                    control = True
                    held.clear()
                elif k == "g" and d.armed:
                    control = False
                    d.sticks(0, 0, 0, 0)
                    d.land()
                elif k == "x":
                    return
            s = {a: v for a, (v, until) in held.items() if time.monotonic() < until}
            if control and d.armed:
                d.sticks(s.get("x", 0), s.get("y", 0), s.get("z", 0), s.get("r", 0))
                if d.mode != 3 and d.t - asked > 1.0:       # 3 = Position; needs sticks arriving first
                    asked = d.t
                    d.command(M.MAV_CMD_DO_SET_MODE, 1, 3)
            if d.t - shown > 0.25:
                shown = d.t
                st = latest_status(status_port)
                flying = "POSITION" if d.mode == 3 else "takeoff/land"
                print("\r\033[K" + (f"{st['mode']:<11} signal {st['signal']:6.1f} dBm  error {st['error']:5.2f} deg  "
                                    f"{'IN BEAM' if st['in_beam'] else 'outside'}  range {st['range']:5.0f} m  "
                                    f"{flying if d.armed else 'on ground'}  {math.hypot(*d.v[:2]):4.1f} m/s  {st['note'][:40]}"
                                    if st else "waiting for the tracker"), end="", flush=True)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print()


_status = {"sock": None, "last": None}


def latest_status(port):
    """Newest status line from the tracker, as a dict. None until the first one arrives."""
    import json
    if _status["sock"] is None:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("127.0.0.1", port))
        s.setblocking(False)
        _status["sock"] = s
    while True:
        try:
            _status["last"] = json.loads(_status["sock"].recv(2048))
        except BlockingIOError:
            return _status["last"]


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("flight", choices=["keyboard", "mission", "orbit", "overhead", "long_range"])
    a.add_argument("--seed", type=int, default=1)
    a.add_argument("--pad", type=float, nargs=3, default=[12, 8, 0.04], metavar=("EAST", "NORTH", "UP"),
                   help="take-off point; run_sim.py prints it")
    a.add_argument("--roof", type=float, default=0.0)
    a.add_argument("--instance", type=int, default=0)
    o = a.parse_args()
    drone = Drone(o.pad, o.instance)
    drone.connect()
    if o.flight == "keyboard":
        keyboard(drone, 14800 + 10 * o.instance, 14801 + 10 * o.instance)
    else:
        fly(drone, o.flight, o.seed, o.roof)
