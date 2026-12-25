#!/usr/bin/env python3
"""Reads the CPE710's signal strength over SSH and sends it to the tracker.

Run this on any computer on the same network as the CPE710 and the tracker. It keeps one SSH
session open, so it is much faster than logging in for every reading. Turn SSH on first in the
CPE710 web page (Management > SSH Server). ssh asks for the CPE710 password.

  python3 rssi_bridge.py --user admin                 CPE710 is the client
  python3 rssi_bridge.py --user admin --mode ap       CPE710 is the access point
  python3 rssi_bridge.py --dry-run                    only print, send nothing
"""
import argparse, re, socket, subprocess, time

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("--cpe", default="192.168.0.254"); p.add_argument("--user", default="admin")
p.add_argument("--tracker", default="192.168.0.50"); p.add_argument("--port", type=int, default=14600)
p.add_argument("--iface", default="ath0"); p.add_argument("--mode", choices=["client", "ap"], default="client")
p.add_argument("--dry-run", action="store_true")
a = p.parse_args()


def parse(line, state):
    """Return dBm, or None if this line holds no reading."""
    if a.mode == "client":
        m = re.search(r"Signal level[:=]\s*(-?\d+)", line)
        return int(m.group(1)) if m else None
    c = line.split()
    if c and c[0].upper() == "ADDR":
        state["col"] = c.index("RSSI") if "RSSI" in c else None
    elif state.get("col") is not None and len(c) > state["col"] and re.match(r"([0-9a-f]{2}:){5}", line.strip(), re.I):
        return int(c[state["col"]]) - 95          # this column counts dB above a -95 dBm noise floor
    return None


show = f"iwconfig {a.iface}" if a.mode == "client" else f"wlanconfig {a.iface} list sta"
remote = f"while true; do {show}; usleep 100000 2>/dev/null || sleep 1; done"
ssh = ["ssh", "-oHostKeyAlgorithms=+ssh-rsa", "-oKexAlgorithms=+diffie-hellman-group14-sha1,diffie-hellman-group1-sha1",
       "-oServerAliveInterval=2", "-oServerAliveCountMax=2", f"{a.user}@{a.cpe}", remote]
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
while True:
    state, n, t0 = {}, 0, time.time()
    with subprocess.Popen(ssh, stdout=subprocess.PIPE, text=True, errors="replace") as proc:
        for line in proc.stdout:
            v = parse(line, state)
            if v is None or not -120 < v < 0:
                continue
            if not a.dry_run:
                sock.sendto(f"RSSI {v}".encode(), (a.tracker, a.port))
            n += 1
            if time.time() - t0 > 2:
                print(f"{v} dBm, {n / (time.time() - t0):.1f} readings a second", flush=True); n, t0 = 0, time.time()
    print("connection closed, trying again in 2 s", flush=True); time.sleep(2)
