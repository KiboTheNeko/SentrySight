#!/usr/bin/env python3
"""Turns the log of one run into numbers and pictures:  analyze.py RESULTS/orbit_seed1

Writes summary.json, report.md and report.png beside flight.csv. Every number is measured against
Gazebo's true positions, not against what the tracker believes.
"""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

BLUE, ORANGE, INK, MUTED, GRID, SHADE = "#257de0", "#f47230", "#191919", "#666666", "#e4e4e4", "#ececec"


def read(run):
    with open(run / "flight.csv") as f:
        head = f.readline().strip().split(",")
        rows = [r for r in (line.strip().split(",") for line in f) if len(r) == len(head)]
    col = {}
    for i, h in enumerate(head):
        col[h] = np.array([r[i] for r in rows]) if h == "mode" else np.array([float(r[i]) for r in rows])
    with open(run / "events.csv") as f:
        ev = [(float(r["t"]), r["event"], r["detail"]) for r in csv.DictReader(f)]
    return col, ev


def spells(t, bad):
    """(start, end) of every stretch where bad is true."""
    out, i = [], 0
    n = len(t)
    while i < n:
        if bad[i]:
            j = i
            while j + 1 < n and bad[j + 1]:
                j += 1
            out.append((float(t[i]), float(t[min(j + 1, n - 1)])))
            i = j + 1
        else:
            i += 1
    return out


def ray(pan, tilt):
    p, e = np.radians(pan), np.radians(tilt)
    return np.stack([-np.sin(p) * np.cos(e), np.cos(p) * np.cos(e), np.sin(e)], 1)


def tracking_lag(c, use):
    """Time shift that best lays the antenna's motion over the drone's motion, ms. Needs a moving target."""
    t = c["t"]
    los, ant = ray(c["los_pan_deg"], c["los_tilt_deg"]), ray(c["pan_deg"], c["tilt_deg"])
    dt = np.gradient(t)
    rate = np.degrees(np.linalg.norm(np.gradient(los, axis=0), axis=1) / dt)
    ok = use & (rate > 3) & (c["pointing_err_deg"] < 6)
    if ok.sum() < 200:
        return None
    # A steady offset (beam skew, calibration, dither) is not lag: compare along the direction of motion only.
    move = np.gradient(los, axis=0) / dt[:, None]
    err = np.einsum("ij,ij->i", ant - los, move)
    speed2 = np.einsum("ij,ij->i", move, move)
    return float(-1000 * np.sum(err[ok]) / np.sum(speed2[ok]))


def flight_numbers(c, ev, run):
    air = c["airborne"] > 0
    out = {}
    if not air.any():
        return None
    t = c["t"]
    out["airborne_s"] = float(np.sum(air) * 0.05)
    starts = [e[0] for e in ev if e[1] == "start"]
    ready = [e[0] for e in ev if e[1] == "mode" and e[2].startswith("TRACK")]
    out["ready_after_s"] = ready[0] - starts[0] if starts and ready else None
    linked = air & (c["link_cut"] == 0)

    s = c["signal_dbm"][air]
    out["connection"] = dict(
        signal_mean_dbm=float(s.mean()), signal_p05_dbm=float(np.percentile(s, 5)), signal_min_dbm=float(s.min()),
        link_available_pct=float(100 * c["link_ok"][air].mean()), beam_loss_mean_db=float(c["beam_loss_db"][air].mean()),
        beam_loss_p95_db=float(np.percentile(c["beam_loss_db"][air], 95)), range_max_m=float(c["range_m"][air].max()))
    e = c["pointing_err_deg"][linked]
    out["pointing"] = dict(
        in_beam_pct=float(100 * c["in_beam"][linked].mean()), error_mean_deg=float(e.mean()), error_median_deg=float(np.median(e)),
        error_p95_deg=float(np.percentile(e, 95)), error_max_deg=float(e.max()),
        north_error_end_deg=float(abs(c["north_err_deg"][air][-1])), tilt_error_end_deg=float(abs(c["tilt_err_deg"][air][-1])))

    away = [(a, b) for a, b in spells(t, air & (c["in_beam"] == 0) & (c["link_cut"] == 0)) if b - a >= 0.1]
    d = np.array([b - a for a, b in away])
    fresh = linked & (c["telemetry_age_s"] < 1)
    back = []
    for t0 in (e_[0] for e_ in ev if e_[1] == "link_back"):
        later = np.where((t >= t0) & (c["in_beam"] > 0) & (c["mode"] == "TRACK"))[0]
        if len(later):
            back.append(float(t[later[0]] - t0))
    cut = air & (c["link_cut"] > 0)
    out["response"] = dict(
        tracking_lag_ms=tracking_lag(c, linked),
        telemetry_delay_true_ms=float(1000 * c["delay_true_s"][fresh].mean()) if fresh.any() else None,
        telemetry_delay_estimate_ms=float(1000 * c["delay_est_s"][fresh].mean()) if fresh.any() else None,
        telemetry_delay_error_ms=float(1000 * np.abs(c["delay_est_s"] - c["delay_true_s"])[fresh].mean()) if fresh.any() else None,
        left_beam_count=len(away), back_in_beam_mean_s=float(d.mean()) if len(d) else 0.0, back_in_beam_max_s=float(d.max()) if len(d) else 0.0,
        in_beam_during_cut_pct=float(100 * c["in_beam"][cut].mean()) if cut.any() else None,
        error_max_during_cut_deg=float(c["pointing_err_deg"][cut].max()) if cut.any() else None,
        on_target_after_link_back_s=max(back) if back else None)
    out["drive"] = dict(large_moves=int(c["large_moves"][air][-1] - c["large_moves"][air][0]),
                        lost_steps=int((c["slips_pan"] + c["slips_tilt"])[air][-1] - (c["slips_pan"] + c["slips_tilt"])[air][0]),
                        loop_error_pan_rms_deg=float(np.sqrt(np.mean(c["pan_loop_err_deg"][air] ** 2))),
                        loop_error_tilt_rms_deg=float(np.sqrt(np.mean(c["tilt_loop_err_deg"][air] ** 2))))
    out["drone_position_error_mean_m"] = float(c["gps_err_m"][air].mean())
    return out


def step_numbers(c, ev):
    """Every 'goto' of the bench test: time to 90 % of the way and time until it stays within half a degree."""
    marks = [(e[0], [float(x) for x in e[2].split()[1:3]]) for e in ev if e[1] == "command" and e[2].startswith("goto")]
    out = []
    for i in range(1, len(marks)):
        t0, to = marks[i]
        t1 = marks[i + 1][0] if i + 1 < len(marks) else c["t"][-1]
        w = (c["t"] >= t0) & (c["t"] < t1)
        for k, ax in enumerate(("pan", "tilt")):
            y, a, b = c[ax + "_deg"][w], marks[i - 1][1][k], to[k]
            tt = c["t"][w] - t0
            if abs(b - a) < 1 or len(y) < 10:
                continue
            f = (y - a) / (b - a)
            off = np.where(np.abs(y - b) > 0.5)[0]
            out.append(dict(axis=ax, step_deg=abs(b - a), to_90pct_s=float(tt[np.argmax(f >= 0.9)]) if (f >= .9).any() else None,
                            settled_s=float(tt[min(off[-1] + 1, len(tt) - 1)]) if len(off) and off[-1] + 1 < len(tt) else None,
                            overshoot_deg=float(max(0, (f.max() - 1) * abs(b - a)))))
    return out


def style(ax, title):
    ax.set_title(title, loc="left", fontsize=10, color=INK)
    ax.grid(True, color=GRID, lw=0.6)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bbbbbb")
    ax.tick_params(colors=MUTED, labelsize=8)


def draw(c, ev, run, name, limit):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = c["t"]
    air = c["airborne"] > 0
    if not air.any():
        fig, axes = plt.subplots(2, 1, figsize=(9, 5.5), sharex=True, layout="constrained")
        w = t > [e[0] for e in ev if e[1] == "command"][0] if any(e[1] == "command" for e in ev) else t > 0
        for ax, k in zip(axes, ("pan", "tilt")):
            style(ax, f"{k.title()} axis, degrees")
            ax.plot(t[w], c[k + "_deg"][w], color=BLUE, lw=2)
            for e in ev:
                if e[1] == "command":
                    ax.axvline(e[0], color=GRID, lw=1.2)
        axes[1].set_xlabel("simulated time, s (thin lines: new target given)", fontsize=8, color=MUTED)
    else:
        w = (t >= t[air][0] - 3) & (t <= t[air][-1] + 1)
        x = t[w] - t[air][0]
        fig = plt.figure(figsize=(12, 7.5), layout="constrained")
        g = fig.add_gridspec(3, 3)
        a1 = fig.add_subplot(g[0, :2]); a2 = fig.add_subplot(g[1, :2], sharex=a1); a3 = fig.add_subplot(g[2, :2], sharex=a1)
        a4 = fig.add_subplot(g[:2, 2]); a5 = fig.add_subplot(g[2, 2])
        style(a1, "Signal strength at the CPE710, dBm")
        a1.plot(x, c["signal_dbm"][w], color=BLUE, lw=1.4)
        a1.axhline(limit, color=MUTED, lw=1, ls=(0, (4, 3)))
        a1.text(x[0], limit + 1, f"link limit {limit:g} dBm", fontsize=8, color=MUTED)
        style(a2, "Pointing error, degrees (dashed: narrow half-beam, 3.5)")
        a2.plot(x, np.minimum(c["pointing_err_deg"][w], 20), color=BLUE, lw=1.4)
        a2.axhline(3.5, color=MUTED, lw=1, ls=(0, (4, 3)))
        a2.set_ylim(0, min(20.5, max(5, c["pointing_err_deg"][w].max() * 1.1)))
        style(a3, "Telemetry delay, ms")
        ok = c["telemetry_age_s"][w] < 1
        a3.plot(x, np.where(ok, 1000 * c["delay_true_s"][w], np.nan), color=BLUE, lw=1.2, label="true")
        a3.plot(x, np.where(ok, 1000 * c["delay_est_s"][w], np.nan), color=ORANGE, lw=1.4, label="tracker's estimate")
        a3.legend(fontsize=8, frameon=False, loc="upper right", ncol=2, labelcolor=MUTED)
        a3.set_ylim(bottom=0)
        a3.set_xlabel("seconds after take-off", fontsize=8, color=MUTED)
        for b, e in spells(t, c["link_cut"] > 0):
            for ax in (a1, a2, a3):
                ax.axvspan(b - t[air][0], e - t[air][0], color=SHADE, lw=0)
            a1.text(b - t[air][0], a1.get_ylim()[1], " telemetry cut", fontsize=8, color=MUTED, va="top")
        style(a4, "Flight path from above, m")
        a4.plot(c["x"][air], c["y"][air], color=BLUE, lw=1.6)
        a4.plot(0, 0, marker="^", ms=9, color=INK)
        a4.annotate("tracker", (0, 0), textcoords="offset points", xytext=(8, -10), fontsize=8, color=INK)
        a4.set_aspect("equal", adjustable="datalim")
        style(a5, "Share of flight time below this pointing error, %")
        e = np.sort(c["pointing_err_deg"][air & (c["link_cut"] == 0)])
        a5.plot(e, 100 * np.arange(1, len(e) + 1) / len(e), color=BLUE, lw=2)
        a5.axvline(3.5, color=MUTED, lw=1, ls=(0, (4, 3)))
        a5.set_xlim(0, 10); a5.set_ylim(0, 101)
        a5.set_xlabel("pointing error, degrees", fontsize=8, color=MUTED)
    fig.suptitle(name, x=0.01, ha="left", fontsize=12, color=INK)
    fig.savefig(run / "report.png", dpi=110, facecolor="white")
    plt.close(fig)


def f(x, unit="", digits=1):
    return "not measured" if x is None else f"{x:.{digits}f}{unit}"


def main(path):
    run = Path(path)
    info = json.loads((run / "run.json").read_text()) if (run / "run.json").exists() else {}
    name = f"{info.get('scenario', run.name)}, seed {info.get('seed', '?')}"
    try:
        c, ev = read(run)
    except FileNotFoundError:
        print("  no log: the simulation never started")
        return 1
    if not len(c["t"]):
        print("  the log is empty")
        return 1
    s = dict(scenario=info.get("scenario"), seed=info.get("seed"), failure=info.get("failure"))
    md = [f"# {name}", "", info.get("settings", {}).get("about", ""), ""]
    if info.get("failure"):
        md += [f"**This run did not finish: {info['failure']}**", ""]
    fl = flight_numbers(c, ev, run)
    if fl:
        s.update(fl)
        k, p, r, d = fl["connection"], fl["pointing"], fl["response"], fl["drive"]
        md += ["| Connection strength | |", "|---|---|",
               f"| Mean signal | {f(k['signal_mean_dbm'], ' dBm')} |", f"| Weakest 5 % of the time below | {f(k['signal_p05_dbm'], ' dBm')} |",
               f"| Weakest moment | {f(k['signal_min_dbm'], ' dBm')} |", f"| Link above its limit | {f(k['link_available_pct'], ' % of flight')} |",
               f"| Lost by not pointing exactly, mean | {f(k['beam_loss_mean_db'], ' dB', 2)} |", f"| Farthest distance | {f(k['range_max_m'], ' m', 0)} |", "",
               "| Pointing | |", "|---|---|", f"| Drone inside the half-power beam | {f(p['in_beam_pct'], ' %')} |",
               f"| Error, median / 95 % / worst | {f(p['error_median_deg'], '', 2)} / {f(p['error_p95_deg'], '', 2)} / {f(p['error_max_deg'], ' deg', 1)} |", "",
               "| Response time | |", "|---|---|", f"| Antenna behind the drone's motion | {f(r['tracking_lag_ms'], ' ms', 0)} |",
               f"| Telemetry delay, true / estimated | {f(r['telemetry_delay_true_ms'], '', 0)} / {f(r['telemetry_delay_estimate_ms'], ' ms', 0)} |",
               f"| Times the drone left the beam | {r['left_beam_count']} |",
               f"| Time to get it back, mean / longest | {f(r['back_in_beam_mean_s'], '', 2)} / {f(r['back_in_beam_max_s'], ' s', 2)} |"]
        if r["in_beam_during_cut_pct"] is not None:
            md += [f"| In beam while telemetry was cut | {f(r['in_beam_during_cut_pct'], ' %')} |",
                   f"| On target after telemetry came back | {f(r['on_target_after_link_back_s'], ' s', 2)} |"]
        md += [f"| Ready to track after switching on | {f(fl['ready_after_s'], ' s', 0)} |", "", "| Drive | |", "|---|---|",
               f"| Large turns of the head | {d['large_moves']} |", f"| Lost motor steps | {d['lost_steps']} |", ""]
        print(f"  in beam {p['in_beam_pct']:.1f} %, error p95 {p['error_p95_deg']:.2f} deg, signal {k['signal_mean_dbm']:.1f} dBm, "
              f"lag {f(r['tracking_lag_ms'], ' ms', 0)}, lost steps {d['lost_steps']}")
    else:
        st = step_numbers(c, ev)
        if st:
            s["steps"] = st
            md += ["| Axis | Step | 90 % of the way | Within 0.5 deg | Overshoot |", "|---|---|---|---|---|"]
            md += [f"| {x['axis']} | {x['step_deg']:.0f} deg | {f(x['to_90pct_s'], ' s', 2)} | {f(x['settled_s'], ' s', 2)} | {f(x['overshoot_deg'], ' deg', 2)} |" for x in st]
            for x in st:
                print(f"  {x['axis']:<5}{x['step_deg']:4.0f} deg: settled in {f(x['settled_s'], ' s', 2)}, overshoot {x['overshoot_deg']:.2f} deg")
        elif not s["failure"]:
            s["failure"] = "the drone never took off"
    draw(c, ev, run, name, info.get("settings", {}).get("min_signal_dbm", -75))
    md += ["![Report](report.png)", ""]
    (run / "report.md").write_text("\n".join(md))
    (run / "summary.json").write_text(json.dumps(s, indent=1))
    print("  report:", run / "report.md")
    return 1 if s["failure"] else 0


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    sys.exit(main(sys.argv[1]))
