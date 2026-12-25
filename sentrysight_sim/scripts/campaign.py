#!/usr/bin/env python3
"""Runs many flights and puts the results in one table.

    campaign.py                                  every scenario, seeds 1 2 3
    campaign.py --only orbit link_cut --seeds 1  a short check
    campaign.py --jobs 2                         two at a time (each needs about two processor cores)
    campaign.py --collect                        no new flights, only rebuild the table

Writes campaign.csv and campaign.md into --out, beside the folders of the single flights.
"""
import argparse
import csv
import json
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from queue import Queue

import yaml

from run_sim import HERE, share

COLUMNS = [("in beam %", "pointing", "in_beam_pct", 1), ("error p95 deg", "pointing", "error_p95_deg", 2),
           ("signal mean dBm", "connection", "signal_mean_dbm", 1), ("signal p5 dBm", "connection", "signal_p05_dbm", 1),
           ("link ok %", "connection", "link_available_pct", 1), ("lag ms", "response", "tracking_lag_ms", 0),
           ("delay error ms", "response", "telemetry_delay_error_ms", 0), ("back in beam mean s", "response", "back_in_beam_mean_s", 2),
           ("longest s", "response", "back_in_beam_max_s", 2), ("in beam during cut %", "response", "in_beam_during_cut_pct", 1),
           ("after cut s", "response", "on_target_after_link_back_s", 2), ("large turns", "drive", "large_moves", 0),
           ("lost steps", "drive", "lost_steps", 0)]


def collect(out, names):
    runs = []
    for f in sorted(out.glob("*_seed*/summary.json")):
        s = json.loads(f.read_text())
        if s.get("scenario") in names:
            runs.append(s)
    runs.sort(key=lambda s: (names.index(s["scenario"]), s["seed"]))
    with open(out / "campaign.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["scenario", "seed", "failure"] + [c[0] for c in COLUMNS])
        for s in runs:
            w.writerow([s["scenario"], s["seed"], s.get("failure") or ""] +
                       [s[g].get(k) if s.get(g) else None for _, g, k, _ in COLUMNS])
    md = ["# SentrySight simulation results", "", "Average over the seeds of each scenario; the worst single flight is in brackets for time in beam.", "",
          "| scenario | flights | " + " | ".join(c[0] for c in COLUMNS) + " |", "|---" * (len(COLUMNS) + 2) + "|"]
    for n in names:
        done = [s for s in runs if s["scenario"] == n and s.get("pointing") and not s.get("failure")]
        total = [s for s in runs if s["scenario"] == n]
        if not done:
            continue
        row = [n, f"{len(done)}/{len(total)}"]
        for _, g, k, digits in COLUMNS:
            v = [s[g][k] for s in done if s[g].get(k) is not None]
            cell = f"{sum(v) / len(v):.{digits}f}" if v else ""
            row.append(cell + (f" ({min(v):.1f})" if k == "in_beam_pct" and len(v) > 1 else ""))
        md.append("| " + " | ".join(row) + " |")
    steps = [s for s in runs if s.get("steps")]
    if steps:
        md += ["", "## The drive alone: one jump of the target", "", "| axis | jump | 90 % of the way | within 0.5 deg |", "|---|---|---|---|"]
        seen = set()
        for x in steps[0]["steps"]:
            if (x["axis"], round(x["step_deg"])) in seen:
                continue
            seen.add((x["axis"], round(x["step_deg"])))
            md.append(f"| {x['axis']} | {x['step_deg']:.0f} deg | {x['to_90pct_s'] or 0:.2f} s | {x['settled_s'] or 0:.2f} s |")
    bad = [s for s in runs if s.get("failure")]
    if bad:
        md += ["", "## Flights that did not finish", ""] + [f"- {s['scenario']}, seed {s['seed']}: {s['failure']}" for s in bad]
    (out / "campaign.md").write_text("\n".join(md) + "\n")
    print("\n".join(md))
    print("\ntable:", out / "campaign.md")
    return 1 if bad else 0


def main():
    every = yaml.safe_load((share() / "config" / "scenarios.yaml").read_text())["scenarios"]
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--only", nargs="+", choices=list(every), default=list(every))
    a.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3])
    a.add_argument("--jobs", type=int, default=1)
    a.add_argument("--first-instance", type=int, default=0)
    a.add_argument("--out", default="sentrysight_results")
    a.add_argument("--collect", action="store_true")
    o = a.parse_args()
    out = Path(o.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    if not o.collect:
        free = Queue()
        for i in range(o.jobs):
            free.put(o.first_instance + i)
        todo = [(n, s) for n in o.only for s in (o.seeds[:1] if every[n]["flight"] == "none" else o.seeds)]

        def one(job):
            n, s = job
            i, t = free.get(), time.time()
            r = subprocess.run([sys.executable, str(HERE / "run_sim.py"), "--scenario", n, "--seed", str(s), "--instance", str(i), "--out", str(out)],
                               capture_output=True, text=True)
            free.put(i)
            tail = [x for x in (r.stdout + r.stderr).splitlines() if "in beam" in x or "FAILED" in x or "settled" in x]
            print(f"{n} seed {s}: {'ok' if r.returncode == 0 else 'FAILED'} in {time.time() - t:.0f} s  {tail[0].strip() if tail else ''}", flush=True)

        with ThreadPoolExecutor(o.jobs) as pool:
            list(pool.map(one, todo))
    sys.exit(collect(out, list(every)))


if __name__ == "__main__":
    main()
