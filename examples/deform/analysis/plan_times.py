#!/usr/bin/env python3
"""T-070: planning time per step, from the logs of lockstep runs.

In lockstep the simulator publishes the robot state and then waits.  The plan's
wall time is the time from that state to the first message of the planner's
answer.  Includes message handling (below 1 ms) and depends on the load of the
machine during the run.  The first plan of a run is left out (start-up).

Usage: plan_times.py <run_dir> ... [--jobs 8]
"""
import argparse
import glob
import multiprocessing as mp
import os.path as op
import re
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import analyze_run  # noqa: F401,E402  (lcmtypes path)
import lcm  # noqa: E402


def times(d):
    start, out = None, []
    for e in lcm.EventLog(glob.glob(op.join(d, "simlog-*"))[0], "r"):
        if e.channel == "FRANKA_STATE_SIMULATION_LOCKSTEP":
            start = e.timestamp
        elif e.channel == "TETRAHEDRA" and start is not None:
            out.append((e.timestamp - start) * 1e-3)
            start = None
    config = re.search(r"parameters/([^/]+)/", open(op.join(d, "run_info.txt")).read()
                       .split("c3_args:")[1]).group(1)
    return config, np.array(out[1:])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("runs", nargs="+")
    p.add_argument("--jobs", type=int, default=8)
    a = p.parse_args()
    found = {}
    with mp.Pool(a.jobs) as pool:
        for config, t in pool.imap(times, a.runs):
            found.setdefault(config, []).append(t)
    print("planning time [ms]: runs, plans | median (range of the runs' medians) | 95 %, max |"
          " share over 250 ms")
    for config, ts in [*found.items(), ("all", sum(found.values(), []))]:
        x, m = np.concatenate(ts), [np.median(t) for t in ts]
        print(f"{config:34s} {len(ts):3d} {len(x):6d} | {np.median(x):5.0f} ({min(m):.0f} to"
              f" {max(m):.0f}) | {np.quantile(x, .95):5.0f} {x.max():5.0f} |"
              f" {100 * np.mean(x > 250):.1f} %")


if __name__ == "__main__":
    main()
