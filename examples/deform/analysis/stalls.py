#!/usr/bin/env python3
"""T-084: time that the EE spends in contact mode without doing anything.

A stall is a stretch of contact mode of at least --min seconds in which the EE
stays within --radius of where it was at the start of the stretch.  Reported:
stalled seconds per run and per phase, and the longest stall of each run.

Usage: stalls.py <run_dir> ... [--min 1.0] [--radius 0.003] [--jobs 6]
"""
import argparse
import glob
import multiprocessing as mp
import os.path as op
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
from skin_cost_study import lcm, lcmt_c3_state, lcmt_sampling_c3_debug  # noqa: E402

PHASES = ((0, 5), (5, 10), (10, 20), (20, 60))


def stalls(job):
    d, shortest, radius = job
    ee, mode = {}, {}
    for e in lcm.EventLog(glob.glob(op.join(d, "simlog-*"))[0], "r"):
        if e.channel == "C3_ACTUAL":
            m = lcmt_c3_state.decode(e.data)
            ee[m.utime] = np.array(m.state[:3])
        elif e.channel == "ELASTOPLASTIC_SC3_DEBUG":
            m = lcmt_sampling_c3_debug.decode(e.data)
            mode[m.utime] = bool(m.is_c3_mode)
    us = sorted(set(ee) & set(mode))
    out, i = [], 0
    while i < len(us):
        j = i
        while (j + 1 < len(us) and mode[us[i]] and mode[us[j + 1]]
               and np.linalg.norm(ee[us[j + 1]] - ee[us[i]]) < radius):
            j += 1
        if 1e-6 * (us[j] - us[i]) >= shortest:
            out.append((1e-6 * us[i], 1e-6 * us[j]))
            i = j
        i += 1
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--min", type=float, default=1.0)
    ap.add_argument("--radius", type=float, default=0.003)
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--each", action="store_true", help="also list each run")
    a = ap.parse_args()
    with mp.Pool(a.jobs) as pool:
        S = pool.map(stalls, [(r, a.min, a.radius) for r in a.runs])
    per = np.array([[sum(max(0, min(e, hi) - max(s, lo)) for s, e in x) for lo, hi in PHASES] for x in S])
    for (lo, hi), v in zip(PHASES, per.T):
        print(f"{lo:2d} to {hi:2d} s: stalled {v.mean():5.2f} s per run (max {v.max():.1f})")
    print(f"all: {per.sum(1).mean():.1f} s per run; longest stall {np.mean([max([e - s for s, e in x], default=0) for x in S]):.1f} s in the mean")
    if a.each:
        for r, x in zip(a.runs, S):
            print(r[-15:], " ".join(f"{s:.1f}-{e:.1f}" for s, e in x))


if __name__ == "__main__":
    main()
