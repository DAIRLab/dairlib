#!/usr/bin/env python3
"""T-070: visits, share of the time in contact mode, and fall of T^2 [mm^2], per phase of
the run (mean over the runs).  The runs must have been scored (score.json).

Usage: visits.py <run_dir> ... [--jobs 6]
"""
import argparse
import glob
import json
import multiprocessing as mp
import os.path as op
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
from skin_cost_study import lcm, lcmt_sampling_c3_debug  # noqa: E402

PHASES = ((0, 5), (5, 10), (10, 20), (20, 60))


def visits(d):
    m = []
    for e in lcm.EventLog(glob.glob(op.join(d, "simlog-*"))[0], "r"):
        if e.channel == "ELASTOPLASTIC_SC3_DEBUG":
            x = lcmt_sampling_c3_debug.decode(e.data)
            m.append((x.utime * 1e-6, bool(x.is_c3_mode)))
    t, c = np.array([a for a, _ in m]), np.array([b for _, b in m])
    s, out = json.load(open(op.join(d, "score.json"))), []
    T2 = lambda q: np.interp(q, s["t"], s["T"]) ** 2
    for lo, hi in PHASES:
        k = (t >= lo) & (t < hi)
        out.append([np.sum(c[1:] & ~c[:-1] & k[1:]), c[k].mean(), T2(max(lo, s["t"][0])) - T2(hi)])
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args()
    with mp.Pool(a.jobs) as pool:
        R = np.array(pool.map(visits, a.runs), float).mean(0)
    for (lo, hi), (n, share, drop) in zip(PHASES, R):
        print(f"{lo:2d} to {hi:2d} s: {n:5.1f} visits, contact mode {share:.2f}, "
              f"{share * (hi - lo) / n:.2f} s per visit, T^2 falls by {drop:.1f} mm^2")


if __name__ == "__main__":
    main()
