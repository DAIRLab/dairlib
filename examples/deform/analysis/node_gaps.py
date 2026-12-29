#!/usr/bin/env python3
"""T-093: how often do an upper and a lower node of the reduced model coincide?

For each target of a sequence: share of the controller's states in which some
pair (the support directions that differ only in the sign of z) is closer than
--gap, and the smallest distance [mm].

Usage: node_gaps.py <run_dir> [...] [--gap 3]   (after score_sequence.py)
"""
import argparse
import glob
import json
import multiprocessing as mp
import os.path as op
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
from skin_cost_study import lcm, lcmt_c3_state  # noqa: E402


def gaps(run):
    """Times [s] and the smallest distance of a pair [mm]."""
    t, d = [], []
    for e in lcm.EventLog(glob.glob(op.join(run, "simlog-*"))[0], "r"):
        if e.channel == "C3_ACTUAL":
            m = lcmt_c3_state.decode(e.data)
            x = np.array(m.state[3:27]).reshape(8, 3)
            t.append(m.utime * 1e-6)
            d.append(1e3 * np.linalg.norm(x[:4] - x[4:], axis=1).min())
    return np.array(t), np.array(d)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--gap", type=float, default=3.0)
    a = ap.parse_args()
    runs = [r.rstrip("/") for r in a.runs]
    with mp.Pool(min(8, len(runs))) as pool:
        for run, (t, d) in zip(runs, pool.map(gaps, runs, chunksize=1)):
            s = json.load(open(op.join(run, "score_sequence.json")))
            ends = [p["start"] for p in s["phases"][1:]] + [np.inf]
            out = []
            for p, end in zip(s["phases"], ends):
                x = d[(t >= p["start"]) & (t < end)]
                out.append(f"{p['target'][:6]} {100 * np.mean(x < a.gap):5.1f}%"
                           f" min {x.min():4.1f} T {p['Tf']:5.2f}")
            print(s["exp"], run[-15:], " | ".join(out))


if __name__ == "__main__":
    main()
