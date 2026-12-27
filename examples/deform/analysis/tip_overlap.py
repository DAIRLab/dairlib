#!/usr/bin/env python3
"""T-087: does the tip push the dough or sink into it?

At every planning step at which the tip is at the dough (nearest particle closer than its radius
+ 2 mm): how deep the deepest particle is inside the sphere [mm], and how many are deeper than
3 mm.  Also the dough's centroid shift per run in the first 5 s, and the tool's travel in contact.

Usage: tip_overlap.py "label=<run_dir> <run_dir> ..." [...]  [--jobs 10]
"""
import argparse
import glob
import multiprocessing as mp
import os.path as op
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
from prediction_check import tip_radius  # noqa: E402
from skin_cost_study import at, lcm, lcmt_c3_state, lcmt_material_points  # noqa: E402


def measure(job):
    label, d = job
    r, ee, times, frames = tip_radius(d), {}, [], []
    for e in lcm.EventLog(glob.glob(op.join(d, "simlog-*"))[0], "r"):
        if e.channel == "C3_ACTUAL":
            m = lcmt_c3_state.decode(e.data)
            ee[m.utime * 1e-6] = np.array(m.state[:3])
        elif e.channel == "MPM_POINT_POSITIONS":
            m = lcmt_material_points.decode(e.data)
            times.append(m.utime * 1e-6)
            frames.append(np.array(m.points, float))
    times, rows, last = np.array(times), [], None
    for t in sorted(ee):
        if t < times[0] or t > times[-1]:
            continue
        P = at(times, frames, t)
        s = np.linalg.norm(P - ee[t], axis=1)
        touch = s.min() < r + 0.002
        travel = np.linalg.norm(ee[t] - last[0])if last and last[1] and touch else 0
        move = np.linalg.norm((P - last[2]).mean(0)[:2]) if last and last[1] and touch else 0
        rows.append([t, touch, 1e3 * (r - s.min()), (s < r - 0.003).sum(), 1e3 * travel, 1e3 * move])
        last = (ee[t], touch, P)
    return label, np.array(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("groups", nargs="+")
    ap.add_argument("--jobs", type=int, default=10)
    a = ap.parse_args()
    jobs = [(g.split("=")[0], d) for g in a.groups for d in g.split("=", 1)[1].split()]
    with mp.Pool(a.jobs) as pool:
        out = pool.map(measure, jobs, chunksize=1)
    for label in dict.fromkeys(l for l, _ in jobs):
        R = [r for l, r in out if l == label]
        for lo, hi in ((0, 5), (5, 20), (20, 61)):
            A = np.vstack([r[(r[:, 0] >= lo) & (r[:, 0] < hi) & (r[:, 1] > 0)] for r in R])
            q = np.percentile(A[:, 2], [50, 90, 100])
            print(f"{label:12s} {lo:2d}-{hi} s, {len(R)} runs, {len(A)/len(R):5.1f} steps in contact: depth inside "
                  f"median {q[0]:5.1f}, 90% {q[1]:5.1f}, max {q[2]:5.1f} mm; particles > 3 mm inside {A[:, 3].mean():5.1f}; "
                  f"per run tool travel {A[:, 4].sum()/len(R):6.1f}, dough shift {A[:, 5].sum()/len(R):5.1f} mm")


if __name__ == "__main__":
    main()
