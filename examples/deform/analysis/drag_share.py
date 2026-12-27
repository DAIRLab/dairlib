#!/usr/bin/env python3
"""T-087: where does the tool work, over the dough or beside it, and what does it do there?

Per group and phase, means per run over the logged intervals in which the tip is at the dough
(nearest particle closer than radius + 2 mm at the end): horizontal tool travel, dough shift,
fall of T^2 [mm^2] and growth of the footprint (product of the extents) [cm^2], split by "over" (dough within r/2 of the tip's vertical axis and below its centre at the
start of the interval) and "beside".

Usage: drag_share.py "label=<run_dir> <run_dir> ..." [...]  [--jobs 20]
"""
import argparse
import glob
import multiprocessing as mp
import os.path as op
import re
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
from prediction_check import tip_radius  # noqa: E402
from skin_cost_study import at, lcm, lcmt_c3_state, lcmt_material_points, sd, sr  # noqa: E402

PHASES = ((0.25, 5), (5, 20))


def measure(job):
    label, d = job
    config = sr.describe(d)[2]
    name = sr.TARGETS[re.sub(r"_(surf|nv).*", "", config)]
    target = sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, name + ".obj")))
    r, ee, times, frames = tip_radius(d), {}, [], []
    for e in lcm.EventLog(glob.glob(op.join(d, "simlog-*"))[0], "r"):
        if e.channel == "C3_ACTUAL":
            m = lcmt_c3_state.decode(e.data)
            ee[m.utime * 1e-6] = np.array(m.state[:3])
        elif e.channel == "MPM_POINT_POSITIONS":
            m = lcmt_material_points.decode(e.data)
            times.append(m.utime * 1e-6)
            frames.append(np.array(m.points, float))
            if times[-1] > PHASES[-1][1] + 0.5:
                break
    times, rows, last = np.array(times), [], None
    for t in sorted(ee):
        if t < times[0] or t > min(times[-1], PHASES[-1][1] + 0.3):
            continue
        P = at(times, frames, t)
        touch = np.linalg.norm(P - ee[t], axis=1).min() < r + 0.002
        now = (t, ee[t], P, 1e6 * target.particle_distance(P), np.prod(np.ptp(P[:, :2], axis=0)) * 1e4)
        if last and touch:
            p0, Q = last[1], last[2]
            over = ((np.linalg.norm((Q - p0)[:, :2], axis=1) < r / 2) & (Q[:, 2] < p0[2])).any()
            step = ee[t] - p0
            rows.append([last[0], over, 1e3 * np.linalg.norm(step[:2]), 1e3 * np.linalg.norm((P - Q).mean(0)[:2]),
                         last[3] - now[3], now[4] - last[4]])
        last = now
    return label, np.array(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("groups", nargs="+")
    ap.add_argument("--jobs", type=int, default=20)
    a = ap.parse_args()
    jobs = [(g.split("=")[0], d) for g in a.groups for d in g.split("=", 1)[1].split()]
    with mp.Pool(a.jobs) as pool:
        out = pool.map(measure, jobs, chunksize=1)
    for label in dict.fromkeys(l for l, _ in jobs):
        first = [r[0, 1] for l, r in out if l == label]
        print(f"{label:9s} first contact over the dough in {int(sum(first))} of {len(first)} runs")
    for label in dict.fromkeys(l for l, _ in jobs):
        R = [r for l, r in out if l == label]
        for lo, hi in PHASES:
            for over in (1, 0):
                A = np.vstack([r[(r[:, 0] >= lo) & (r[:, 0] < hi) & (r[:, 1] == over)] for r in R])
                s = np.r_[len(A), A[:, 2:].sum(0)] / len(R)
                print(f"{label:9s} {lo:>4}-{hi:<2} s {'over  ' if over else 'beside'}: {s[0]:5.1f} steps, travel {s[1]:6.1f} mm, "
                      f"dough shift {s[2]:5.1f} mm, T^2 falls {s[3]:7.1f}, footprint grows {s[4]:6.1f} cm^2")


if __name__ == "__main__":
    main()
