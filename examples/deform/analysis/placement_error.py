#!/usr/bin/env python3
"""T-069: is the final error T misplacement or shape?

Per group and target, means over the runs at a few times: T, T after the
horizontal shift of the dough that lowers it most (what is left is shape), and
the length of that shift [mm].  Reads runs that score_runs.py has scored.

Usage (from /home/bibit/logs/2026):
  placement_error.py "E-341:friction x0.5," E-337 [--starts 0,2,4,6,8] [--times 0.5,30,59.9]
A group is an experiment, or an experiment and a text in its notes.
"""
import argparse
import glob
import json
import multiprocessing as mp
import os.path as op
import re
import sys

import numpy as np
from scipy.optimize import minimize

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import score_runs as sr  # noqa: E402
import shape_distance as sd  # noqa: E402
import shape_metrics as sm  # noqa: E402


def run(job):
    d, target, times = job
    mesh = sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, target + ".obj")))
    center = (mesh.lo + mesh.hi)[:2] / 2
    T = lambda P: 1e3 * float(np.sqrt(mesh.particle_distance(P)))
    out = []
    for _, P in sm.particle_frames(glob.glob(op.join(d, "simlog-*"))[0], times):
        starts = [np.zeros(2), center - P[:, :2].mean(0)]
        best = min((minimize(lambda v: T(P + np.r_[v, 0]), x, method="Nelder-Mead",
                             options=dict(xatol=2e-4, fatol=0.01, maxiter=60, initial_simplex=[
                                 x, x + [.003, 0], x + [0, .003]])) for x in starts),
                   key=lambda r: r.fun)
        out.append((T(P), best.fun, 1e3 * np.linalg.norm(best.x)))
    return target, np.array(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("groups", nargs="+")
    ap.add_argument("--starts", help="only these starting conditions")
    ap.add_argument("--times", default="0.5,30,59.9")
    ap.add_argument("--jobs", type=int, default=10)
    x = ap.parse_args()
    times = [float(t) for t in x.times.split(",")]
    starts = x.starts and x.starts.split(",")
    scores = [(op.dirname(f), json.load(open(f))) for f in sorted(glob.glob("12_[23]*_26/*/score.json"))]
    for g in x.groups:
        exp, _, text = g.partition(":")
        jobs = []
        for d, s in scores:
            m = re.search(r"\bstart (\d+),", s["note"])
            if (s["exp"] == exp and text in s["note"] and s["t_end"] >= 59
                    and (not starts or m and m.group(1) in starts)):
                jobs.append((d, s["target"], times))
        with mp.Pool(x.jobs) as p:
            res = p.map(run, jobs, chunksize=1)
        for t in sorted({r[0] for r in res}):
            A = np.array([r[1] for r in res if r[0] == t])
            print(f"{g} {t}, {len(A)} runs, at {x.times} s")
            for i, name in enumerate(["T", "T shifted", "shift"]):
                print(f"  {name:10s}", np.round(A[:, :, i].mean(0), 2))


if __name__ == "__main__":
    main()
