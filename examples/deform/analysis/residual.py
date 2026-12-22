#!/usr/bin/env python3
"""What is left of the shape error at the end of a run?

Per run: T^2 [mm^2] split into its two terms (target surface not reached by
dough; dough outside the target), the xy offset of the dough's centroid from
the target's, T after the best rigid xy shift (and the shift), and which
target regions are missing dough: top, sides (by direction) and the overhang
of the particles past each side of the target box [mm].

Usage: residual.py <run_dir> [...]   (scored by score_runs.py first)
"""
import argparse
import json
import glob
import multiprocessing as mp
import os.path as op
import sys

import numpy as np
from scipy.optimize import minimize
from scipy.spatial import cKDTree

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import score_runs as sr  # noqa: E402
import shape_distance as sd  # noqa: E402
import shape_metrics as sm  # noqa: E402


def run(d):
    s = json.load(open(op.join(d, "score.json")))
    t = sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, s["target"] + ".obj")))
    P = sm.particle_frames(glob.glob(op.join(d, "simlog-*"))[0], [-1])[-1][1]
    T2 = 1e6 * t.particle_distance(P)
    dist, _ = cKDTree(P).query(t.points)
    reach = 1e6 * np.average(dist ** 2, weights=t.weights)
    vol = np.einsum("ij,ij->i", t.tris[:, 0], np.cross(t.tris[:, 1], t.tris[:, 2])) / 6
    c = (vol[:, None] * t.tris.sum(1) / 4).sum(0) / vol.sum()
    off = 1e3 * (P.mean(0) - c)[:2]
    f = lambda u: 1e6 * t.particle_distance(P + [1e-3 * u[0], 1e-3 * u[1], 0])
    best = min((minimize(f, x0, method="Nelder-Mead", options=dict(maxiter=40, xatol=.2, fatol=.1))
                for x0 in ([0, 0], list(-off))), key=lambda r: r.fun)
    over = 1e3 * np.r_[t.lo[:2] - np.percentile(P[:, :2], 1, axis=0),
                       np.percentile(P[:, :2], 99, axis=0) - t.hi[:2]]
    return s, T2, reach, off, best, over


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    a = ap.parse_args()
    with mp.Pool(min(10, len(a.runs))) as pool:
        for s, T2, reach, off, best, over in pool.imap(run, a.runs):
            print(f"{op.basename(s['run'])} {s['exp']:6}{s['config'] or s['target']:25} T {T2**.5:5.2f} | T^2 {T2:5.1f} = "
                  f"unreached {reach:5.1f} + outside {T2-reach:5.1f} | centroid off {off[0]:5.1f},{off[1]:5.1f} | best shift "
                  f"{best.x[0]:5.1f},{best.x[1]:5.1f} -> T {best.fun**.5:5.2f} | past box -x,-y,+x,+y {np.round(over, 1)}")


if __name__ == "__main__":
    main()
