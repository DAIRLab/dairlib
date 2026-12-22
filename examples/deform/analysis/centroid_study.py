#!/usr/bin/env python3
"""T-075: is the dough on the target before it is carved?

Per config, averaged over the runs, at a few times: the offset of the dough's
centroid (particle mean) from the centroid of the target's volume, T, T of the
same dough shifted onto the target's centroid, and the fraction of particles
beyond each side of the target.

Usage: centroid_study.py <run_dir> ... [--times 0.5 3 5 10 20 40] [--jobs 4]
"""
import argparse
import glob
import multiprocessing as mp
import os.path as op
import re
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import score_runs as sr  # noqa: E402
import shape_distance as sd  # noqa: E402
import shape_metrics as sm  # noqa: E402


def centroid(tris):
    v = np.einsum("ij,ij->i", tris[:, 0], np.cross(tris[:, 1], tris[:, 2])) / 6
    return (tris.sum(1) / 4 * v[:, None]).sum(0) / v.sum()


def offsets(job):
    run, times = job
    config = sr.describe(run)[2]
    name = sr.TARGETS[re.sub(r"_(surf|nv).*", "", config)]
    target = sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, name + ".obj")))
    c, rows = centroid(target.tris), []
    rms = lambda P: 1e3 * np.sqrt(target.particle_distance(P))
    for t, P in sm.particle_frames(glob.glob(op.join(run, "simlog-*"))[0], [*times, -1]):
        e = P.mean(0) - c
        out = [(P[:, 0] < target.lo[0]).mean(), (P[:, 0] > target.hi[0]).mean(),
               (P[:, 1] < target.lo[1]).mean(), (P[:, 1] > target.hi[1]).mean()]
        rows.append([t, *(1e3 * e), rms(P), rms(P - np.r_[e[:2], 0]), *out])
    return config, np.array(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--times", type=float, nargs="+", default=[0.5, 3, 5, 10, 20, 40])
    ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args()
    with mp.Pool(min(a.jobs, len(a.runs))) as pool:
        res = pool.map(offsets, [(r.rstrip("/"), a.times) for r in a.runs], chunksize=1)
    for config in sorted({c for c, _ in res}):
        A = np.array([r for c, r in res if c == config])
        print(f"{config}, {len(A)} runs\n     t | offset x, y, z [mm]  |    T  shifted | beyond -x +x -y +y [%]")
        for r in A.mean(0):
            print("%6.1f | %6.1f %6.1f %6.1f | %5.2f %5.2f | %3.0f %3.0f %3.0f %3.0f" % (*r[:6], *(100 * r[6:])))


if __name__ == "__main__":
    main()
