#!/usr/bin/env python3
"""T-075: where does the dough's volume end up?

At the end of each run (or at --times), the dough's volume (particle count
times target volume / number of particles) minus the target's volume, over
three regions of the target's footprint: the outer 1 cm of the raised parts
("lands"), the inner lands, and the carved part; and the volume beside the
footprint, which is what the footprint lacks.  "land dz" is the mean height
the lands lack.  Unlike heights probed from above, this adds up exactly.

Usage: volume_balance.py <run_dir> ... [--times 10 20 40] [--jobs 6]
"""
import argparse
import glob
import multiprocessing as mp
import os.path as op
import re
import sys

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import height_error as he  # noqa: E402
import score_runs as sr  # noqa: E402
import shape_distance as sd  # noqa: E402
import shape_metrics as sm  # noqa: E402


def balance(job):
    run, times = job
    config = sr.describe(run)[2]
    name = sr.TARGETS[re.sub(r"_(surf|nv).*", "", config)]
    target = sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, name + ".obj")))
    grid = he.HeightTarget(target)
    tris, tree = target.tris, cKDTree(grid.xy)
    volume = 1e6 * np.einsum("ij,ij->", tris[:, 0], np.cross(tris[:, 1], tris[:, 2])) / 6
    height = 100 * (grid.h_raw - grid.lo[2])  # cm
    carved = height < height.max() - 0.5
    edge = np.minimum(grid.xy - target.lo[:2], target.hi[:2] - grid.xy).min(1)
    parts = [~carved & (edge < 0.01), ~carved & (edge >= 0.01), carved]
    # Scaled so that the columns hold exactly the target's volume.
    cell = volume / height.sum()
    rows = []
    for t, P in sm.particle_frames(glob.glob(op.join(run, "simlog-*"))[0], [*times, -1]):
        beside = ((P[:, :2] < target.lo[:2]) | (P[:, :2] > target.hi[:2])).any(1)
        column = tree.query(P[~beside, :2])[1]
        per = volume / len(P)
        diff = [per * m[column].sum() - cell * height[m].sum() for m in parts]
        area = cell * (parts[0] | parts[1]).sum()
        rows.append([t, per * beside.sum(), *diff, area, 10 * (diff[0] + diff[1]) / area])
    return config, np.array(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--times", type=float, nargs="*", default=[])
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args()
    with mp.Pool(min(a.jobs, len(a.runs))) as pool:
        res = pool.map(balance, [(r.rstrip("/"), a.times) for r in a.runs], chunksize=1)
    for config in sorted({c for c, _ in res}):
        A = np.array([r for c, r in res if c == config])
        print(f"{config}, {len(A)} runs\n     t | beside | dough - target [cm^3]: "
              "outer lands, inner lands, carved | land area [cm^2], land dz [mm]")
        for r in A.mean(0):
            print("%6.1f | %5.1f | %6.1f %6.1f %6.1f | %5.1f %6.1f" % tuple(r))


if __name__ == "__main__":
    main()
