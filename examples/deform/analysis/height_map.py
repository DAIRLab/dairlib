#!/usr/bin/env python3
"""Dough height map against the target top, per run (T-042).

Usage: height_map.py <run_dir> [...] --target-mesh <obj> [--time -1] [--cell 0.0125]
Prints, on a grid over the union of dough and target footprints, the highest
particle in each cell above the platform [mm] and the target's top height
there [mm] ("." = no particle / outside the target).  Rows go from +y (top)
to -y, columns from -x to +x.  The MPM particles sit about half a spacing
(~4 mm) inside the true surface, so a perfect block reads a few mm low.
"""
import argparse
import glob
import os.path as op
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import shape_metrics as sm  # noqa: E402
import shape_distance as sd  # noqa: E402


def top_height(target, x, y):
    """Highest z of the target surface on the vertical line at (x, y)."""
    t = target.tris
    a, b, c = t[:, 0], t[:, 1], t[:, 2]
    d = (b[:, 0]-a[:, 0])*(c[:, 1]-a[:, 1]) - (c[:, 0]-a[:, 0])*(b[:, 1]-a[:, 1])
    ok = np.abs(d) > 1e-14
    a, b, c, d = a[ok], b[ok], c[ok], d[ok]
    u = ((x-a[:, 0])*(c[:, 1]-a[:, 1]) - (c[:, 0]-a[:, 0])*(y-a[:, 1]))/d
    v = ((b[:, 0]-a[:, 0])*(y-a[:, 1]) - (x-a[:, 0])*(b[:, 1]-a[:, 1]))/d
    s = (u >= -1e-9) & (v >= -1e-9) & (u+v <= 1+1e-9)
    if not s.any():
        return np.nan
    return (a[s, 2] + u[s]*(b[s, 2]-a[s, 2]) + v[s]*(c[s, 2]-a[s, 2])).max()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--target-mesh", required=True)
    ap.add_argument("--time", type=float, default=-1)
    ap.add_argument("--cell", type=float, default=0.0125)
    a = ap.parse_args()
    target = sd.MeshTarget(sd.load_obj(a.target_mesh))
    for run in a.runs:
        log = [f for f in glob.glob(op.join(run, "simlog-*"))][0]
        (t, P), = sm.particle_frames(log, [a.time])
        z0 = target.lo[2]
        lo = np.minimum(P.min(0), target.lo)[:2]
        hi = np.maximum(P.max(0), target.hi)[:2]
        n = np.ceil((hi-lo)/a.cell - 1e-6).astype(int)
        lo = (lo+hi)/2 - n*a.cell/2
        ij = np.clip(((P[:, :2]-lo)/a.cell).astype(int), 0, n-1)
        H = np.full(n, np.nan)
        for (i, j), z in zip(ij, P[:, 2]):
            H[i, j] = np.nanmax([H[i, j], z])
        print(f"{op.basename(run)} t={t:.1f} extent cm {np.round(100*(P.max(0)-P.min(0)),1)}"
              f" target {np.round(100*(target.hi-target.lo),1)} centroid-target cm"
              f" {np.round(100*(P.mean(0)-(target.lo+target.hi)/2),2)}"
              f" bottom {1e3*(P[:,2].min()-z0):.1f} mm")
        f = lambda v: "   ." if np.isnan(v) else f"{1e3*(v-z0):4.0f}"
        for j in range(n[1]-1, -1, -1):
            y = lo[1]+(j+.5)*a.cell
            print("  ", "".join(f(H[i, j]) for i in range(n[0])), "  | ",
                  "".join(f(top_height(target, lo[0]+(i+.5)*a.cell, y)) for i in range(n[0])))


if __name__ == "__main__":
    main()
