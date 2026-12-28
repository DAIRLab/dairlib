#!/usr/bin/env python3
"""T-090: the lowest T that a tool can reach on a carved target.

The target block is carved only where the tool can stand without entering the
target; the height map is then scaled to the volume of the target and filled
with particles at the spacing of the simulation.  For the untouched target this
gives the floor of the metric (4.3 to 4.5 mm).

Usage: tool_reach.py <target mesh> [--roller 0.04]     (axis along y [m]; also turned, T-091)
"""
import argparse
import os.path as op
import sys

import numpy as np

HERE = op.dirname(op.abspath(__file__))
sys.path.insert(0, HERE)
import shape_distance as sd  # noqa: E402
from press_test import load_mesh, top_height  # noqa: E402

R_EE, STEP, SPACING = 0.0195, 0.0025, 0.00735


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("mesh")
    ap.add_argument("--roller", type=float, default=0.04, help="axis length [m]")
    a = ap.parse_args()
    path = op.join(HERE, "../targets", a.mesh + ".obj")
    V, F = load_mesh(path)
    lo, hi, target = V.min(0), V.max(0), sd.MeshTarget(sd.load_obj(path))
    x, y = [np.arange(p + STEP / 2, q, STEP) for p, q in zip(lo[:2], hi[:2])]
    X, Y = np.meshgrid(x, y, indexing="ij")
    Z = np.array([[top_height(V, F, np.array([u, v])) for v in y] for u in x])

    def error(H):
        H = lo[2] + (H - lo[2]) * ((Z - lo[2]).sum() / (H - lo[2]).sum())
        P = []
        for u in np.arange(lo[0] + SPACING / 2, hi[0], SPACING):
            for v in np.arange(lo[1] + SPACING / 2, hi[1], SPACING):
                t = H[min(int((u - lo[0]) / STEP), len(x) - 1),
                      min(int((v - lo[1]) / STEP), len(y) - 1)]
                n = max(1, round((t - lo[2]) / SPACING))
                P += [(u, v, z) for z in lo[2] + (np.arange(n) + 0.5) * (t - lo[2]) / n]
        return 1e3 * np.sqrt(target.particle_distance(np.array(P)))

    def carved(length, yaw=np.pi / 2):
        C, deepest = np.full_like(Z, hi[2]), 0
        cy, sy = np.cos(yaw), np.sin(yaw)
        for u in np.arange(lo[0] - 0.04, hi[0] + 0.04, STEP):
            for v in np.arange(lo[1] - 0.04, hi[1] + 0.04, STEP):
                along, across = (X - u) * cy + (Y - v) * sy, (Y - v) * cy - (X - u) * sy
                d2 = across ** 2 + np.maximum(abs(along) - length / 2, 0) ** 2
                s = d2 < R_EE ** 2
                if s.any():
                    cap = np.sqrt(R_EE ** 2 - d2[s])
                    z = (Z[s] + cap).max()
                    C[s] = np.minimum(C[s], z - cap)
                    if d2.min() < STEP ** 2 and lo[0] <= u <= hi[0] and lo[1] <= v <= hi[1]:
                        deepest = max(deepest, hi[2] - (z - R_EE))
        return C, 1e3 * deepest

    print(f"{a.mesh}: uncarved T {error(np.full_like(Z, hi[2])):.2f} mm, target {error(Z):.2f} mm")
    for name, length in (("sphere", 0), ("roller", a.roller)):
        C, deepest = carved(length)
        print(f"  {name}: enters {deepest:.1f} mm, best T {error(C):.2f} mm")
    for n in (2, 4):  # T-091: a roller that turns, directions over 180 degrees
        C, deepest = zip(*(carved(a.roller, np.pi / 2 + np.pi * i / n) for i in range(n)))
        print(f"  roller with {n} directions: enters {max(deepest):.1f} mm, "
              f"best T {error(np.min(C, 0)):.2f} mm")


if __name__ == "__main__":
    main()
