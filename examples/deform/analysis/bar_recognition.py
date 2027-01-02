#!/usr/bin/env python3
"""T-107: which bend is a final bar nearest to?

Each final dough, seen from above, is compared with seven bars of the same
length and width: straight (I), L, U, C, V, Z and its mirror image S.  Every
bar may move and turn freely in the plane, so only the shape counts, not the
place (T measures both).  The distance is the two-sided RMS distance between
the particles and the settled straight bar bent into that shape, which has the
same particles; the name is the nearest shape.  Fixed on Dec 30, 2026, after
the first three final runs and before the other ninety.

Also prints the length of the bar along its middle, as a check for crumpling:
the longest shortest path between two particles in the plane (links < 9 mm).

Runs that have not ended are left out.

--letters (T-112, fixed on Jan 2, 2027, before the first final run of E-416 and E-417): the 28 cm bar
against the six letters of the finals and the straight bar, 1,500 random particles of each.

Usage: bar_recognition.py <run_dir> ... [--time 60] [--letters]
"""
import argparse
import glob
import multiprocessing as mp
import os.path as op
import re
import sys

import numpy as np
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import score_runs as sr  # noqa: E402
import shape_metrics as sm  # noqa: E402

# places [fraction of the length from the middle], left turns [deg], arc [m]
SHAPES = {"I": ([0], [0], 0.05), "L": ([0], [90], 0.05), "U": ([-.25, .25], [90, 90], 0.05),
          "C": ([0], [180], None), "V": ([0], [120], 0.05),
          "Z": ([-.25, .25], [90, -90], 0.05), "S": ([-.25, .25], [-90, 90], 0.05)}


# the targets bar28_*_fine.obj (make_bar_configs.sh), places as fractions of 0.28 m
LETTERS = {"I": ([0], [0], 0.05), "L": ([-.03 / .28], [90], 0.05), "S150": ([-.25, .25], [150, -150], 0.125),
           "C": ([0], [250], 0.28), "J": ([-.065 / .28], [180], 0.12),
           "U": ([-.05 / .28, .05 / .28], [90, 90], 0.075), "V": ([0], [120], 0.05)}


def bend(P, L, places, angles, arc):
    """P: settled straight bar along x, centred; returns it bent, middle fixed."""
    arc = arc or L
    g = np.linspace(-0.18, 0.18, 3601)
    th = sum(np.clip((g - p * L) / arc + 0.5, 0, 1) * np.radians(a) for p, a in zip(places, angles))
    d = g[1] - g[0]
    x, y = np.cumsum(np.cos(th)) * d, np.cumsum(np.sin(th)) * d
    X, Y, T = (np.interp(P[:, 0], g, v) for v in (x, y, th))
    return np.column_stack([X - P[:, 1] * np.sin(T), Y + P[:, 1] * np.cos(T)])


def nearest(P, G):
    """Smallest two-sided RMS distance [mm] over the rigid motions of G."""
    P, G = P - P.mean(0), G - G.mean(0)
    tree, best = cKDTree(P), np.inf
    for a in np.arange(0, 2 * np.pi, np.pi / 8):
        c, s = np.cos(a), np.sin(a)
        Q = G @ np.array([[c, s], [-s, c]])
        last = np.inf
        for _ in range(60):
            d1, i = tree.query(Q)
            d2, j = cKDTree(Q).query(P)
            e = np.sqrt(((d1 ** 2).mean() + (d2 ** 2).mean()) / 2)
            best = min(best, e)
            if last - e < 1e-6:
                break
            last = e
            A, B = np.vstack([Q, Q[j]]), np.vstack([P[i], P])
            ma, mb = A.mean(0), B.mean(0)
            U, _, Vt = np.linalg.svd((A - ma).T @ (B - mb))
            R = U @ np.diag([1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
            Q = (Q - ma) @ R + mb
    return 1e3 * best


def length(P):
    D = np.linalg.norm(P[:, None] - P[None], axis=2)
    D[D > 0.009] = 0
    d = dijkstra(D, indices=np.arange(0, len(P)))
    return 1e3 * d[np.isfinite(d)].max()


def one(job):
    run, time, letters = job
    note, exp, config, seed, _ = sr.describe(run)
    if not config:  # scripts: the target is only named in the note
        config, seed = re.search(r"\bbar\d+_[A-Z]\b", note).group(0), "-"
    A, P = (f[1] for f in sm.particle_frames(glob.glob(op.join(run, "simlog-*"))[0], [0.5, time]))
    A = A[:, :2] - A[:, :2].mean(0)
    if letters:  # the bar lies along y; fewer particles, as the fine grid has thousands
        A = np.column_stack([A[:, 1], -A[:, 0]])
        keep = np.random.default_rng(0).permutation(len(A))[:1500]
        A, P = A[keep], P[keep]
    L = np.ptp(A[:, 0])
    e = {k: nearest(P[:, :2], bend(A, L, *v)) for k, v in (LETTERS if letters else SHAPES).items()}
    return run, exp, config, seed, e, length(A), length(P[:, :2])


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--time", type=float, default=60)
    ap.add_argument("--letters", action="store_true")
    a = ap.parse_args()
    shapes = LETTERS if a.letters else SHAPES
    print("run    exp   config                                          seed named  "
          + "".join(f"{k:>6}" for k in shapes) + "   length start, end [mm]")
    count = {}
    with mp.Pool(6) as pool:
        for run, exp, config, seed, e, l0, l1 in pool.imap(one, [(r, a.time, a.letters) for r in a.runs if sr.describe(r)[4]]):
            name = min(e, key=e.get)
            own = re.match(r"bar\d\d_?([A-Z]\d*)", config)[1]  # the letter of bar20L_surf22_... or bar20_L
            n = count.setdefault((exp, config), [0, 0, 0.0])
            n[0] += name == own
            n[1] += 1
            n[2] += l1 / l0
            print(f"{op.basename(run)} {exp} {config:48s} {seed:3} {name:>4}   "
                  + "".join(f"{v:6.1f}" for v in e.values()) + f"   {l0:5.0f} {l1:5.0f}")
    for (exp, config), (k, n, l) in count.items():
        print(f"{exp} {config:48s} named right {k}/{n}, length kept {l / n:.2f}")


if __name__ == "__main__":
    main()
