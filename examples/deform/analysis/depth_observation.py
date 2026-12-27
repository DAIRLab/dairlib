#!/usr/bin/env python3
"""T-086: what would the planner see if cameras above the table saw only the
free surface of the dough?  Python prototype of depth_observation.cc (which also
aligns the columns with the centroid and volume of the image), checked
on logged runs.

Camera: height of the surface on a grid of PIXEL, the top of balls of radius
BALL around the particles, plus Gaussian noise per pixel.  Pixels under the
tool are hidden: they keep the height seen last, cut off at the sphere.
Reconstruction: columns of SPACING (3 x 3 pixels) are filled from the table to
their mean height, with points SPACING apart, like the particles.

Usage: depth_observation.py <run_dir> [...] [--noise 0.002] [--every 0.25]
Prints per run: RMS and mean of T(reconstruction) - T(particles) [mm], points per cloud,
RMS error of the eight support nodes [mm], volume of the columns [cm^3].
"""
import argparse
import glob
import multiprocessing as mp
import os.path as op
import sys

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import shape_distance as sd  # noqa: E402
from score_runs import TARGET_DIR, score  # noqa: E402
from teaser_figure import read  # noqa: E402

TABLE, R_EE, SPACING, PIXEL = 0.10, 0.0195, 0.00735, 0.00245
DIRS = np.array([[x, y, z] for x in (1, -1) for y in (1, -1) for z in (1, -1)], float)


class Depth:
    def __init__(self, noise=0.002, ball=0.0045, seed=0, lo=(0.25, -0.2), n=(255, 390)):
        n = [3 * (k // 3) for k in n]
        ax = [a + PIXEL * (np.arange(k) + 0.5) for a, k in zip(lo, n)]
        self.xy = np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 2)
        self.n, self.noise, self.ball = n, noise, ball
        self.rng = np.random.default_rng(seed)
        self.tree = cKDTree(self.xy)
        self.h = np.zeros(len(self.xy))  # height above the table seen last

    def __call__(self, P, c):
        h = np.zeros(len(self.xy))
        for p, near in zip(P, self.tree.query_ball_point(P[:, :2], self.ball)):
            d2 = ((self.xy[near] - p[:2]) ** 2).sum(1)
            h[near] = np.maximum(h[near], p[2] - TABLE + np.sqrt(np.maximum(self.ball**2 - d2, 0)))
        seen = h > 0
        h[seen] = np.maximum(h[seen] + self.noise * self.rng.standard_normal(seen.sum()), 1e-4)
        d2 = ((self.xy - c[:2]) ** 2).sum(1)
        hidden = d2 < R_EE**2
        cap = np.maximum(c[2] - TABLE - np.sqrt(np.maximum(R_EE**2 - d2, 0)), 0)
        h[hidden] = np.minimum(self.h, cap)[hidden]
        self.h = h
        blocks = h.reshape(self.n[0] // 3, 3, self.n[1] // 3, 3).transpose(0, 2, 1, 3).reshape(-1, 9)
        xy = self.xy.reshape(self.n[0] // 3, 3, self.n[1] // 3, 3, 2).transpose(0, 2, 1, 3, 4).reshape(-1, 9, 2)
        full = (blocks > 0).sum(1)
        out = []
        for k in np.flatnonzero(full >= 5):
            top = blocks[k].sum() / full[k]
            m = max(1, int(round(top / SPACING)))
            mid = xy[k][blocks[k] > 0].mean(0)  # of the pixels with material, not of the column
            out += [(*mid, TABLE + top * (j + 0.5) / m) for j in range(m)]
        return np.array(out), h.sum() * PIXEL**2


def support(P):
    """Mean of the particles within 3 mm of the extreme, per direction."""
    s = P @ DIRS.T / np.sqrt(3)
    return np.array([P[s[:, k] > s[:, k].max() - 0.003].mean(0) for k in range(8)])


def check(job):
    run, noise, ball, every = job
    s = score((run, None, 1.0, False))
    target = sd.MeshTarget(sd.load_obj(op.join(TARGET_DIR, s["target"] + ".obj")))
    eye = Depth(noise, ball)
    rows = []
    for t, P, c, *_ in read(run, np.arange(0.5, 60, every)):
        Q, vol = eye(P, c)
        T = [1e3 * np.sqrt(target.particle_distance(X)) for X in (P, Q)]
        rows.append((t, *T, len(Q), np.sqrt(((support(P) - support(Q)) ** 2).sum(1).mean()) * 1e3,
                     1e6 * vol, 1e3 * (P[:, 2].min() - TABLE), 1e3 * (Q[:, 2].min() - TABLE)))
    return run, s["target"], np.array(rows)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("runs", nargs="+")
    p.add_argument("--noise", type=float, default=0.002)
    p.add_argument("--ball", type=float, nargs="+", default=[0.0045])
    p.add_argument("--every", type=float, default=0.25)
    p.add_argument("--jobs", type=int, default=6)
    a = p.parse_args()
    with mp.Pool(a.jobs) as pool:
        for (run, noise, ball, _), (_, target, r) in zip(
                *(lambda jobs: (jobs, pool.imap(check, jobs)))(
                    [(run, a.noise, b, a.every) for b in a.ball for run in a.runs])):
            late = r[:, 0] > 20
            e = r[:, 2] - r[:, 1]
            print(f"ball {1e3 * ball:.1f} {run[-15:]} {target:14s} T err rms {np.sqrt((e**2).mean()):.2f} mean {e.mean():+.2f}"
                  f" late {e[late].mean():+.2f} sd {e[late].std():.2f} | points {r[:, 3].mean():.0f} | nodes {r[:, 4].mean():.1f}"
                  f" | volume {r[:, 5].mean():.0f} | lowest {r[:, 6].mean():.1f} {r[:, 7].mean():.1f}", flush=True)


if __name__ == "__main__":
    main()
