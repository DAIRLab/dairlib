#!/usr/bin/env python3
"""T-098: top views of a bar after a push: simulator, rigid block, chain of blocks.

Usage: bend_figure.py <dir of bend_study --bars> <out.png|pdf>"""
import os.path as op
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

import bend_study as b  # noqa: E402

CASES = [("bar16", 0.42, 0.04), ("bar20", 0.42, 0.04), ("bar20", 0.3, 0.04)]
COLS = [("Simulator", None), ("Rigid block", (1, 1000)), ("3 blocks, not yielding", (3, 1000)),
        ("3 blocks, dough's strength", (3, 1))]
z = np.load(op.join(sys.argv[1], "truth.npz"))
fig, ax = plt.subplots(len(CASES), len(COLS), figsize=(11, 4.6), sharex=True, sharey=True)
for r, (name, s, d) in enumerate(CASES):
    P0, P1 = z[f"{name}_{s}_{d}"]
    ee = z[f"{name}_{s}_{d}_ee"][:1] + [[0, 0, 0], [0, d + 0.001, 0]]
    for c, (title, m) in enumerate(COLS):
        Q = P1 if m is None else b.Chain(P0, *m).predict(P0, ee)[0]
        a = ax[r, c]
        a.scatter(*(1e2 * (P0[:, :2] - b.XY)).T, s=3, c="#d9d9d9", lw=0)
        a.scatter(*(1e2 * (Q[:, :2] - b.XY)).T, s=3, c="#257de0", lw=0)
        a.add_patch(plt.Circle(1e2 * (ee[-1, :2] - b.XY), 1.95, fill=False, ec="#f47230", lw=1.2))
        err = "" if m is None else f", error {1e3 * np.sqrt(((Q - P1) ** 2).sum(1).mean()):.1f} mm"
        a.set_title(f"{title if r == 0 else ''}\nbend {b.bend(P0, Q):.0f}°{err}".strip("\n"), fontsize=8)
        a.set_aspect("equal")
        a.tick_params(labelsize=6)
        for side in ("top", "right"):
            a.spines[side].set_visible(False)
fig.supxlabel("along the bar [cm]", fontsize=8)
fig.tight_layout()
fig.savefig(sys.argv[2], dpi=110)
