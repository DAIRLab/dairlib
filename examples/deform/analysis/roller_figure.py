#!/usr/bin/env python3
"""T-090: figure of the runs with a horizontal roller as the tool.  For each
moved target the run with the median final T of our planner (E-366, SC3), and
for the cross also that of the roller that turns (E-369, SC3; T-091), as in
Fig. "shapes": top, during the run with the tool; bottom, the final shape.

Usage (from ~/dairlib, after score_runs.py on the runs):
  python3 examples/deform/analysis/roller_figure.py <out_dir> [--time 4]
"""
import argparse
import concurrent.futures
import json
import os.path as op
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = op.dirname(op.abspath(__file__))
sys.path.insert(0, HERE)
import run_dirs  # noqa: E402
from run_video import panel, view_of  # noqa: E402
from teaser_figure import load_mesh, read  # noqa: E402

FIXED, TURNING = "E-366: SC3", "E-369: SC3"
COLUMNS = [("box_flat75_x3", "Slab", FIXED), ("groove_d20_x3", "Groove", FIXED),
           ("bowl_d20_xy25", "Bowl", FIXED), ("cross_d20_y3", "Cross", FIXED),
           ("cross_d20_y3", "Cross, roller turns", TURNING)]
AWAY = np.array([0, 0, 10.0])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--time", type=float, default=4, help="[s] of the top row")
    ap.add_argument("--logs", default=run_dirs.LOGS)
    ap.add_argument("--width", type=int, default=520, help="[px] per panel")
    a = ap.parse_args()
    scores = [(f, json.load(open(f))) for f in run_dirs.files("score.json", a.logs)]
    scores = [(op.dirname(f), s) for f, s in scores]
    jobs, T = [], []
    for mesh, label, exp in COLUMNS:
        rs = sorted((s["Tf"], d) for d, s in scores
                    if s["target"] == mesh and s["note"].startswith(exp))
        assert rs, "no scored run for " + mesh
        Tf, d = rs[(len(rs) - 1) // 2]
        print(f"{label}: {d}, T = {Tf:.2f} mm, median of {len(rs)}")
        V, _ = load_mesh(op.join(HERE, "../targets", mesh + ".obj"))
        start, mid, end = read(d, [0, a.time, 60])
        view = view_of(start[1], V, a.width, int(0.74 * a.width), 2.5)
        jobs.append(((mid[1], mid[2], None, [], V, view), (end[1], AWAY, None, [], V, view)))
        T.append(Tf)
    with concurrent.futures.ProcessPoolExecutor(3) as pool:
        images = list(pool.map(panel, [j[r] for r in range(2) for j in jobs]))
    plt.rcParams.update({"font.family": "serif", "font.size": 8, "mathtext.fontset": "cm"})
    n = len(COLUMNS)
    fig, axes = plt.subplots(2, n, figsize=(7.1, 2 * 7.1 / n * 0.74 + 0.2))
    fig.subplots_adjust(0.025, 0.0, 0.998, 0.94, wspace=0.02, hspace=0.02)
    for ax, img in zip(axes.flat, images):
        ax.imshow(img[..., ::-1], interpolation="lanczos")
        ax.set_xticks([]), ax.set_yticks([])
        ax.spines[:].set_visible(False)
    for ax, (_, label, _) in zip(axes[0], COLUMNS):
        ax.set_title(label, pad=2, fontsize=8)
    for ax, t in zip(axes[1], T):
        ax.text(0.97, 0.04, f"$T = {t:.1f}$ mm", transform=ax.transAxes, ha="right", fontsize=7)
    for ax, t in zip(axes[:, 0], (a.time, 60)):
        ax.set_ylabel(f"{t:g} s", labelpad=1)
    fig.savefig(op.join(a.out, "roller.pdf"), dpi=300)
    fig.savefig(op.join(a.out, "roller.png"), dpi=200)


if __name__ == "__main__":
    main()
