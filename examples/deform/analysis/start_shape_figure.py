#!/usr/bin/env python3
"""Appendix figure of T-089: runs that start from a ball or a roll of dough.

Columns: the four moved targets from a ball, then from a roll.  Rows: settled
dough, final dough of ours, final dough of the told push.  Each column shows the
start whose run of ours has the median final T of the five, the same in all rows.

Usage: start_shape_figure.py <out.pdf> [--ours E-361] [--told E-362] [--logs DIR]
       (--ours E-360 --told E-360 --any tests it on the development runs)
Reads runs that score_runs.py has scored.
"""
import argparse
import glob
import json
import os.path as op
import re
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import shape_distance as sd  # noqa: E402
import shape_metrics as sm  # noqa: E402
from height_error import BIAS  # noqa: E402
from paper_figures import TARGETS  # noqa: E402
from score_runs import TARGET_DIR, T_START  # noqa: E402
from shape_figure import INK, SEQ  # noqa: E402

X = np.arange(0.325, 0.475, 0.0025)
Y = np.arange(0.18, 0.33, 0.0025)
XY = np.stack(np.meshgrid(X, Y), -1)


def height_map(P, z0=0.1):
    near = cKDTree(P[:, :2]).query_ball_point(XY.reshape(-1, 2), 0.005)
    z = np.array([P[i, 2].max() + BIAS if i else np.nan for i in near])
    return 1e3 * (z - z0).reshape(XY.shape[:2])


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("out")
    ap.add_argument("--ours", default="E-361")
    ap.add_argument("--told", default="E-362")
    ap.add_argument("--logs", default="/home/bibit/logs/2026")
    ap.add_argument("--any", action="store_true", help="development runs")
    a = ap.parse_args()
    runs = {}
    for f in sorted(glob.glob(op.join(a.logs, "12_*/*/score.json"))):
        s = json.load(open(f))
        m = re.search(r"(?:final start|dev) ((?:ball|roll)\d*)", s.get("note", ""))
        if not m or s["t_end"] < 59:
            continue
        told = "told push" in s["note"]
        if s["exp"] == (a.told if told else a.ours) and "S2" not in s["note"]:
            runs[(told, m.group(1)[:4], s["target"], m.group(1)[4:])] = (s["Tf"], op.dirname(f))
    plt.rcParams.update({"font.size": 7, "font.family": "serif", "text.color": INK,
                         "pdf.fonttype": 42})
    fig, ax = plt.subplots(3, 8, figsize=(7.1, 3.0))
    fig.subplots_adjust(left=0.035, right=0.995, top=0.86, bottom=0.01, wspace=0.05, hspace=0.05)
    for x in ax.flat:
        x.set_xticks([]), x.set_yticks([]), x.spines[:].set_visible(False)
    for r, name in enumerate(["Start", "Ours", "Told push"]):
        ax[r, 0].set_ylabel(name, color=INK)
    for x, name in ((0.27, "From a ball"), (0.76, "From a roll")):
        fig.text(x, 0.955, name, ha="center", color=INK, fontsize=8)
    for c in range(8):
        shape, (target, label) = ("ball", "roll")[c // 4], TARGETS[c % 4]
        ax[0, c].set_title(label, fontsize=7, pad=3)
        ours = sorted((T, k[3]) for k, (T, _) in runs.items() if k[:3] == (False, shape, target))
        if not ours:
            continue
        start = ours[(len(ours) - 1) // 2][1]
        mesh = sd.MeshTarget(sd.load_obj(op.join(TARGET_DIR, target + ".obj")))
        for r, told in ((1, False), (2, True)):
            if (told, shape, target, start) not in runs:
                continue
            T, d = runs[(told, shape, target, start)]
            fr = [P for _, P in sm.particle_frames(glob.glob(op.join(d, "simlog-*"))[0],
                                                   [T_START, 59.9])]
            for row, P in ((0, fr[0]), (r, fr[1])) if r == 1 else ((r, fr[1]),):
                ax[row, c].imshow(height_map(np.asarray(P)), origin="lower", cmap=SEQ, vmin=0, vmax=50,
                                  extent=100 * np.array([X[0], X[-1], Y[0], Y[-1]]))
            ax[r, c].text(0.03, 0.03, f"{T:.1f} mm", transform=ax[r, c].transAxes, fontsize=6.5)
        for r in range(3):
            ax[r, c].add_patch(plt.Rectangle(100 * mesh.lo[:2], *(100 * (mesh.hi - mesh.lo)[:2]),
                                             fill=False, ec=INK, lw=0.6, ls=(0, (3, 2))))
        print(shape, target, "start", start, "median T of ours", ours)
    fig.savefig(a.out)
    fig.savefig(op.splitext(a.out)[0] + ".png", dpi=130)


if __name__ == "__main__":
    main()
