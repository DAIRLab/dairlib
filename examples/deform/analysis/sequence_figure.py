#!/usr/bin/env python3
"""T-092: figure of one piece of dough shaped into several targets in a row.
One line of images per sequence, the dough at the end of each target, from the
run of our planner whose T, averaged over its targets, is the median.

Usage (from ~/dairlib, after score_sequence.py on the runs):
  python3 examples/deform/analysis/sequence_figure.py <out_dir> [--exp E-372]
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

LABELS = {"box_flat75_x3": "slab", "groove_d20_x3": "groove",
          "bowl_d20_xy25": "bowl", "cross_d20_y3": "cross"}
AWAY = np.array([0, 0, 10.0])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--exp", default="E-372")
    ap.add_argument("--logs", default=run_dirs.LOGS)
    ap.add_argument("--width", type=int, default=520, help="[px] per panel")
    a = ap.parse_args()
    runs = {}
    for f in run_dirs.files("score_sequence.json", a.logs):
        s = json.load(open(f))
        if s["exp"] == a.exp and all(p["done"] for p in s["phases"]):
            runs.setdefault(tuple(p["target"] for p in s["phases"]), []).append(
                (np.mean([p["Tf"] for p in s["phases"]]), op.dirname(f), s))
    assert runs, "no scored run of " + a.exp
    jobs, texts = [], []
    for targets, rs in sorted(runs.items()):
        rs.sort(key=lambda r: r[:2])
        mean, d, s = rs[(len(rs) - 1) // 2]
        print(f"{' -> '.join(targets)}: {d}, seed {s['seed']}, mean T "
              f"{mean:.2f} mm, median of {len(rs)}")
        ends = [p["t"][-1] for p in s["phases"]]
        for target, p, state in zip(targets, s["phases"], read(d, ends)):
            V, _ = load_mesh(op.join(HERE, "../targets", target + ".obj"))
            view = view_of(state[1], V, a.width, int(0.74 * a.width), 2.5)
            jobs.append((state[1], AWAY, None, [], V, view))
            texts.append((LABELS[target], p["Tf"]))
    with concurrent.futures.ProcessPoolExecutor(3) as pool:
        images = list(pool.map(panel, jobs))
    plt.rcParams.update({"font.family": "serif", "font.size": 8,
                         "mathtext.fontset": "cm"})
    m, n = len(runs), len(jobs) // len(runs)
    fig, axes = plt.subplots(m, n, figsize=(3.45, m * 3.45 / n * 0.74 + 0.05),
                             squeeze=False)
    fig.subplots_adjust(0.002, 0.0, 0.998, 0.995, wspace=0.02, hspace=0.03)
    for k, (ax, img, (label, T)) in enumerate(zip(axes.flat, images, texts)):
        ax.imshow(img[..., ::-1], interpolation="lanczos")
        ax.set_xticks([]), ax.set_yticks([])
        ax.spines[:].set_visible(False)
        ax.text(0.03, 0.96, f"{k % n + 1}. {label}", transform=ax.transAxes,
                ha="left", va="top", fontsize=7)
        ax.text(0.97, 0.04, f"$T = {T:.1f}$", transform=ax.transAxes, ha="right",
                fontsize=6.5)
    fig.savefig(op.join(a.out, "sequence.pdf"), dpi=300)
    fig.savefig(op.join(a.out, "sequence.png"), dpi=200)


if __name__ == "__main__":
    main()
