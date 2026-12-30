#!/usr/bin/env python3
"""T-107: runs on flat bars from above, over time, with the target's outline.

Usage: bars_figure.py <out.png> <run_dir>:<target>:<title> ... [--times 0.5 5 10 20 60]
"""
import argparse
import glob
import os.path as op
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = op.dirname(op.abspath(__file__))
sys.path.insert(0, HERE)
import shape_distance as sd  # noqa: E402
import shape_metrics as sm  # noqa: E402

DOUGH, TARGET = "#c98f4e", "#1f5fae"


def outline(mesh):
    """Edges of the target's bottom face that belong to one triangle only."""
    t = np.round(np.asarray(mesh).reshape(-1, 3, 3), 6)
    low = t[(np.ptp(t[:, :, 2], axis=1) < 1e-9) & (t[:, 0, 2] < t[..., 2].min() + 1e-6)]
    seen = {}
    for tri in low:
        for i in range(3):
            e = (tuple(tri[i][:2]), tuple(tri[(i + 1) % 3][:2]))
            seen[tuple(sorted(e))] = seen.get(tuple(sorted(e)), 0) + 1
    return [np.array(e) for e, n in seen.items() if n == 1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--times", type=float, nargs="+", default=[0.5, 5, 10, 20, 60])
    a = ap.parse_args()
    f, ax = plt.subplots(len(a.runs), len(a.times), squeeze=False,
                         figsize=(2.3 * len(a.times), 1.75 * len(a.runs)))
    for row, spec in zip(ax, a.runs):
        run, target, title = spec.split(":")
        mesh = sd.load_obj(op.join(HERE, "../targets", target + ".obj"))
        edges, score = 100 * np.array(outline(mesh)), sd.MeshTarget(mesh)
        frames = sm.particle_frames(glob.glob(op.join(run, "simlog-*"))[0], a.times)
        c = edges.reshape(-1, 2)
        for x, (t, P) in zip(row, frames):
            x.scatter(*100 * P[np.argsort(P[:, 2]), :2].T, s=9, c=DOUGH, lw=0)
            for e in edges:
                x.plot(*e.T, c=TARGET, lw=1.3)
            x.set(aspect="equal", xlim=(29, 51.5), ylim=(c[:, 1].min() - 1.5, max(c[:, 1].max(), 32) + 1.5))
            x.axis("off")
            x.set_title(f"{title + ', ' if x is row[0] else ''}{t:.0f} s: "
                        f"{1e3 * float(np.sqrt(score.particle_distance(P))):.1f} mm", fontsize=9)
    f.tight_layout()
    f.savefig(a.out, dpi=150)


if __name__ == "__main__":
    main()
