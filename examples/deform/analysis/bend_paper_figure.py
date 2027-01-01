#!/usr/bin/env python3
"""T-107: the bars of the paper from above: start, SC3, S2 and the script that
is told how to bend, one row per target.  Shown is the run with the median
final T of each method, so nobody picks the runs by eye.

Usage: bend_paper_figure.py <out.pdf> [--rows bar20_L bar20_U bar16_L]
       [--ours "E-393:SC3 final"] [--strokes "E-393:S2 final"] [--told E-387]
"""
import argparse
import glob
import json
import os.path as op

import numpy as np

import paper_figures as pf
import run_dirs
from run_dirs import of
import shape_distance as sd
import shape_metrics as sm
from bars_figure import DOUGH, TARGET, outline

plt = pf.plt
NAMES = {"bar20_L": "L, 20 cm", "bar20_U": "U, 20 cm", "bar16_L": "L, 16 cm",
         "bar20_Z": "Z, 20 cm", "bar20_V": "V, 20 cm", "bar20_C": "half ring, 20 cm",
         "bar20_J": "J, 20 cm", "bar20_S": "S, 20 cm", "bar20_C230": "C, 20 cm"}


def median(scores, exp, target):
    s = sorted((s for s in scores if of(s, [exp]) and s["target"] == target), key=lambda s: s["Tf"])
    return s[(len(s) - 1) // 2] if s else None  # of an even number, the better of the middle two


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("--rows", nargs="+", default=["bar20_L", "bar20_U", "bar16_L"])
    ap.add_argument("--ours", default="E-393:SC3 final")
    ap.add_argument("--strokes", default="E-393:S2 final")
    ap.add_argument("--told", default="E-387")
    a = ap.parse_args()
    scores = [json.load(open(f)) for f in run_dirs.files("score.json")]
    scores = [s for s in scores if s["target"] in a.rows and s["t_end"] >= 59]
    pf.style()
    columns = [("Start", None), ("Ours", a.ours), ("Fixed strokes", a.strokes), ("Told to bend", a.told)]
    boxes, clouds = {}, {}
    for t in a.rows:
        mesh = sd.load_obj(op.join(pf.TARGET_DIR, t + ".obj"))
        edges = 100 * np.array(outline(mesh))
        for name, exp in columns:
            s = median(scores, exp or a.ours, t)
            if s is None:
                continue
            f = sm.particle_frames(glob.glob(op.join(s["run"], "simlog-*"))[0], [pf.T_START, 60])
            clouds[t, name] = (100 * f[-1 if exp else 0][1], s["Tf"] if exp else s["T0"])
            print(t, name, op.basename(s["run"]), s["seed"], round(s["Tf"], 2))
        P = np.vstack([edges.reshape(-1, 2), *(c[:, :2] for (k, _), (c, _) in clouds.items() if k == t)])
        boxes[t] = edges, P.min(0) - 0.4, P.max(0) + 0.4
    w = max(hi[0] - lo[0] for _, lo, hi in boxes.values())
    h = [hi[1] - lo[1] for _, lo, hi in boxes.values()]
    W = 3.4
    f, ax = plt.subplots(len(a.rows), 4, squeeze=False, height_ratios=h,
                         figsize=(W, W / 4 / w * sum(h) + 0.14 * len(h) + 0.1))
    for row, t in zip(ax, a.rows):
        edges, lo, hi = boxes[t]
        for x, (name, _) in zip(row, columns):
            x.set(aspect="equal", xlim=(lo[0], lo[0] + w), ylim=(lo[1], hi[1]))
            x.axis("off")
            if (t, name) not in clouds:
                continue
            P, T = clouds[t, name]
            x.scatter(*P[np.argsort(P[:, 2]), :2].T, s=1.6, c=DOUGH, lw=0, rasterized=True)
            for e in edges:
                x.plot(*e.T, c=TARGET, lw=0.7)
            x.text(0.5, -0.02, f"{T:.1f}", transform=x.transAxes, ha="center", va="top", fontsize=6)
        row[0].text(-0.04, 0.5, NAMES[t], transform=row[0].transAxes, rotation=90, ha="right", va="center", fontsize=6)
    for x, (name, _) in zip(ax[0], columns):
        x.set_title(name, fontsize=7, pad=2)
    f.subplots_adjust(0.04, 0.03, 1, 0.94, 0.03, 0.16)
    f.savefig(a.out, dpi=400)


if __name__ == "__main__":
    main()
