#!/usr/bin/env python3
"""T-112: the letters of the paper from above, ours in the first row and the fixed strokes in the
second, and the numbers of the text.  Shown is the run with the median final T of each method and
letter, so nobody picks the runs by eye.  Runs must have been scored (score_runs.py).

Printed: T at 120 s and 60 s per letter, and ours minus strokes, paired by letter and seed, with a
95 % bootstrap interval that resamples within the letters.

Usage: letters_figure.py <out.pdf> [--ours E-416] [--strokes E-417] [--letters L J U C V S150]
"""
import argparse
import glob
import json
import os.path as op

import numpy as np

import paper_figures as pf
import run_dirs
import shape_distance as sd
import shape_metrics as sm
from bars_figure import DOUGH, TARGET, outline

plt = pf.plt
TURN = {"L": 90, "J": 180, "U": 90, "V": 90}  # [deg], only for the picture


def turned(P, c):
    """Seen from above, turned so that the letter stands upright; P [..., 2 or 3]."""
    a = np.radians(TURN.get(c, 0))
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    return np.concatenate([P[..., :2] @ R.T, P[..., 2:]], -1)


def at(s, time):
    return s["T"][int(np.argmin(np.abs(np.array(s["t"]) - time)))]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("--ours", default="E-416")
    ap.add_argument("--strokes", default="E-417")
    ap.add_argument("--letters", nargs="+", default=["L", "J", "U", "C", "V", "S150"])
    a = ap.parse_args()
    runs = {}
    for f in run_dirs.files("score.json"):
        s = json.load(open(f))
        letter = s["target"].split("_")[1] if s["target"].startswith("bar28_") else None
        if s["exp"] in (a.ours, a.strokes) and letter in a.letters and s["t_end"] >= 119:
            runs.setdefault((s["exp"], letter), {})[s["seed"]] = s
    for time in (120, 60):
        pairs = []
        for c in a.letters:
            o, k = (runs.get((e, c), {}) for e in (a.ours, a.strokes))
            pairs.append(np.array([at(o[i], time) - at(k[i], time) for i in sorted(set(o) & set(k))]))
            print(f"{time:3} s {c:5} ours " + " ".join(f"{at(s, time):5.1f}" for _, s in sorted(o.items()))
                  + "   strokes " + " ".join(f"{at(s, time):5.1f}" for _, s in sorted(k.items())))
        pairs = [p for p in pairs if len(p)]
        d = np.hstack(pairs)
        rng = np.random.default_rng(0)
        m = np.hstack([rng.choice(p, (10000, len(p))) for p in pairs]).mean(1)
        print(f"{time:3} s ours minus strokes {d.mean():+.2f} {np.percentile(m, [2.5, 97.5]).round(2)}, "
              f"ours lower in {np.sum(d < 0)}/{len(d)}")
        for e in (a.ours, a.strokes):
            v = [at(s, time) for (x, _), r in runs.items() if x == e for s in r.values()]
            print(f"      {e}: mean {np.mean(v):.2f}, {sum(x <= 6 for x in v)}/{len(v)} end below 6 mm")
    pf.style()
    clouds, edges, lo, hi = {}, {}, {}, {}
    for c in a.letters:
        edges[c] = turned(100 * np.array(outline(sd.load_obj(op.join(pf.TARGET_DIR, f"bar28_{c}_fine.obj")))), c)
        for e in (a.ours, a.strokes):
            r = sorted(runs.get((e, c), {}).values(), key=lambda s: s["Tf"])
            if r:
                s = r[(len(r) - 1) // 2]
                P = sm.particle_frames(glob.glob(op.join(s["run"], "simlog-*"))[0], [pf.T_START, 120])[-1][1]
                clouds[e, c] = turned(100 * P, c), s["Tf"]
                print(c, e, op.basename(op.dirname(s["run"])), op.basename(s["run"]), s["seed"], round(s["Tf"], 2))
        P = np.vstack([edges[c].reshape(-1, 2)] + [p[:, :2] for (_, k), (p, _) in clouds.items() if k == c])
        lo[c], hi[c] = P.min(0) - 0.4, P.max(0) + 0.4
    w = [hi[c][0] - lo[c][0] for c in a.letters]
    h = max(hi[c][1] - lo[c][1] for c in a.letters)
    W = 3.4
    f, ax = plt.subplots(2, len(w), squeeze=False, width_ratios=w, figsize=(W, 2 * (0.93 * W / sum(w) * h + 0.13) + 0.02))
    for row, (name, e) in zip(ax, (("Ours", a.ours), ("Fixed strokes", a.strokes))):
        for x, c in zip(row, a.letters):
            mid = (lo[c][1] + hi[c][1]) / 2
            x.set(aspect="equal", xlim=(lo[c][0], hi[c][0]), ylim=(mid - h / 2, mid + h / 2))
            x.axis("off")
            for q in edges[c]:
                x.plot(*q.T, c=TARGET, lw=0.6, zorder=3)
            if (e, c) in clouds:
                P, T = clouds[e, c]
                x.scatter(*P[np.argsort(P[:, 2]), :2].T, s=0.5, c=DOUGH, lw=0, rasterized=True)
                x.text(0.5, -0.01, f"{T:.1f}", transform=x.transAxes, ha="center", va="top", fontsize=6)
        row[0].text(-0.08, 0.5, name, transform=row[0].transAxes, rotation=90, ha="right", va="center", fontsize=6)
    f.subplots_adjust(0.05, 0.05, 1, 1, 0.03, 0.1)
    f.savefig(a.out, dpi=400)


if __name__ == "__main__":
    main()
