#!/usr/bin/env python3
"""T-107: every final bar from above with its target's outline, one row per
method and target, one column per seed, T in mm.  To look at all of them.

Usage: bars_montage.py <out.png> [--exps E-393:SC3 E-393:S2] [--bars bar20_L ...]
"""
import argparse
import glob
import json
import multiprocessing as mp
import os.path as op

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

import run_dirs
import shape_distance as sd
import shape_metrics as sm
from bars_figure import DOUGH, TARGET, outline



def last(s):
    return sm.particle_frames(glob.glob(op.join(s["run"], "simlog-*"))[0], [60])[0][1]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("--exps", nargs="+", default=["E-393:SC3", "E-393:S2"], help="experiment[:text in the note]")
    ap.add_argument("--bars", nargs="+", default=["bar20_L", "bar20_U", "bar16_L"])
    a = ap.parse_args()
    S = [json.load(open(f)) for f in run_dirs.files("score.json")]
    S = [s for s in S if run_dirs.of(s, a.exps) and s["target"] in a.bars and s["t_end"] >= 59]
    with mp.Pool(8) as pool:
        P = pool.map(last, S)
    seeds = sorted({s["seed"] for s in S})
    rows = [(b, e) for b in a.bars for e in a.exps]
    f, ax = plt.subplots(len(rows), len(seeds), figsize=(1.6 * len(seeds), 1.4 * len(rows)), squeeze=False)
    for x in ax.flat:
        x.axis("off")
        x.set_aspect("equal")
    edges = {b: np.array(outline(sd.load_obj(op.join(op.dirname(op.abspath(__file__)), "../targets", b + ".obj"))))
             for b in a.bars}
    for s, p in zip(S, P):
        x = ax[rows.index((s["target"], next(e for e in a.exps if run_dirs.of(s, [e]))))][seeds.index(s["seed"])]
        x.scatter(p[:, 0], p[:, 1], s=1.5, c=DOUGH, lw=0)
        for e in edges[s["target"]]:
            x.plot(*e.T, c=TARGET, lw=0.8)
        x.set_title(f"{s['exp'][2:]} s{s['seed']}: {s['Tf']:.1f}", fontsize=7, pad=1)
    f.tight_layout(pad=0.3)
    f.savefig(a.out, dpi=110)


if __name__ == "__main__":
    main()
