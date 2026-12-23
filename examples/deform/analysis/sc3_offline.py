#!/usr/bin/env python3
"""T-082: how good are C3's plans at logged states, next to the sampled strokes?

Replays logged states (c3_replay.py) through the controller with a config that
runs C3 beside the strokes, and reads the T-057 diag line of every sample:
the cost of holding still, of C3's plan (its rollout) and of the best stroke.
The gain of a plan is hold cost - cost, in percent of the hold cost at the
current location, as the controller ranks samples; but a hold cost above the one at the
current location is cut to it (at some samples the soft network sags in the
rollout, so that holding looks too bad and any plan too good).  Reported per state: the best C3 gain
and the best stroke gain over the samples.  This is the model's prediction, not
the simulator's answer (T-072: the model ranks strokes well).

Usage: sc3_offline.py <run_dir> ... [--variant _c3and3c] [--opt "key: value"]...
           [--times 1 3 6 12 25] [--port 7800] [--jobs 4]
--opt (--model-opt) replaces keys of elastoplastic_sc3_options.yaml (reduced_model_params.yaml) in a temporary copy of
each run's config.
"""
import argparse
import os
import os.path as op
import re
import shutil
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor

import numpy as np

import score_runs as sr

HERE = op.dirname(op.abspath(__file__))
ROOT = op.normpath(op.join(HERE, "../../.."))
NUM = r"(inf|-?\d[\d.e+-]*)"
DIAG = re.compile(rf"T-057 diag: sample (\d+) ee [-\d. e]+ hold {NUM} base {NUM} best (-?\d+) screen {NUM} cost {NUM}(?: force|$)")
TARGET = {"flat75x3": "flat", "groove_x3": "groove", "cross_y3": "cross", "bowl_xy25": "bowl"}


def set_opt(text, line):
    """Replace a top-level yaml key (with its continuation lines), or append it."""
    key = line.split(":")[0].strip()
    pat = re.compile(rf"^{re.escape(key)}:.*(?:\n(?:[ \t]+\S.*|\]))*", re.M)
    new, n = pat.subn(lambda _: line, text, count=1)
    return new if n else text.rstrip("\n") + "\n" + line + "\n"


def make_config(src, opts, dst, model_opts=()):
    """Copy parameter set <src> to <dst> (absolute) with changed SC3 and reduced model options."""
    p = op.join(ROOT, "examples/deform/parameters")
    shutil.copytree(op.join(p, src), dst)
    main = op.join(dst, "deform_controller_params.yaml")
    text = open(main).read().replace(f"examples/deform/parameters/{src}/", dst.rstrip("/") + "/")
    open(main, "w").write(text)
    for name, lines in (("elastoplastic_sc3_options", opts), ("reduced_model_params", model_opts)):
        f = op.join(dst, name + ".yaml")
        text = open(f).read()
        for o in lines:
            text = set_opt(text, o)
        open(f, "w").write(text)
    return main


def replay(run, variant, opts, times, port, seed=20, threads=5, model_opts=()):
    """[(t, hold0, best C3 gain %, best stroke gain %)] for one run's states."""
    target = sr.describe(run)[2].split("_surf")[0]
    with tempfile.TemporaryDirectory(prefix="sc3_") as tmp:
        params = make_config(f"{target}_surf22_noc3_12{variant}", opts, op.join(tmp, "cfg"), model_opts)
        log = op.join(tmp, "log")
        subprocess.run(["python3", op.join(HERE, "c3_replay.py"), run, "--c3-params", params, "--port", str(port),
                        "--seed", str(seed), "--controller-log", log, "--times", *map(str, times)],
                       cwd=ROOT, stdout=subprocess.DEVNULL, check=True,
                       env=dict(os.environ, DEFORM_T039_DIAG="1", OMP_NUM_THREADS=str(threads)))
        text = open(log).read()
    rows, c3, stroke, hold0 = [], [], [], None
    for line in text.splitlines():
        m = DIAG.search(line)
        if m:
            i, hold, base, k, _, cost = m.groups()
            if int(i) == 0:
                hold0 = float(hold)
            c3.append((float(hold), float(base)))
            stroke.append((float(hold), float(cost) if int(k) >= 0 else float(hold)))
        elif line.startswith("REPLAY t"):
            if c3 and hold0:  # the samples print in any order: cut to hold0 here
                c3, stroke = (np.array([min(h, hold0) - c for h, c in x]) for x in (c3, stroke))
                rows.append((float(line.split()[2]), hold0, 100 * max(0, *c3) / hold0, 100 * max(0, *stroke) / hold0,
                             100 * np.mean(np.maximum(c3, 0)) / hold0, 100 * np.mean(np.maximum(stroke, 0)) / hold0))
            c3, stroke, hold0 = [], [], None
    return target, rows


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--variant", default="_c3and3c")
    ap.add_argument("--opt", action="append", default=[])
    ap.add_argument("--model-opt", action="append", default=[])
    ap.add_argument("--times", type=float, nargs="+", default=[1, 3, 6, 12, 25])
    ap.add_argument("--port", type=int, default=7800)
    ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args()
    with ThreadPoolExecutor(a.jobs) as pool:
        out = list(pool.map(lambda j: replay(j[1].rstrip("/"), a.variant, a.opt, a.times, a.port + 2 * j[0], model_opts=a.model_opt),
                            enumerate(a.runs)))
    print(f"{'target':10} {'t':>5} {'hold':>7}  best C3, best stroke, mean C3, mean stroke [% of hold cost]")
    allr = []
    for run, (target, rows) in zip(a.runs, out):
        for r in rows:
            print(f"{target:10} {r[0]:5.1f} {r[1]:7.2f}  " + " ".join(f"{v:6.2f}" for v in r[2:]))
            allr.append(r)
    A = np.array(allr)
    print(f"n={len(A)}  mean best C3 {A[:, 2].mean():.2f}, best stroke {A[:, 3].mean():.2f}, "
          f"mean C3 {A[:, 4].mean():.2f}, mean stroke {A[:, 5].mean():.2f}, C3 best in {(A[:, 2] > A[:, 3]).sum()}")


if __name__ == "__main__":
    main()
