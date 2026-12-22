#!/usr/bin/env python3
"""T-066: which search predicts the better strokes at the same states?

Replays logged states through the controller with several configurations and
compares, per plan, the best predicted improvement over holding (percent of the
holding cost), as the controller ranks its samples (T-057 diag lines).

Usage: cem_study.py <run_dir> ... --times 1 3 6 [--variants _k1000 _k1000_cem]
                    [--seeds 20 21] [--port 7800] [--jobs 6]
A variant is a suffix to each run's own config.
"""
import argparse
import os
import os.path as op
import re
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor

import numpy as np

import score_runs as sr

HERE = op.dirname(op.abspath(__file__))
NUM = r"(inf|-?\d[\d.e+-]*)"
DIAG = re.compile(rf"^T-057 diag: sample (\d+) ee [-\d. e]+ hold {NUM} base {NUM} best (-?\d+) screen {NUM} cost {NUM}(?: force|$)")


def replay(job):
    run, variant, seed, times, port = job
    config = sr.describe(run)[2] + variant
    params = f"examples/deform/parameters/{config}/deform_controller_params.yaml"
    with tempfile.NamedTemporaryFile("r") as log:
        subprocess.run(["python3", op.join(HERE, "c3_replay.py"), run, "--c3-params", params, "--port", str(port),
                        "--seed", str(seed), "--controller-log", log.name, "--times", *map(str, times)],
                       cwd=op.join(HERE, "../../.."), stdout=subprocess.DEVNULL,
                       env=dict(os.environ, DEFORM_T039_DIAG="1", OMP_NUM_THREADS="4"), check=True)
        text = log.read()
    rows, best, hold0, ms = [], [], None, None
    for line in text.splitlines():
        m = DIAG.search(line)
        if m:
            i, hold, base, k, _, cost = m.groups()
            hold = float(hold)
            if int(i) == 0:
                hold0 = hold
            best.append(hold - min(float(base), float(cost) if int(k) >= 0 else np.inf))
        elif "T-057 diag" in line:
            raise ValueError(f"mangled line in {run} {variant}: {line[:200]}")
        elif line.startswith("T-061 hold: sample 0 "):  # there even while a stroke is committed
            hold0 = float(line.split()[5])
        elif line.startswith("T-066: search took"):
            ms = float(line.split()[3])
        elif line.startswith("REPLAY t"):
            if best and hold0:
                rows.append((run, variant, seed, round(float(line.split()[2]), 2), 100 * max(best) / hold0, hold0, ms))
            best, hold0, ms = [], None, None
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--times", type=float, nargs="+", default=[1, 3, 6, 12, 25, 50])
    ap.add_argument("--variants", nargs="+", default=["_k1000", "_k1000_cem", "_k1000_cemel"])
    ap.add_argument("--seeds", type=int, nargs="+", default=[20])
    ap.add_argument("--port", type=int, default=7800)
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args()
    jobs = [(r.rstrip("/"), v, s, a.times) for r in a.runs for v in a.variants for s in a.seeds]
    jobs = [(*j, a.port + 2 * k) for k, j in enumerate(jobs)]
    with ThreadPoolExecutor(a.jobs) as pool:
        rows = [r for rr in pool.map(replay, jobs) for r in rr]
    table = {}
    for run, v, s, t, g, h, ms in rows:
        table.setdefault((run, s, t), {})[v] = (g, ms)
    full = {k: d for k, d in table.items() if len(d) == len(a.variants)}
    print(f"{len(full)} states with all variants (of {len(table)}); best predicted improvement, % of the holding cost")
    for (run, s, t), d in sorted(full.items()):
        print(f"  {op.basename(run)} {sr.describe(run)[2].split('_surf')[0]:10} seed {s} t {t:5.1f} "
              + " ".join(f"{v or 'catalogue'} {d[v][0]:6.2f}" for v in a.variants))
    G = np.array([[d[v][0] for v in a.variants] for d in full.values()])
    for k, v in enumerate(a.variants):
        ms = [d[v][1] for d in full.values() if d[v][1]]
        print(f"{v or 'catalogue':10} mean {G[:, k].mean():6.2f}  median {np.median(G[:, k]):6.2f}  better than "
              f"{a.variants[0] or 'catalogue'} in {(G[:, k] > G[:, 0] + 1e-9).sum()} of {len(G)}"
              + (f"  search {np.median(ms):.0f} ms" if ms else ""))


if __name__ == "__main__":
    main()
