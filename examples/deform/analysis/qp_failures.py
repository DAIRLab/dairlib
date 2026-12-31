#!/usr/bin/env python3
"""T-097: in which runs do the QPs of C3 become infeasible, how often, and do
two support nodes nearly meet then?

For each run of the experiments with more than --min infeasible QPs: their
number, the share of the controller's states in which an upper and a lower node
are closer than 3 mm (node_gaps.py), the smallest distance [mm], and the final T.

Usage: qp_failures.py E-392 ["E-393:SC3 final" ...] [--min 50] [--all]
"""
import argparse
import json
import multiprocessing as mp
import os.path as op
import re

import numpy as np

import run_dirs
from node_gaps import gaps


def look(a):
    d, note, least, every = a
    log = op.join(d, "proc_sampling_c3.txt")
    if "reached end time 60" not in open(op.join(d, "proc_simulator.txt"), errors="replace").read():
        return None
    n = open(log, errors="replace").read().count("InfeasibleConstraints")
    g = gaps(d)[1] if n > least or every else None
    s = op.join(d, "score.json")
    return note, d[-15:], n, g, json.load(open(s))["Tf"] if op.exists(s) else np.nan


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("exps", nargs="+")
    ap.add_argument("--min", type=int, default=50)
    ap.add_argument("--all", action="store_true", help="node distances of every run")
    a = ap.parse_args()
    todo = []
    for f in run_dirs.files("run_info.txt"):
        m = re.search(r"^note: ((E-\d+).*)$", open(f).read(), re.M)
        if m and run_dirs.of(dict(exp=m[2], note=m[1]), a.exps):
            todo.append((op.dirname(f), m[1], a.min, a.all))
    with mp.Pool(5) as pool:
        found = [r for r in pool.map(look, todo, chunksize=1) if r]
    bad = [r for r in found if r[2] > a.min]
    print(f"{len(found)} finished runs, {len(bad)} with more than {a.min} infeasible QPs")
    for note, d, n, g, T in (found if a.all else bad):
        print(f"{d} {n:7d} QPs, nodes < 3 mm in {100 * np.mean(g < 3):4.1f}% of the states, min {g.min():4.1f} mm, "
              f"T {T:5.2f} | {note.split(' [')[0]}, {note.split('[')[1].split('_')[0]}")


if __name__ == "__main__":
    main()
