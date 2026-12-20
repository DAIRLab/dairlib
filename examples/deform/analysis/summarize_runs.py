#!/usr/bin/env python3
"""Tabulate summary.json (from analyze_run.py) across run directories.

Usage:
  python3 examples/deform/analysis/summarize_runs.py <run_dir> [<run_dir> ...]
  python3 examples/deform/analysis/summarize_runs.py /home/bibit/logs/2026/12_20_26/0000*

Prints one row per run (note from run_info.txt, success time, final errors,
mode statistics), then success counts grouped by the runs' sim/C3 arguments.
Runs without a summary.json are skipped; run analyze_run.py on them first.
"""
import collections
import json
import os
import re
import sys


def run_info(run_dir):
    info = {}
    path = os.path.join(run_dir, "run_info.txt")
    if os.path.exists(path):
        for line in open(path):
            key, _, value = line.partition(":")
            info[key.strip()] = value.strip()
    return info


def main(run_dirs):
    rows = []
    for run_dir in sorted(run_dirs):
        path = os.path.join(run_dir, "summary.json")
        if not os.path.exists(path):
            continue
        s = json.load(open(path))
        info = run_info(run_dir)
        condition = (info.get("sim_args", "") + " | " +
                     info.get("c3_args", "")).strip()
        rows.append((os.path.basename(run_dir.rstrip("/")), condition, s,
                     info.get("note", "")))

    print(f"{'run':>7} {'success_s':>9} {'mean_f':>6} {'max_f':>6} "
          f"{'sim_s':>6} {'c3_frac':>7} {'switch':>6}  condition")
    groups = collections.defaultdict(lambda: [0, 0])
    for name, condition, s, note in rows:
        success = s.get("first_success_s")
        # Group over seeds: the condition without its --seed.
        group = re.sub(r"\s*--seed=\S+", "", condition)
        groups[group][0] += success is not None
        groups[group][1] += 1
        print(f"{name:>7} "
              f"{'-' if success is None else f'{success:.1f}':>9} "
              f"{s['mean_node_error_cm']['final']:6.2f} "
              f"{s['max_node_error_cm']['final']:6.2f} "
              f"{s['sim_time_s'][1]:6.1f} "
              f"{s.get('fraction_c3_mode', float('nan')):7.2f} "
              f"{s.get('num_mode_switches', -1):6d}  {condition}")
    print("\nsuccesses / runs by condition (seeds pooled):")
    for condition, (n_success, n) in groups.items():
        print(f"  {n_success}/{n}  {condition}")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    main(sys.argv[1:])
