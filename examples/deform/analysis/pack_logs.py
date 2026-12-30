#!/usr/bin/env python3
"""T-103: make old simlogs 7 to 9 times smaller without losing anything.

pack    compresses the simlog of each run of the given days with zstd, compares
        the result with the original byte by byte, and only then removes the
        original.  Skipped: runs of experiments that paper_results.py or
        paper_figures.py name, runs younger than a day, and days before Dec 20, 2026.
unpack  restores the simlogs of the given runs, which the analysis scripts need
        (without it they stop with "list index out of range" at simlog-*).
The packed file is <run>/packed-simlog-<number>.zst; all other files stay.

Usage: pack_logs.py pack 12_20_26 12_21_26 ...  [--jobs 4] [--dry]
       pack_logs.py unpack <run_dir> ...
"""
import argparse
import glob
import os
import os.path as op
import re
import subprocess
import sys
import time
from multiprocessing.pool import ThreadPool

LOGS = "/home/bibit/logs"
HERE = op.dirname(op.abspath(__file__))


def used():
    out = set()
    for f in ("paper_results.py", "paper_figures.py"):
        s = open(op.join(HERE, f)).read()
        out |= set(re.findall(r"E-\d+", s))
        for a, b in re.findall(r"E-(\d+) to E-(\d+)", s):
            out |= {f"E-{i}" for i in range(int(a), int(b) + 1)}
    return out


def same(packed, log):
    d = subprocess.Popen(["zstd", "-q", "-d", "-c", packed], stdout=subprocess.PIPE)
    ok = subprocess.run(["cmp", "-s", "-", log], stdin=d.stdout).returncode == 0
    d.stdout.close()
    return d.wait() == 0 and ok


def pack(log):
    d, name = op.split(log)
    out = op.join(d, f"packed-{name}.zst")
    before = os.stat(log)
    subprocess.run(["nice", "-n", "15", "zstd", "-q", "-f", "-3", log, "-o", out + ".part"], check=True)
    after = os.stat(log)
    if (before.st_size, before.st_mtime) != (after.st_size, after.st_mtime) or not same(out + ".part", log):
        os.remove(out + ".part")
        return log, before.st_size, None
    os.utime(out + ".part", (before.st_atime, before.st_mtime))
    os.rename(out + ".part", out)
    os.remove(log)
    return log, before.st_size, op.getsize(out)


def unpack(run):
    for f in glob.glob(op.join(run, "packed-simlog-*.zst")):
        log = op.join(run, op.basename(f)[len("packed-"):-len(".zst")])
        subprocess.run(["zstd", "-q", "-d", f, "-o", log], check=True)
        assert same(f, log)
        os.remove(f)
        print("restored", log)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["pack", "unpack"])
    ap.add_argument("where", nargs="+")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--dry", action="store_true")
    a = ap.parse_args()
    if a.what == "unpack":
        sys.exit([unpack(r) for r in a.where] and None)
    keep, todo, kept = used(), [], 0
    for day in a.where:
        m, d, y = day.split("_")
        assert (y, m, d) >= ("26", "12", "20"), "not our runs"
        for log in sorted(glob.glob(op.join(LOGS, "20" + y, day, "*", "simlog-*"))):
            info = op.join(op.dirname(log), "run_info.txt")
            note = open(info, errors="ignore").read() if op.exists(info) else ""
            if set(re.findall(r"E-\d+", note)) & keep or time.time() - op.getmtime(log) < 86400:
                kept += 1
            else:
                todo.append(log)
    size = sum(map(op.getsize, todo)) / 1e9
    print(f"{len(todo)} logs to pack ({size:.1f} GB), {kept} kept as they are", flush=True)
    if not a.dry:
        n = s = 0
        for log, b, p in ThreadPool(a.jobs).imap_unordered(pack, todo):
            if p is None:
                print("NOT packed, the check failed:", log, flush=True)
                continue
            n, s = n + b, s + p
        print(f"packed {n / 1e9:.1f} GB into {s / 1e9:.1f} GB")
