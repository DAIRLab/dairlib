#!/usr/bin/env python3
"""One line per lockstep run, scored against its config's target, then a
summary per (experiment, config).

For each run: T0 (at 0.5 s, before any contact), T at the end and the best T (two-sided surface RMS, mm),
time of the first T <= 6 mm, gap_closed, and the final height error H (mm) and
carving contrast C of height_error.py.  Runs are scored in parallel; ended
runs are cached in <run>/score.json (delete the file, or use --fresh, after
changing a metric).

The target mesh comes from the config name in the run's note, "[<config> seed
N]", or from the --greedy-mesh / --target-mesh in its note or driver, or from
--target.

Usage: score_runs.py <run_dir> [...] [--target groove_d20] [--every 1]
"""
import argparse
import glob
import json
import os
import multiprocessing as mp
import os.path as op
import re
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import shape_distance as sd  # noqa: E402
import shape_metrics as sm  # noqa: E402
from height_error import BIAS, HeightTarget  # noqa: E402

TARGET_DIR = op.join(op.dirname(op.abspath(__file__)), "..", "targets")
# config prefix (before the first "_surf" etc.) -> target mesh
TARGETS = {"groove": "groove_d20", "groove_x3": "groove_d20_x3",
           "cross_y3": "cross_d20_y3", "bowl_xy25": "bowl_d20_xy25",
           "cross": "cross_d20", "bowl": "bowl_d20", "flat75": "box_flat75",
           "flat75x3": "box_flat75_x3",
           "bar_x10_wall": "bar_x10_wall",
           "bar20L": "bar20_L", "bar20U": "bar20_U", "bar16L": "bar16_L",  # T-107
           "bar20Z": "bar20_Z", "bar20C": "bar20_C", "bar20V": "bar20_V",
           "bar20J": "bar20_J", "bar20S": "bar20_S", "bar20C230": "bar20_C230",
           **{f"bar28{c}": f"bar28_{c}" for c in ("C", "S", "J", "U", "S150", "N", "L", "V")}}  # T-112
FLOOR, SUCCESS = 4.5, 6.0
# T-018, targets named *_fine (215 cm^3): MPM grid of 0.9 cm, 3765 particles,
# so half the particle spacing and with it half the bias, and a floor of 2.6 mm
# (E-021).
FLOOR_FINE = 2.6
# T0 is taken here: the dough has dropped and settled (0.3 s), and no controller
# has touched it yet (SC3's first press can come before 1 s).
T_START = 0.5


def describe(run):
    info = open(op.join(run, "run_info.txt")).read()
    note = re.search(r"^note: (.*)$", info, re.M)
    note = note.group(1) if note else ""
    m = re.search(r"\[(\S+) seed (\d+)", note)
    config, seed = (m.group(1), int(m.group(2))) if m else ("", None)
    m = re.match(r"(E-\d+)", note)
    return note, m.group(1) if m else "-", config, seed, "\nended:" in info


def score(job):
    run, target_name, every, fresh = job
    note, exp, config, seed, ended = describe(run)
    if target_name is None:
        target_name = TARGETS.get(re.sub(r"_(surf|nv).*", "", config))
        if target_name and re.search(r"_fine(_|$)", config):
            target_name += "_fine"
        names = {v: v for v in TARGETS.values()}
        names.update({v + "_fine": v + "_fine" for v in TARGETS.values()})
        names.update({"flat75": "box_flat75", "flat75_x3": "box_flat75_x3"})
        for name, mesh in names.items():
            if target_name is None and re.search(rf"\b{name}\b", note):
                target_name = mesh
    if target_name is None:
        return dict(run=run, error=f"no target known for: {note}")
    cache = op.join(run, "score.json")
    if not fresh and op.exists(cache):
        out = json.load(open(cache))
        if (out["target"] == target_name and out["every"] == every
                and out.get("t_start") == T_START):
            return out
    target = sd.MeshTarget(
        sd.load_obj(op.join(TARGET_DIR, target_name + ".obj")))
    logs = glob.glob(op.join(run, "simlog-*"))
    frames = logs and sm.particle_frames(
        logs[0], sorted(set(np.arange(1, 1e3, every)) | {-1, T_START}))
    if not frames:
        return dict(run=run, error="no particle messages")
    t = [f[0] for f in frames]
    rms = [1e3 * float(np.sqrt(target.particle_distance(P))) for _, P in frames]
    hit = [ti for ti, r in zip(t, rms) if r <= SUCCESS]
    fine = target_name.endswith("_fine")
    H, C, _ = HeightTarget(target, bias=BIAS / 2 if fine else BIAS).score(frames[-1][1])
    out = dict(run=run, note=note, exp=exp, config=config, seed=seed,
               target=target_name, every=every, t_start=T_START,
               t_end=t[-1], T0=rms[0],
               Tf=rms[-1], Tmin=min(rms), success=hit[0] if hit else None,
               gap=(rms[0] - rms[-1]) / max(rms[0] - (FLOOR_FINE if fine else FLOOR), 1e-9),
               H=float(H), C=float(C), t=t, T=rms)
    if ended:
        tmp = f"{cache}.{os.getpid()}"  # another scorer may read the cache now
        with open(tmp, "w") as f:
            json.dump(out, f)
        os.replace(tmp, cache)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--target")
    ap.add_argument("--every", type=float, default=1.0)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--fresh", action="store_true")
    a = ap.parse_args()
    jobs = [(op.abspath(r), a.target, a.every, a.fresh) for r in a.runs]
    with mp.Pool(min(a.jobs, len(jobs))) as pool:
        res = pool.map(score, jobs, chunksize=1)
    print("run    exp    config                 seed  t_end   T0    Tf   Tmin"
          "  succ   gap     H     C")
    groups = {}
    for r in res:
        if "error" in r:
            print(op.basename(r["run"]), r["error"])
            continue
        s = "-" if r["success"] is None else f"{r['success']:.1f}"
        print(f"{op.basename(r['run'])} {r['exp']:6} {r['config'] or r['target']:22} "
              f"{r['seed'] if r['seed'] is not None else '-':>4} {r['t_end']:6.1f} "
              f"{r['T0']:5.1f} {r['Tf']:5.2f} {r['Tmin']:5.2f} {s:>5} "
              f"{r['gap']:5.2f} {r['H']:5.1f} {r['C']:5.2f}")
        if r["t_end"] >= 59:
            groups.setdefault((r["exp"], r["config"] or r["target"]), []).append(r)
    print("\nfinished runs: mean (min..max) per experiment and config")
    for (exp, config), rs in sorted(groups.items()):
        def f(k, d=2):
            v = [r[k] for r in rs]
            return f"{np.mean(v):.{d}f} ({min(v):.{d}f}..{max(v):.{d}f})"
        ok = [r["success"] for r in rs if r["success"] is not None]
        med = f", median {np.median(ok):.0f} s" if ok else ""
        print(f"{exp:6} {config:22} n={len(rs)} success {len(ok)}/{len(rs)}{med}"
              f" | T {f('Tf')} | gap {f('gap')} | H {f('H', 1)} | C {f('C')}")


if __name__ == "__main__":
    main()
