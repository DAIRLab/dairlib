#!/usr/bin/env python3
"""T-092: scores runs that shape one piece of dough into several targets in a
row (goal_sequence in the run's goal_params.yaml), each phase against its own
target with the metrics of score_runs.py.

One line per run and phase:
  T0      T when the phase starts [mm] (the first at 0.5 s, before any contact)
  Tf Tmin at the end of the phase, and the lowest in it
  succ    seconds from the start of the phase to the first T <= 6 mm
  H C     height error and carving contrast at the end of the phase
Then the mean of each phase per (experiment, config).  A phase that the run did
not finish is marked * and left out of the means.  Ended runs are cached in
<run>/score_sequence.json.

Usage: score_sequence.py <run_dir> [...] [--every 1] [--jobs 8] [--fresh]
       [--last 180]   the last target lasts this long [s] (default: as the one before)
"""
import argparse
import glob
import json
import multiprocessing as mp
import os
import os.path as op
import sys

import numpy as np
import yaml

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import shape_distance as sd  # noqa: E402
import shape_metrics as sm  # noqa: E402
from height_error import BIAS, HeightTarget  # noqa: E402
from score_runs import SUCCESS, T_START, TARGET_DIR, describe  # noqa: E402


def phases(run):
    """[(start time, mesh name)] from the run's copy of its parameters."""
    params = op.join(run, "c3_params_override")
    with open(op.join(params, "elastoplastic_sc3_options.yaml")) as f:
        out = [(0.0, yaml.safe_load(f)["target_mesh_file"])]
    with open(op.join(params, "goal_params.yaml")) as f:
        for p in yaml.safe_load(f).get("goal_sequence") or []:
            out.append((float(p["start_time"]), p["target_mesh_file"]))
    return [(t, op.splitext(op.basename(m))[0]) for t, m in out]


def score(job):
    run, every, fresh, last = job
    note, exp, config, seed, ended = describe(run)
    cache = op.join(run, "score_sequence.json")
    if not fresh and op.exists(cache):
        out = json.load(open(cache))
        if out["every"] == every and out.get("last") == last:
            return out
    todo = phases(run)
    # All phases last as long as the one before; the last one too.
    length = todo[-1][0] - todo[-2][0] if len(todo) > 1 else 60.0
    ends = [t for t, _ in todo[1:]] + [todo[-1][0] + (last or length)]
    logs = glob.glob(op.join(run, "simlog-*"))
    times = sorted(set(np.arange(1, ends[-1] + 1e-6, every)) | {T_START, -1})
    frames = logs and sm.particle_frames(logs[0], times)
    if not frames:
        return dict(run=run, error="no particle messages")
    rows = []
    for (start, name), end in zip(todo, ends):
        inside = [(t, P) for t, P in frames
                  if max(start, T_START) - 1e-3 <= t <= end + 0.05]
        if not inside:
            break
        target = sd.MeshTarget(sd.load_obj(op.join(TARGET_DIR, name + ".obj")))
        T = [1e3 * float(np.sqrt(target.particle_distance(P)))
             for _, P in inside]
        hit = [t - start for (t, _), x in zip(inside, T) if x <= SUCCESS]
        H, C, _ = HeightTarget(target, bias=BIAS).score(inside[-1][1])
        rows.append(dict(target=name, start=start,
                         done=inside[-1][0] >= end - 1.5 * every, T0=T[0],
                         Tf=T[-1], Tmin=min(T),
                         success=hit[0] if hit else None, H=float(H),
                         C=float(C), t=[t for t, _ in inside], T=T))
    out = dict(run=op.abspath(run), note=note, exp=exp, config=config,
               seed=seed, every=every, last=last, phases=rows)
    if ended:
        tmp = f"{cache}.{os.getpid()}"
        with open(tmp, "w") as f:
            json.dump(out, f)
        os.replace(tmp, cache)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--every", type=float, default=1.0)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--fresh", action="store_true")
    ap.add_argument("--last", type=float)
    a = ap.parse_args()
    jobs = [(r.rstrip("/"), a.every, a.fresh, a.last) for r in a.runs]
    with mp.Pool(min(a.jobs, len(jobs))) as pool:
        res = pool.map(score, jobs, chunksize=1)
    print("run    exp    seed phase target             T0    Tf   Tmin  succ"
          "     H     C")
    groups = {}
    for r in res:
        if "error" in r:
            print(op.basename(r["run"]), r["error"])
            continue
        for k, p in enumerate(r["phases"]):
            s = "-" if p["success"] is None else f"{p['success']:.1f}"
            print(f"{op.basename(r['run'])} {r['exp']:6} {r['seed']!s:>4} {k:>4}"
                  f"{' ' if p['done'] else '*'} {p['target']:16} {p['T0']:5.1f} "
                  f"{p['Tf']:5.2f} {p['Tmin']:5.2f} {s:>5} {p['H']:5.1f} "
                  f"{p['C']:5.2f}")
            if p["done"]:
                groups.setdefault((r["exp"], r["config"], k, p["target"]),
                                  []).append(p)
    print("\nfinished phases: mean (min..max)")
    for (exp, config, k, target), ps in sorted(groups.items()):
        v = [p["Tf"] for p in ps]
        ok = [p["success"] for p in ps if p["success"] is not None]
        med = f", median {np.median(ok):.0f} s" if ok else ""
        print(f"{exp:6} {config} phase {k} {target:14} n={len(ps)} success "
              f"{len(ok)}/{len(ps)}{med} | T {np.mean(v):.2f} ({min(v):.2f}.."
              f"{max(v):.2f}) | C {np.mean([p['C'] for p in ps]):.2f}")


if __name__ == "__main__":
    main()
