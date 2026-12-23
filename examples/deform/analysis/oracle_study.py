#!/usr/bin/env python3
"""T-072: planner strokes scored by the MPM simulator itself.

stroke_oracle (elastoplastic_drake) restarts the dough from logged particle
positions, at rest and without stress, and simulates one stroke.  Changes are
always taken relative to holding still from the same start, because the stress-
free dough first sinks a little under its own weight.

  validate   Is the restart good enough?  Strokes that a run executed are
             simulated along the logged tool path and compared with the log.
             --pd: they are simulated from the planner's reference and force
             with the robot model of its rollouts, which also tests that model.

Usage: oracle_study.py validate --out <dir> <run_dir> ...
"""
import argparse
import glob
import os
import os.path as op
import re
import subprocess
import sys

import numpy as np
from scipy.stats import spearmanr

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import node_motion_study as nm  # noqa: E402
from skin_cost_study import R_EE, at, decode_c3_output, lcm, sd, sr  # noqa: E402
from dairlib import lcmt_osc_output  # noqa: E402

SIM = op.expanduser("~/mpm_drake/elastoplastic_drake")
H = 0.25


def simulate(jobs, out, name, volume=2.16e-4):
    """jobs: (P0, duration, mass, kp, kd, rows of t x v f); returns a list of
    (final particles, tool path)."""
    os.makedirs(out, exist_ok=True)
    files, lines = {}, []
    for P0, T, mass, kp, kd, rows in jobs:
        if id(P0) not in files:
            files[id(P0)] = op.join(out, f"{name}_P{len(files)}.txt")
            np.savetxt(files[id(P0)], P0, fmt="%.7f")
        lines.append(f"{files[id(P0)]} {T} {mass} {kp} {kd} {len(rows)}")
        lines += [" ".join(f"{x:.7g}" for x in r) for r in rows]
    jf, of = op.join(out, name + "_jobs.txt"), op.join(out, name + ".bin")
    with open(jf, "w") as f:
        f.write("\n".join(lines) + "\n")
    with open(op.join(out, name + ".log"), "w") as log:
        subprocess.run(
            ["bash", "-ic", f"conda activate mpm_drake_env && cd {SIM} && exec "
             f"bazel-bin/examples/multibody/deformable/stroke_oracle --jobs={jf} --out={of}"],
            check=True, stdout=log, stderr=log, start_new_session=True)
    return read(of)


def read(path):
    b, off, arrays = open(path, "rb").read(), 0, []
    while off < len(b):
        n = int(np.frombuffer(b, "<i4", 1, off)[0])
        arrays.append(np.frombuffer(b, "<f4", 3 * n, off + 4).reshape(-1, 3).astype(float))
        off += 4 + 12 * n
    return list(zip(arrays[::2], arrays[1::2]))


def target_of(d):
    _, _, config, _, _ = sr.describe(d)
    name = sr.TARGETS[re.sub(r"_(surf|nv).*", "", config)]
    return sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, name + ".obj")))


def cost(target, P):
    """The planner's cost [mm^2]: T^2 plus the squared centroid offset."""
    return 1e6 * target.particle_distance(P)


def tool_path(d):
    T, X = [], []
    for e in lcm.EventLog(glob.glob(op.join(d, "simlog-*"))[0], "r"):
        if e.channel == "OSC_DEBUG_FRANKA":
            m = lcmt_osc_output.decode(e.data)
            T.append(m.utime * 1e-6)
            X.append(m.tracking_data[0].y)
    return np.array(T), list(np.array(X))


def plans_of(d):
    """utime [s] -> the plan at the tool's location: rows of t, x, v, f."""
    out = {}
    for e in lcm.EventLog(glob.glob(op.join(d, "simlog-*"))[0], "r"):
        if e.channel == "C3_DEBUG_CURR":
            m = decode_c3_output(e.data)
            x, u = m["x"], m["u"]
            v = x[30:33].T
            n = x.shape[1]
            rows = np.column_stack([0.05 * np.arange(n), x[:3].T, v, u[:, :n].T])
            # The message has knots 0 to N-1; knot N follows from the velocity.
            out[m["utime"] * 1e-6] = np.vstack(
                [rows, [0.05 * n, *(rows[-1, 1:4] + 0.05 * v[-1]), *v[-1], 0, 0, 0]])
    return out


def validate(a):
    rows = []
    for d in a.runs:
        mode, times, frames, _, _ = nm.load_run(d)
        T, X = tool_path(d)
        plans = plans_of(d) if a.pd else None
        target, jobs, info = target_of(d), [], []
        for t in sorted(mode):
            if not mode[t] or t + H > times[-1]:
                continue
            ts = np.arange(0, H + 1e-9, 0.01)
            ee = np.array([at(T, X, t + s) for s in ts])
            if np.linalg.norm(ee[-1] - ee[0]) < 3e-3:
                continue
            P0, P1 = at(times, frames, t), at(times, frames, t + H)
            if np.linalg.norm(P0 - ee[-1], axis=1).min() > R_EE - 0.002:
                continue
            v = np.vstack([np.zeros(3), np.diff(ee, axis=0) / 0.01])
            if a.pd:
                k = min(plans, key=lambda k: abs(k - t))
                if abs(k - t) > 0.01 or np.linalg.norm(plans[k][-1, 1:4] - ee[0]) < 3e-3:
                    continue
                plan = plans[k].copy()
                jobs.append((P0, H, 10, 2000, 200, plan))
            else:
                jobs.append((P0, H, 10, 2e4, 400, np.column_stack([ts, ee, v, 0 * v])))
            hold = np.array([[0, *ee[0], 0, 0, 0, 0, 0, 0]])
            jobs.append((P0, H, 10, 2e4, 400, hold))
            info.append((t, P0, P1, ee))
            if len(info) == a.max:
                break
        res = simulate(jobs, a.out, "val_" + op.basename(d.rstrip("/")))
        for (t, P0, P1, ee), (Ps, path), (Ph, _) in zip(info, res[::2], res[1::2]):
            u, us = P1 - P0, Ps - Ph
            near = np.linalg.norm(P0 - ee[-1], axis=1) < 0.03
            rows.append([t, 1e3 * np.linalg.norm(ee[-1] - ee[0]),
                         1e3 * np.abs(path[-1] - ee[-1]).max(),
                         *(1e3 * np.sqrt(np.mean(np.sum(w ** 2, 1))) for w in
                           (Ph - P0, u, us, u - us, u[near], (u - us)[near])),
                         cost(target, P1) - cost(target, P0),
                         cost(target, Ps) - cost(target, Ph)])
            print(op.basename(d.rstrip("/")), " ".join(f"{x:7.2f}" for x in rows[-1]), flush=True)
    R = np.array(rows)
    print("columns: t, tool travel, tracking error, hold motion, true motion, simulated motion,"
          " error, true near the tool, error near the tool [mm], true and simulated dT2 [mm^2]")
    print("rms   ", " ".join(f"{x:7.2f}" for x in np.sqrt(np.mean(R ** 2, 0))))
    print(f"{len(R)} strokes: dT2 rms error {np.sqrt(np.mean((R[:, 9] - R[:, 10]) ** 2)):.2f}, "
          f"rank corr {spearmanr(R[:, 9], R[:, 10])[0]:.2f}")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("stage", choices=["validate"])
    p.add_argument("runs", nargs="+")
    p.add_argument("--out", required=True)
    p.add_argument("--pd", action="store_true")
    p.add_argument("--max", type=int, default=1000)
    a = p.parse_args()
    globals()[a.stage](a)


if __name__ == "__main__":
    main()
