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
  strokes    Replays logged states through the controller, which prints every
             stroke it scores (DEFORM_PRINT_STROKES), with the run's own
             configuration and with its ablations.
  simulate   Simulates the strokes of the run's own configuration.
  table      How well does each configuration rank the same strokes, and how
             much of the best stroke's gain does its first choice reach?
  materials  One table over the materials, after `table --material` for each.

The states are fixed in TIMES, before any result.  Gains are changes of the
planner's cost J = T^2 + (horizontal centroid offset)^2 [mm^2].

Usage: oracle_study.py validate [--pd] --out <dir> <run_dir> ...
       oracle_study.py strokes|simulate|table --out <dir> <run_dir> ...
"""
import argparse
import glob
import multiprocessing as mp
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
TIMES = [1, 3, 6, 10, 15, 22, 30, 45]
PARAMS = "examples/deform/parameters/{}/deform_controller_params.yaml"
# T-080: other materials; the model's constants scaled with them (the configuration of
# this name), or not.  _geomonly: the dough moves only by the imprint and the flow field, not
# with the nodes (it does not use the slide rule, see make_material_configs.sh).
MATERIALS = dict(friction05="--friction_scale=0.5", friction2="--friction_scale=2",
                 yield05="--yield_scale=0.5", yield2="--yield_scale=2")
VARIANTS = ["", "_rigiddent", "_k1000", "_k2", "_k1", "_oldmodel", "_geomonly", "_noflow",
            "_nocen", "_surfcost", "_nodecost", "_sumcost"]


def simulate(jobs, out, name, flags=""):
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
             f"bazel-bin/examples/multibody/deformable/stroke_oracle --batch=64 --jobs={jf} --out={of} {flags}"],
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


def config_of(d):
    return re.search(r"parameters/([^/]+)/", open(op.join(d, "run_info.txt")).read()
                     .split("c3_args:")[1]).group(1)


def replay(job):
    """One state in a fresh controller: with the same seed, the first plan draws
    the same samples in every configuration."""
    d, config, out, port, t = job
    name = op.basename(d.rstrip("/"))
    params = PARAMS.format(config_of(d) + config)
    if not op.exists(op.join(op.dirname(op.abspath(__file__)), "../../..", params)):
        return d, config, None, None
    log = op.join(out, f"{name}{config}_{t}.txt")
    subprocess.run([sys.executable, op.join(op.dirname(op.abspath(__file__)), "c3_replay.py"), d,
                    "--c3-params", params, "--port", str(port), "--controller-log", log,
                    "--seed", str(t), "--times", str(t)], check=True, stdout=subprocess.DEVNULL,
                   env=dict(os.environ, DEFORM_PRINT_STROKES="1"))
    text = open(log).read()
    S = [[float(x) for x in line.split()[1:]] for line in text.splitlines()
         if line.startswith("STROKE")]
    c = re.search(r"centroid from ([\d.]+) ([\d.]+)", text)
    return d, config, [[t] + x for x in S], [float(x) for x in c.groups()] if c else []


def strokes(a):
    os.makedirs(a.out, exist_ok=True)
    jobs = [(d, v, a.out, 7800 + i % 400, t) for i, (d, v, t) in
            enumerate((d, v, t) for d in a.runs for v in a.variants for t in (a.times or TIMES))]
    found = {}
    with mp.Pool(a.jobs) as pool:
        for d, v, S, c in pool.imap(replay, jobs):
            if S is not None:
                old = found.setdefault((d, v), ([], []))
                found[d, v] = (old[0] + S, c or old[1])
    for (d, v), (S, c) in found.items():
        np.savez(op.join(a.out, op.basename(d.rstrip("/")) + v + ".npz"), S=np.array(S), c=c)
        print(f"{op.basename(d.rstrip('/'))}{v}: {len(S)} strokes", flush=True)


def simulate_all(a):
    for d in a.runs:
        name = op.basename(d.rstrip("/"))
        S = np.load(op.join(a.out, name + ".npz"))["S"]
        _, times, frames, _, _ = nm.load_run(d)
        for t in np.unique(S[:, 0]):
            f = op.join(a.out, f"{name}{a.material}_sim_{t:06.2f}.npz")
            if op.exists(f) or (a.times and int(t) not in a.times):
                continue
            P0, jobs = at(times, frames, t), []
            up = np.array([[0, *(P0.mean(0) + [0, 0, 0.12]), *np.zeros(6)]])
            jobs.append((P0, H, 10, 2000, 200, up))  # nothing touches the dough
            for s in S[S[:, 0] == t]:
                xv, f_ = s[5:41].reshape(6, 6), np.vstack([s[41:56].reshape(5, 3), np.zeros(3)])
                rows = np.column_stack([0.05 * np.arange(6), xv, f_])
                rows[0, 4:7] = s[56:59]
                jobs.append((P0, H, 10, 2000, 200, rows))
            res = simulate(jobs, a.out, f"sim_{name}{a.material}", MATERIALS.get(a.material, ""))
            np.savez(f, P0=P0, P=np.array([r[0] for r in res], np.float32),
                     ee=np.array([r[1] for r in res], np.float32))
            print(f"{name}{a.material} t {t}: {len(res)} jobs", flush=True)


def gains(a, d):
    """Per state: true gain (T^2 and J) of every stroke, and S."""
    name = op.basename(d.rstrip("/"))
    z = np.load(op.join(a.out, name + ".npz"))
    target, out = target_of(d), {}
    for t in np.unique(z["S"][:, 0]):
        f = op.join(a.out, f"{name}{a.material}_sim_{t:06.2f}.npz")
        if not op.exists(f):
            continue
        g = f.replace("_sim_", "_gain_")
        if op.exists(g):
            out[t] = np.load(g)["g"]
            continue
        T2 = [(cost(target, p), 1e6 * np.sum((p[:, :2].mean(0) - z["c"]) ** 2))
              for p in np.load(f)["P"].astype(float)]
        T2 = np.array(T2)
        out[t] = T2[0] - T2[1:]
        np.savez(g, g=out[t])
    return z["S"], out


NAMES = [("", "Full method"), ("_rigiddent", "Rigid ninth node"),
         ("_oldmodel", "Model not calibrated"),
         ("_geomonly", "No node motion"),
         ("_noflow", "No flow field"), ("_nocen", "No centroid term"),
         ("_sumcost", "Cost summed over knots"), ("_surfcost", "9-node surface cost"),
         ("_nodecost", "Node cost")]


def write_tex(path, res, index):
    """Rows of the paper's table, all variants on the same states."""
    base, rng = dict(zip(index[""], res[""])), np.random.default_rng(0)
    A = np.array([base[k] for k in index["_noflow"]])
    late = A[:, 0] > 5
    lines = ["% written by dairlib examples/deform/analysis/oracle_study.py"]
    for v, name in NAMES:
        B = A if v == "" else res[v]
        assert v == "" or index[v] == index["_noflow"]
        i = rng.integers(len(A), size=(10000, len(A)))
        d = np.median(B[i, 1] - A[i, 1], 1)
        p, q = A[late], B[late]
        j = rng.integers(len(p), size=(10000, len(p)))
        e = 100 * (q[j, 2] - p[j, 2]).sum(1) / p[j, 3].sum(1)
        ci = lambda x, f: "$[{}, {}]$".format(*(format(y, f) for y in np.quantile(x, [.025, .975])))
        lines.append(f"{name} & {np.median(B[:, 1]):.2f} & {'--' if not v else ci(d, '.2f')} & "
                     f"${100 * q[:, 2].sum() / q[:, 3].sum():.0f}$ & "
                     f"{'--' if not v else ci(e, '.0f')} \\\\")
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")
    f = res[""]
    for n, m in (("t<5", f[:, 0] < 5), ("t>5", f[:, 0] > 5)):
        print(n, "best gain, median and quartiles [mm^2]", np.quantile(f[m][:, 3], [.5, .25, .75]),
              "gain of the first choice", np.median(f[m][:, 2]))


def table(a):
    with mp.Pool(a.jobs) as pool:
        truth = dict(zip(a.runs, pool.starmap(gains, [(a, d) for d in a.runs])))
    print("variant: states; rank correlation (median); share of the best gain reached by the"
          " first choice (median, pooled); how often the choice does harm")
    res, index = {}, {}
    for v in a.variants:
        rows, states = [], []
        for d in a.runs:
            S, G = truth[d]
            f = op.join(a.out, op.basename(d.rstrip("/")) + v + ".npz")
            if not op.exists(f):
                continue
            V = np.load(f)["S"]
            for t, g in G.items():
                s, w = S[S[:, 0] == t], V[np.abs(V[:, 0] - t) < 1e-3]
                key = {(int(x[1]), int(x[2]), *np.round(x[5:8], 4)): x for x in w}
                pick = [key.get((int(x[1]), int(x[2]), *np.round(x[5:8], 4))) for x in s]
                ok = np.array([p is not None for p in pick])
                if ok.mean() < 0.9:
                    print(f"  {d} {v} t {t}: only {ok.mean():.2f} of the strokes match")
                    continue
                pred = np.array([p[3] - p[4] for p in pick if p is not None])
                J = g.sum(1)[ok]
                i = np.argmax(pred)
                states.append((op.basename(d.rstrip("/")), t))
                rows.append((t, spearmanr(pred, J)[0], J[i], J.max(), J.mean(), g[ok][i, 0],
                             g[ok][:, 0].max(), (J > J[i]).mean()))
        if not rows:
            continue
        R = res[v] = np.array(rows)
        index[v] = states
        for name, m in (("all", R[:, 0] > 0), ("t<5", R[:, 0] < 5), ("t>5", R[:, 0] > 5)):
            q = R[m]
            if not len(q):
                continue
            print(f"{v or 'surf22':12s} {name:4s} n {len(q):3d}  rank {np.nanmedian(q[:, 1]):5.2f}"
                  f"  share median {np.median(q[:, 2] / q[:, 3]):5.2f} pooled {q[:, 2].sum() / q[:, 3].sum():5.2f}"
                  f"  mean stroke {q[:, 4].sum() / q[:, 3].sum():5.2f}  harm {np.mean(q[:, 2] < 0):4.2f}"
                  f"  better strokes {np.median(q[:, 7]):4.2f}")
    print(f"paired with {a.ref or 'the full planner'} on the same states: difference of the median rank"
          " correlation and of the pooled share, 95 % intervals over states")
    rng = np.random.default_rng(0)
    for v in [v for v in res if v != a.ref]:
        base = {k: x for k, x in zip(index[a.ref], res[a.ref])}
        A, B = np.array([base[k] for k in index[v]]), res[v]
        for name, m in (("all", A[:, 0] > 0), ("t<5", A[:, 0] < 5), ("t>5", A[:, 0] > 5)):
            p, q = A[m], B[m]
            if len(p) < 3:
                continue
            i = rng.integers(len(p), size=(4000, len(p)))
            dr = np.median(q[i, 1] - p[i, 1], 1)
            ds = (q[i, 2].sum(1) - p[i, 2].sum(1)) / p[i, 3].sum(1)
            print(f"{v:12s} {name:4s} n {len(p):3d}  rank {np.median(q[:, 1] - p[:, 1]):6.2f} "
                  f"[{np.quantile(dr, .025):5.2f}, {np.quantile(dr, .975):5.2f}]  share "
                  f"{(q[:, 2] - p[:, 2]).sum() / p[:, 3].sum():6.2f} "
                  f"[{np.quantile(ds, .025):5.2f}, {np.quantile(ds, .975):5.2f}]")
    if a.tex:
        write_tex(a.tex, res, index)
    np.savez(op.join(a.out, f"table{a.material}.npz"), **{"v" + k: r for k, r in res.items()})


def materials(a):
    """Table over the materials, states after 5 s, from the files that `table` wrote: gain and
    harm of the first choice with rescaled constants, with the old ones, and without node motion."""
    names = [("", "As fitted"), ("friction05", r"Friction $\times 0.5$"),
             ("friction2", r"Friction $\times 2$"), ("yield05", r"Yield $\times 0.5$"),
             ("yield2", r"Yield $\times 2$")]
    lines = []
    for m, name in names:
        z = np.load(op.join(a.out, f"table{m}.npz"))
        cells = [name]
        for v in ("_" + m if m else "", "", "_geomonly"):
            q = z["v" + v]
            q = q[q[:, 0] > 5]
            cells.append(f"${np.nanmedian(q[:, 1]):.2f}$ & ${100 * q[:, 2].sum() / q[:, 3].sum():.0f}$"
                         f" & ${100 * np.mean(q[:, 2] < 0):.0f}$")
        print(len(q), cells)
        lines.append(" & ".join(cells) + r" \\")
    if a.tex:
        open(a.tex, "w").write("\n".join(lines) + "\n")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("stage", choices=["validate", "strokes", "simulate", "table", "materials"])
    p.add_argument("runs", nargs="+")
    p.add_argument("--out", required=True)
    p.add_argument("--jobs", type=int, default=3)
    p.add_argument("--tex")
    p.add_argument("--material", default="", choices=["", *MATERIALS])
    p.add_argument("--variants", nargs="+", default=VARIANTS)
    p.add_argument("--ref", default="", help="variant that the others are paired with")
    p.add_argument("--times", nargs="+", type=int)
    p.add_argument("--pd", action="store_true")
    p.add_argument("--max", type=int, default=1000)
    a = p.parse_args()
    dict(validate=validate, strokes=strokes, simulate=simulate_all, table=table,
         materials=materials)[a.stage](a)


if __name__ == "__main__":
    main()
