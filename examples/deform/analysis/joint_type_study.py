#!/usr/bin/env python3
"""T-004: which joint type should connect the nodes of the reduced model?

Compares rigid, elastic, plastic, series elastoplastic (spring and slider in
series) and parallel elastoplastic (spring beside the slider) joints in the
repaired reduced model, on strokes that the planner executed in the simulator.
The cached states are those of node_motion_study.py (--replay).  Two horizons:
  plan   one plan, 0.25 s; it ends while the tool is still in contact;
  visit  one whole visit to a location, from the first contact until the tool
         has left the dough, which shows what stays after unloading.
In both, the EE follows its true path and the model is built once, from the
particles at the start.  All joints of the network and of p have the same type.

One LCP covers all types.  With net joint force s = s+ - s-, slider speed g,
yield force Y, spring k_s in series and k_p in parallel to the slider:
  0 <= s+-  _|_  g +- (J v' + (s - s_prev) / (k_s dt)) >= 0
  0 <= g    _|_  Y + c g - s+ - s- >= 0
and k_p enters the mass matrix (implicit spring).  Y = inf: elastic.
1 / k_s = 0: plastic.  s starts at the joint forces of the dough at rest, so
that a spring does not sag under the weight that it already carries.

Usage: joint_type_study.py extract --cache <node_motion cache> --out <dir> <run_dir> ...
       joint_type_study.py eval --out <dir> --split train|test [--fit] [--jobs 6]
"""
import os
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
import argparse
import functools
import glob
import multiprocessing as mp
import os.path as op

import numpy as np
from scipy.stats import spearmanr

import node_motion_study as nm
import flow_field_study as ff
from skin_cost_study import R_EE, at, lcm, sd, skin, sr
from dairlib import lcmt_osc_output

DT = nm.DT
PRESSURE = 1.8e3            # dent yield pressure [Pa], from one test press
YIELD_STRAIN = 0.05         # of the simulated material: k_s = Y / (0.05 l)
FIELD = [2.28, 3.53, 2.97, 1.01, 1.54, 3.18, 7.1e-5]  # surf22
CLEAR = 0.005               # gap at which the tool has left the dough [m]


# ---------------------------------------------------------------- extraction
def extract(job):
    d, cache, out = job
    z = np.load(op.join(cache, op.basename(d) + ".npz"))
    mode, times, frames, _, _ = nm.load_run(d)
    T, X = [], []
    for e in lcm.EventLog(glob.glob(op.join(d, "simlog-*"))[0], "r"):
        if e.channel == "OSC_DEBUG_FRANKA":
            m = lcmt_osc_output.decode(e.data)
            T.append(m.utime * 1e-6)
            X.append(m.tracking_data[0].y)
    T, X = np.array(T), list(np.array(X))
    steps = np.array(sorted(mode))
    rows = []
    for i, t in enumerate(z["t"]):
        k = np.argmin(np.abs(steps - t))
        if k and mode[steps[k - 1]]:
            continue  # not the first plan of its visit
        # until the tool has been in contact and is clear again for 0.2 s
        ee, touched, clear, end = [], False, 0, None
        for j in range(60):
            s = t + j * DT
            if s > times[-1] - 0.2:
                break
            ee.append(at(T, X, s))
            P = at(times, frames, s)
            gap = np.linalg.norm(P - ee[-1], axis=1).min() - R_EE
            touched |= gap < 0.001
            clear = clear + 1 if touched and gap > CLEAR else 0
            if clear == 4:
                end = j
                break
        if end is None:
            continue
        ee = np.array(ee)
        rows.append(dict(i=i, t=t, end=end, ee=np.vstack([ee, np.full((60 - len(ee), 3), np.nan)]),
                         P0=at(times, frames, t), P1=at(times, frames, t + end * DT),
                         PL=[at(times, frames, t + j * DT) for j in range(0, 31, 1)
                             if t + j * DT < times[-1]][:end + 1]))
    # the cloud at the end of loading: where the tool is deepest in P0
    for r in rows:
        ee = r["ee"][:r["end"] + 1]
        r["load"] = load_end(r["P0"], ee)
        r["Pload"] = r.pop("PL")[min(r["load"], 30)] if r["load"] <= 30 else r["P1"]
    np.savez(op.join(out, "visits_" + op.basename(d) + ".npz"),
             **{k: np.array([r[k] for r in rows]) for k in rows[0]} if rows else {})
    return f"{op.basename(d)}: {len(z['t'])} steps, {len(rows)} visits"


def load_end(P0, ee):
    """Knot at the end of the stroke: farthest along the direction of travel
    from the first knot to the knot deepest in the original dough."""
    depth = np.array([R_EE - np.linalg.norm(P0 - c, axis=1).min() for c in ee])
    k = int(np.argmax(depth))
    e = ee[k] - ee[0]
    if np.linalg.norm(e) < 1e-3:
        return k
    return int(np.argmax((ee - ee[0]) @ (e / np.linalg.norm(e))))


# --------------------------------------------------------------------- model
def lcp_step(M, vf, contacts, J, Y, flow, cs, kp, x, s_prev):
    """One time step; returns v' and the net joint forces."""
    C, o = contacts
    ni, nq, nc, sc = len(Y), len(vf), len(o), 0.1
    Minv = M.Mi
    K = np.vstack([C, np.zeros((ni, nq)), np.repeat(J, 2, axis=0) * np.tile([1, -1], ni)[:, None]])
    if np.any(kp):
        Meff = np.diag(1 / M.Mi) + DT ** 2 * J.T @ (kp[:, None] * J)
        W = np.linalg.solve(Meff, np.column_stack([DT * K.T, vf / M.Mi - DT * J.T @ (kp * x)]))
        KW, vf = W[:, :-1], W[:, -1]
    else:
        KW = DT * Minv[:, None] * K.T
    G = K @ KW
    q = np.concatenate([o, sc * Y, np.zeros(2 * ni)]) + K @ vf
    j = np.arange(ni)
    p, n, g = nc + ni + 2 * j, nc + ni + 2 * j + 1, nc + j
    G[g, p] = G[g, n] = -sc
    G[p, g] = G[n, g] = 1
    G[g, g] = sc * flow
    for a, b, w in ((p, p, 1), (p, n, -1), (n, n, 1), (n, p, -1)):
        G[a, b] += w * cs / DT
    q[p] -= s_prev * cs / DT
    q[n] += s_prev * cs / DT
    lam = solve(G, q)
    if lam is None:
        return None, None
    return vf + KW @ lam, lam[p] - lam[n]


def solve(G, q):
    """Lemke; after a failed (degenerate) pivot, again with q moved by up to
    1e-7, accepted only if the result solves the original LCP."""
    lam, _ = nm.lemke(G, q)
    rng = np.random.default_rng(0)
    for _ in range(5):
        if lam is not None:
            w = G @ lam + q
            if max(-w.min(), -lam.min(), np.abs(np.minimum(w, lam)).max()) < 1e-5:
                return lam
        lam, _ = nm.lemke(G, q + 1e-7 * rng.random(len(q)))
    return None


def rollout(M, ee, P0, dent, network, load, static):
    """dent, network: dicts with Y (factor on the calibrated yield force), k_s
    and k_p.  For the network k_* are factors on the material's stiffness, for
    p they are in N/m along the stroke.  Returns node and p paths, or None."""
    nq = M.nq
    q, v = M.x0[:nq].copy(), np.zeros(nq)
    q[:3] = ee[0]
    # p and its joints, as in Model.rollout(soft=0.004)
    r = P0 - q[:3]
    l = np.linalg.norm(r, axis=1)
    w = np.exp(-(l - l.min()) / 0.004)
    u = (w[:, None] * r).sum(0)
    q[27:30] = q[:3] + l.min() * u / np.linalg.norm(u)
    J = M.J.copy()
    for j in M.dent:
        a = [k for k in np.where(np.abs(M.J[j]).reshape(-1, 3).sum(1) > 1e-6)[0] if k != 9][0]
        n = q[3 * a:3 * a + 3] - q[27:30]
        n /= np.linalg.norm(n)
        J[j] = 0
        J[j, 3 * a:3 * a + 3], J[j, 27:30] = n, -n
    e = ee[load] - ee[0]
    e /= np.linalg.norm(e)
    de, net = M.dent, np.setdiff1d(np.arange(len(M.Y)), M.dent)
    along = np.abs(J[de][:, 27:30] @ e)

    Y, cs, kp = M.Y.copy(), np.zeros(len(M.Y)), np.zeros(len(M.Y))
    # M.Y is 8 times the material's yield force; k = Y / (0.05 l)
    ends = [np.where(np.abs(M.J[j]).reshape(-1, 3).sum(1) > 1e-6)[0] for j in net]
    length = np.array([np.linalg.norm(q[3 * a:3 * a + 3] - q[3 * b:3 * b + 3]) for a, b in ends])
    k_mat = M.Y[net] / 8 / (YIELD_STRAIN * length)
    Y[net] = M.Y[net] * network.get("Y", 1.0)
    cs[net] = 1 / (k_mat * network["k_s"]) if network.get("k_s") else 0
    kp[net] = k_mat * network.get("k_p", 0)
    cs[de] = (along ** 2).sum() / dent["k_s"] if dent.get("k_s") else 0
    kp[de] = dent.get("k_p", 0) / (along ** 2).sum()

    mu, z_rest = 0.78, P0[:, 2].min()
    g = np.zeros(nq)
    g[5::3] = -9.81
    low = np.argsort(M.x0[5:27:3])[:4]
    up = np.array([0, 0, 1.0])

    def contacts(tool=True):
        rows, off = [], []
        if tool:
            n = q[:3] - q[27:30]
            gap = np.linalg.norm(n)
            R, o = M.contact(0, n / gap, 1.0, gap - R_EE + 0.0005, a=27)
            rows.append(R), off.append(o)
        for i in low:
            R, o = M.contact(3 + 3 * i, up, mu, q[5 + 3 * i] - M.x0[5 + 3 * i])
            rows.append(R), off.append(o)
        R, o = M.contact(27, up, mu, q[29] - z_rest)
        rows.append(R), off.append(o)
        return np.vstack(rows), np.concatenate(off)

    n_j = len(Y)
    s = np.zeros(n_j)
    if np.any(cs):  # joint forces of the dough at rest, without the tool
        vf = g * DT
        vf[:3] = 0
        _, s = lcp_step(M, vf, contacts(False), J, np.full(n_j, 1e5), np.ones(n_j),
                        np.zeros(n_j), np.zeros(n_j), np.zeros(n_j), s)
        if s is None:
            return None
    s0, x, area = s.copy(), np.zeros(n_j), 0.0
    N, Q = [q[3:27].copy()], [q[27:30].copy()]
    for k in range(len(ee) - 1):
        moved = 0 if static else (q[3:27] - M.x0[3:27]).reshape(8, 3).mean(0)
        if k < load:  # a dent does not lose its strength when the tool leaves
            area = max(area, nm.contact_area(P0 + moved, ee[k + 1], e))
        Yk = Y.copy()
        Yk[de] = dent.get("Y", 1.0) * max(PRESSURE * area, 0.3) / along.sum()
        vf = v + g * DT
        vf[:3] = (ee[k + 1] - q[:3]) / DT
        v, s = lcp_step(M, vf, contacts(), J, Yk, np.ones(n_j), cs, kp, x, s)
        if v is None:
            return None
        q = q + DT * v
        x = x + DT * (J @ v)
        N.append(q[3:27].copy()), Q.append(q[27:30].copy())
    return np.array(N).reshape(-1, 8, 3), np.array(Q)


def predict_cloud(P0, ee, load, n, p):
    """Predicted particles at the end; the dent follows p when p springs back."""
    e = ee[load] - ee[0]
    e /= np.linalg.norm(e)
    w = ((p - p[0]) - (n - n[0]).mean(1)) @ e       # dent depth over time
    back = max(0.0, w[:load + 1].max() - w[-1]) if load < len(ee) - 1 else 0.0
    G, D = ff.field_predict(FIELD, P0, n[0], n[load], ee[:load + 1] - back * e)
    return skin(G, n[load], n[-1]), D, back


def surface(P, c, e, r=0.010):
    """Where the dough begins along e, on the axis of the stroke through c."""
    q = P - c
    s = q @ e
    near = (q ** 2).sum(1) - s ** 2 < r ** 2
    return s[near].min() if near.any() else np.nan


# ---------------------------------------------------------------- evaluation
GRID_DIR = None


@functools.lru_cache(None)
def target(name):
    """T^2 [mm^2] of a cloud; the depth outside the target from a 2.5 mm grid."""
    f = op.join(GRID_DIR, f"grid_{name}.npz")
    if not op.exists(f):
        _, g = ff.depth_grid(name)
        np.savez(f, *g)
    z = np.load(f)
    ff.GRIDS[name] = [z[k] for k in z.files]
    return lambda P: ff.t2(name, P)


RIG = 1e5
def variants(ke, kse, kpe):
    return {
        "rigid": (dict(Y=RIG), dict(Y=RIG)),
        "elastic": (dict(Y=RIG, k_s=ke), dict(Y=RIG, k_s=8.0)),
        "plastic": (dict(), dict()),
        "series": (dict(k_s=kse), dict(k_s=8.0)),
        "series, soft": (dict(k_s=400.0), dict(k_s=8.0)),
        "parallel": (dict(k_p=kpe), dict(k_p=8.0)),
        # network at the strength and stiffness of the material (not 8 times)
        "elastic, 1x": (dict(Y=RIG, k_s=ke), dict(Y=RIG, k_s=1.0)),
        "plastic, 1x": (dict(), dict(Y=1 / 8)),
        "series, 1x": (dict(k_s=kse), dict(Y=1 / 8, k_s=1.0)),
    }


FIT = {
    **{f"elastic {k}": (dict(Y=RIG, k_s=k), dict(Y=RIG, k_s=8.0)) for k in (25, 50, 100, 200, 400, 800)},
    "plastic": (dict(), dict()),
    **{f"series {k}": (dict(k_s=k), dict(k_s=8.0)) for k in (100, 200, 400, 800, 1600)},
    **{f"parallel {k}": (dict(k_p=k), dict(k_p=8.0)) for k in (12, 25, 50, 100, 200)},
}
SET = {}


def evaluate(job):
    cache, vis, i, horizon = job
    z, w = np.load(cache), np.load(vis)
    name = nm.sr.TARGETS[nm.re.sub(r"_(surf|nv).*", "", str(z["config"]))]
    t2 = target(name)
    if horizon == "plan":
        P0, P1, ee, k = z["P0"][i], z["P1"][i], z["ee"][i], i
        load, Pl = len(ee) - 1, P1
        t = z["t"][i]
    else:
        end, load, k = int(w["end"][i]), int(w["load"][i]), int(w["i"][i])
        P0, P1, Pl, ee, t = w["P0"][i], w["P1"][i], w["Pload"][i], w["ee"][i][:end + 1], w["t"][i]
    e = ee[load] - ee[0]
    L = np.linalg.norm(e)
    if L < 3e-3:
        return None
    e /= L
    bend = np.linalg.norm(np.cross(ee[:load + 1] - ee[0], e), axis=1).max() / L
    press = -e[2] >= 0.7
    h = np.array([0, 0, 1.0]) if press else np.r_[e[:2], 0] / np.linalg.norm(e[:2])
    b, c0, sf0 = t2(P0), P0.mean(0), surface(P0, ee[load], e)
    meas = lambda P: [(P.mean(0) - c0) @ h, t2(P) - b, surface(P, ee[load], e) - sf0]
    row = [press, t, bend, len(ee) - 1, *meas(P1), surface(Pl, ee[load], e) - sf0,
           int(op.basename(cache)[:-4])]
    M = nm.Model(z, k)
    for dent, net in SET.values():
        r = rollout(M, ee, P0, dent, net, load, static=horizon == "plan")
        if r is None or not np.isfinite(r[0]).all():
            row += [np.nan] * 5
            continue
        G, D, back = predict_cloud(P0, ee, load, *r)
        m = meas(G)
        m[1] -= 1e6 * FIELD[6] * D
        row += [*m, 1e3 * np.sqrt(((G - P1) ** 2).sum(1).mean()), back]
    return row


H, W = 9, 5


def table(R, names):
    rms = lambda x: np.sqrt(np.nanmean(x ** 2))
    solved = np.isfinite(R[:, H::W]).all(1)  # the same strokes for all types
    print(f"{(~solved).sum()} strokes left out because a type has no solution")
    R = R[solved]
    early = R[:, 1] < 5
    groups = (("all", R[:, 0] >= 0), ("presses", R[:, 0] == 1),
              ("pushes, t < 5 s", (R[:, 0] == 0) & early),
              ("pushes, 5 s on", (R[:, 0] == 0) & ~early))
    for label, m in groups:
        A = R[m]
        if len(A) < 5:
            continue
        print(f"\n{label}: {len(A)} strokes; true: shift {1e3 * A[:, 4].mean():.2f} mm, dT2 "
              f"{A[:, 5].mean():.2f} mm^2, surface {1e3 * np.nanmean(A[:, 6]):.2f} mm at the end, "
              f"{1e3 * np.nanmean(A[:, 7]):.2f} at the end of the stroke")
        for k, n in enumerate(names):
            s, d, f, pe, back = A[:, H + W * k:H + W * (k + 1)].T
            ok = np.isfinite(s)
            print(f"  {n:14} shift err {1e3 * rms(s - A[:, 4]):5.2f} mm | dT2 err {rms(d - A[:, 5]):6.2f}, "
                  f"mean {np.nanmean(d):7.2f}, rank {spearmanr(d[ok], A[ok, 5]).statistic:5.2f} | surface "
                  f"{1e3 * np.nanmean(f):5.2f}, err {1e3 * rms(f - A[:, 6]):5.2f} mm | particles "
                  f"rms {rms(pe):.2f}, median {np.nanmedian(pe):.2f} mm | springs back {1e3 * np.nanmean(back):.2f} mm"
                  )


def main():
    global SET
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("what", choices=["extract", "eval", "report"],
                    help="report: print the saved rows of an earlier eval")
    ap.add_argument("runs", nargs="*")
    ap.add_argument("--cache", default="/home/bibit/logs/t060_cache")
    ap.add_argument("--out", required=True)
    ap.add_argument("--split", choices=["train", "test"], default="test")
    ap.add_argument("--fit", action="store_true", help="stiffness grid instead of the final table")
    ap.add_argument("--k", type=float, nargs=3, default=[50, 1600, 12],
                    help="dent stiffness of elastic, series, parallel [N/m]; default: lowest rms particle error\n"
                         "after a visit on the training runs (series and parallel end at the plastic limit)")
    ap.add_argument("--horizons", nargs="+", default=["plan", "visit"])
    ap.add_argument("--every", type=int, default=1)
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--tex", help="with report: write the paper's table here")
    ap.add_argument("--no-field", action="store_true",
                    help="node motion and imprint only (the flow field was fitted with plastic joints)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    global GRID_DIR, FIELD
    GRID_DIR = a.out
    if a.no_field:
        FIELD = [0, 0, 2.97, 1.01, 1.54, 3.18, 0]
    if a.what == "extract":
        with mp.Pool(a.jobs) as pool:
            for s in pool.imap_unordered(extract, [(r.rstrip("/"), a.cache, a.out) for r in a.runs]):
                print(s, flush=True)
        return
    SET = FIT if a.fit else variants(*a.k)
    if a.tex:
        return write_tex(a.out, a.tex)
    files = sorted(glob.glob(op.join(a.cache, "0*.npz")))
    files = files[::2] if a.split == "train" else files[1::2]
    for hz in a.horizons:
        saved = op.join(a.out, f"rows_{hz}_{a.split}{'_fit' if a.fit else ''}{'_nofield' if a.no_field else ''}.npy")
        if a.what == "report":
            show(np.load(saved), hz, a.split)
            continue
        jobs = []
        for f in files:
            v = op.join(a.out, "visits_" + op.basename(f))
            n = len(np.load(f)["t"]) if hz == "plan" else len(np.load(v)["t"])
            jobs += [(f, v, i, hz) for i in range(n)]
        jobs = jobs[::a.every]
        with mp.Pool(a.jobs) as pool:
            rows = [r for r in pool.map(evaluate, jobs, chunksize=2) if r is not None]
        R = np.array(rows, float)
        np.save(saved, R)
        show(R, hz, a.split)


def show(R, hz, split):
    straight = R[:, 2] < 0.3
    print(f"\n===== {hz}, {split}: {len(R)} strokes, {(~straight).sum()} bent ones left out, "
          f"{R[straight, 3].mean() * DT:.2f} s on average")
    table(R[straight], list(SET))
    if "plastic" in SET and "rigid" in SET:
        bootstrap(R[straight], list(SET))


def write_tex(out, tex):
    """Rows: joint type.  Columns: error of dT^2 and rank correlation over one
    plan and over a visit; for presses, error of the surface after release and
    how far the dent springs back."""
    names, lines = list(SET), ["% written by dairlib examples/deform/analysis/joint_type_study.py"]
    data = {}
    for hz in ("plan", "visit"):
        R = np.load(op.join(out, f"rows_{hz}_test.npy"))
        data[hz] = R[(R[:, 2] < 0.3) & np.isfinite(R[:, H::W]).all(1)]
    V = data["visit"]
    A = V[V[:, 0] == 1]
    rms = lambda x: np.sqrt(np.nanmean(x ** 2))
    for key, label in (("rigid", "Rigid"), ("elastic", "Elastic"), ("plastic", "Plastic (ours)"),
                       ("series", "Series, fitted"), ("series, soft", "Series, $400$\\,N/m"),
                       ("parallel", "Parallel, fitted")):
        c = H + W * names.index(key)
        cells = []
        for R in data.values():
            cells += [f"{rms(R[:, c + 1] - R[:, 5]):.1f}", f"{spearmanr(R[:, c + 1], R[:, 5]).statistic:.2f}"]
        cells += [f"{1e3 * rms(A[:, c + 2] - A[:, 6]):.1f}", f"{1e3 * np.nanmean(A[:, c + 4]):.1f}"]
        lines.append(f"{label} & " + " & ".join(cells) + r" \\")
    true = 1e3 * np.nanmean(A[:, 7] - A[:, 6])
    lines += [r"\midrule", rf"Simulation & & & & & & {true:.1f} \\"]
    open(tex, "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))
    print({k: len(R) for k, R in data.items()}, len(A), "presses")


def bootstrap(R, names, n=2000):
    """Difference to plastic joints, 95% intervals from resampling whole runs."""
    R = R[np.isfinite(R[:, H::W]).all(1)]
    runs = [np.where(R[:, 8] == r)[0] for r in np.unique(R[:, 8])]
    rng = np.random.default_rng(0)
    draws = [np.concatenate([runs[i] for i in rng.integers(len(runs), size=len(runs))]) for _ in range(n)]
    col = lambda name, c: H + W * names.index(name) + c

    def stats(name, i):
        d, true, pe = R[i, col(name, 1)], R[i, 5], R[i, col(name, 3)]
        return (np.sqrt(np.mean((d - true) ** 2)), spearmanr(d, true).statistic, np.sqrt(np.mean(pe ** 2)))
    everything = np.arange(len(R))
    ref = np.array([stats("plastic", i) for i in draws])
    print(f"\nminus plastic ({len(runs)} runs resampled):        dT2 err [mm^2]            rank corr            particle err [mm]")
    for name in names:
        if name == "plastic":
            continue
        diff = np.array(stats(name, everything)) - stats("plastic", everything)
        lo, hi = np.percentile(np.array([stats(name, i) for i in draws]) - ref, [2.5, 97.5], axis=0)
        print(f"  {name:14}" + "".join(f"  {m:8.2f} [{a:7.2f}, {b:7.2f}]" for m, a, b in zip(diff, lo, hi)))


if __name__ == "__main__":
    main()
