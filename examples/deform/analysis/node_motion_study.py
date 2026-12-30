#!/usr/bin/env python3
"""T-060 study: can the reduced model's node motion be repaired?

For executed C3-mode steps (the EE moves > 3 mm in 0.25 s) of logged runs, the
reduced model at the logged state (dumped by replaying the state through the
controller, DEFORM_LCS_DUMP_DIR) is stepped forward while its EE follows the
true EE path, and the cloud predicted from it is compared with the true one.
The model is rebuilt from the dump so that single parts can be changed:
  ground   dump: contacts as dumped (table at z = 0.102, the 4 closest of the
           nodes and p); rest: all bottom nodes and p, gaps measured from the
           lowest particle, i.e. the dough rests where it is observed;
  mu       friction with the table;
  flow     viscous overstress of the joints [N s/m] (dump: 10);
  dent     yield force of p's joints: const (2.2 N) or area: pressure times the
           sphere's contact area at that step, measured on the particles.
  smooth p averaged over the particles near the EE instead of the closest one.
Result (Dec 22, 34 runs not used to work out the repairs), rms error of the
dough's shift: pushes before 5 s 1.1 mm (slide rule 5.9, old model 8.0), later
0.68 (0.73, 3.9).  The controller has the repairs since surf20.

Step 1 (--replay) writes <cache>/<run>.npz; step 2 evaluates.

Usage: node_motion_study.py --cache <dir> [--replay --port 7790] <run_dir> ...
"""
import argparse
import os
import subprocess
import tempfile

import lcs_lcp as lc
from skin_cost_study import (R_EE, at, flow, glob, imprint, lcm,
                             lcmt_material_points, lcmt_sampling_c3_debug, mp,
                             np, op, re, sd, skin, slide, sr)
from dairlib import lcmt_c3_state

DT, N = 0.05, 5
CONFIG = "examples/deform/parameters/flat75x3_surf19_noc3/deform_controller_params.yaml"
HERE = op.dirname(op.abspath(__file__))


def load_run(d):
    mode, times, frames, ee = {}, [], [], {}
    for e in lcm.EventLog(glob.glob(op.join(d, "simlog-*"))[0], "r"):
        if e.channel == "ELASTOPLASTIC_SC3_DEBUG":
            m = lcmt_sampling_c3_debug.decode(e.data)
            mode[m.utime * 1e-6] = m.is_c3_mode
        elif e.channel == "C3_ACTUAL":
            m = lcmt_c3_state.decode(e.data)
            ee[m.utime * 1e-6] = np.array(m.state[:3])
        elif e.channel == "MPM_POINT_POSITIONS":
            m = lcmt_material_points.decode(e.data)
            times.append(m.utime * 1e-6)
            frames.append(np.array(m.points, float))
    te = np.array(sorted(ee))
    return mode, np.array(times), frames, te, [ee[t] for t in te]


def replay(job):
    d, cache, port = job
    mode, times, frames, te, X = load_run(d)
    picks = [t for t in sorted(mode) if mode[t] and t + N * DT <= times[-1] and
             np.linalg.norm(at(te, X, t + N * DT) - at(te, X, t)) > 3e-3]
    out = dict(t=[], P0=[], P1=[], ee=[])
    dumps = []
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(["python3", op.join(HERE, "c3_replay.py"), d, "--c3-params", CONFIG,
                        "--port", str(port), "--times", *map(str, picks)],
                       env=dict(os.environ, DEFORM_LCS_DUMP_DIR=tmp, OMP_NUM_THREADS="4"),
                       stdout=subprocess.DEVNULL, check=True)
        for f in glob.glob(op.join(tmp, "lcs_*.txt")):
            dumps.append(lc.load(f))
    for t in picks:
        e0 = at(te, X, t)
        L = min(dumps, key=lambda L: np.linalg.norm(L["x0"][:3] - e0))
        if np.linalg.norm(L["x0"][:3] - e0) > 1.5e-3:
            continue
        out["t"].append(t)
        out["P0"].append(at(times, frames, t))
        out["P1"].append(at(times, frames, t + N * DT))
        out["ee"].append([at(te, X, t + k * DT) for k in range(N + 1)])
        for k in ("x0", "D", "d", "E", "F", "c", "n_internal"):
            out.setdefault(k, []).append(L[k])
    np.savez(op.join(cache, op.basename(d) + ".npz"), config=sr.describe(d)[2],
             **{k: np.array(v) for k, v in out.items()})
    return f"{op.basename(d)}: {len(picks)} steps, {len(out['t'])} matched"


class Model:
    """The dumped LCS, taken apart into masses, joints and contacts."""

    def __init__(s, z, i):
        E, D, c = z["E"][i], z["D"][i], z["c"][i]
        s.x0, ni = z["x0"][i], int(z["n_internal"][i])
        s.nq = nq = len(s.x0) // 2
        ne = len(c) - 3 * ni
        s.J = E[ne + ni::2, nq:]                       # joint directions
        # Slack rows are scaled: scale (Y + flow gamma - lam+ - lam-) >= 0.
        F = z["F"][i]
        scale = -np.array([F[ne + j, ne + ni + 2 * j] for j in range(ni)])
        s.Y = c[ne:ne + ni] / scale                    # yield forces [N]
        s.flow = np.array([F[ne + j, ne + j] for j in range(ni)]) / scale  # [N s/m]
        Mi = np.zeros(nq)                              # 1 / mass
        for j in range(ni):
            col = D[nq:, ne + ni + 2 * j]
            k = np.abs(s.J[j]) > 1e-6
            Mi[k] = np.abs(col[k] / s.J[j][k]) / DT
        for a in range(0, nq, 3):
            Mi[a:a + 3] = Mi[a:a + 3].max()
        Mi[:3] = 0.1                                   # EE: 10 kg
        s.Mi = Mi
        s.dent = np.where(np.abs(s.J[:, 27:30]).sum(1) > 1e-6)[0]
        s.ground = [(int(np.where(E[k, :nq] > 1)[0][0]), E[k:k + 4]) for k in range(4, ne, 4)]
        s.mu = np.abs(s.ground[0][1][:, nq + 27:nq + 30][:, :2]).max() if s.ground[0][0] == 29 else 0.4615

    def contact(s, i, n, mu, phi, a=None):
        """Rows of an Anitescu contact at node i (3-vector n), against a."""
        t1 = np.cross(n, [1, 0, 0] if abs(n[0]) < 0.9 else [0, 1, 0])
        t1 /= np.linalg.norm(t1)
        t2 = np.cross(n, t1)
        R = np.zeros((4, s.nq))
        for r, t in enumerate((t1, -t1, t2, -t2)):
            R[r, i:i + 3] = n + mu * t
            if a is not None:
                R[r, a:a + 3] -= n + mu * t
        return R, np.full(4, phi / DT)

    def rollout(s, ee_path, P0, ground="dump", mu=None, dent="const", pressure=None, joints=1.0, gravity=9.81, flow=None, soft=None, mu_ee=0.4, frozen=False, static=False, p_ground=True, wall=None):
        nq, mu = s.nq, mu or s.mu
        q, v = s.x0[:nq].copy(), np.zeros(nq)
        J = s.J
        if soft:
            # p in the mean direction of the dough points close to the EE
            r = P0 - q[:3]
            l = np.linalg.norm(r, axis=1)
            w = np.exp(-(l - l.min()) / soft)
            u = (w[:, None] * r).sum(0)
            q[27:30] = q[:3] + l.min() * u / np.linalg.norm(u)
            J = s.J.copy()
            for j in s.dent:
                i = np.where(np.abs(s.J[j]).reshape(-1, 3).sum(1) > 1e-6)[0]
                a = [k for k in i if k != 9][0]
                n = q[3 * a:3 * a + 3] - q[27:30]
                n /= np.linalg.norm(n)
                J[j] = 0
                J[j, 3 * a:3 * a + 3], J[j, 27:30] = n, -n
        z_rest = P0[:, 2].min()
        nodes = [q[3:27].copy()]
        g = np.zeros(nq)
        g[5::3] = -gravity
        for k in range(N):
            rows, off = [], []
            if k == 0 or not frozen:
                n = q[:3] - q[27:30]
                n /= np.linalg.norm(n)
            gap = n @ (q[:3] - q[27:30])
            # as in the controller: EE sphere against p's 2 mm sphere
            R, o = s.contact(0, n, mu_ee, gap - R_EE + 0.0005, a=27)
            rows.append(R), off.append(o)
            up = np.array([0, 0, 1.0])
            if ground == "dump":
                for zi, _ in s.ground:
                    R, o = s.contact(zi - 2, up, mu, q[zi] - 0.102)
                    rows.append(R), off.append(o)
            else:
                low = np.argsort(s.x0[5:27:3])[:4]
                for i in list(low):
                    z0 = z_rest if ground == "rest" else s.x0[5 + 3 * i]
                    R, o = s.contact(3 + 3 * i, up, mu, q[5 + 3 * i] - z0)
                    rows.append(R), off.append(o)
                if p_ground:
                    R, o = s.contact(27, up, mu, q[29] - z_rest)
                    rows.append(R), off.append(o)
            if wall is not None:
                # T-101: the 4 nodes closest to a wall whose face at y = wall looks
                # to -y; as in the controller, a node that starts in it stays there
                for i in np.argsort(-s.x0[4:27:3])[:4]:
                    R, o = s.contact(3 + 3 * i, np.array([0, -1.0, 0]), mu,
                                     max(wall - 0.002, s.x0[4 + 3 * i]) - q[4 + 3 * i])
                    rows.append(R), off.append(o)
            C, o = np.vstack(rows), np.concatenate(off)
            Y = s.Y * joints
            if dent == "area":
                e = ee_path[-1] - ee_path[0]
                moved = (q[3:27] - s.x0[3:27]).reshape(8, 3).mean(0)
                A = contact_area(P0 + (0 if static else moved), ee_path[k + 1], e / np.linalg.norm(e))
                eh = e / np.linalg.norm(e)
                Y[s.dent] = max(pressure * A, 0.05) / np.abs(J[s.dent][:, 27:30] @ eh).sum()
            # EE: deadbeat tracking of the true path
            v_des = (ee_path[k + 1] - q[:3]) / DT
            vf = v + g * DT
            vf[:3] = v_des
            ni = len(Y)
            S = np.repeat(J, 2, axis=0) * np.tile([1, -1], ni)[:, None]
            nc, sc = len(o), 0.1  # forces [N]; slack rows scaled as in c3
            K = np.vstack([C, np.zeros((ni, nq)), S])
            G = K @ (DT * s.Mi[:, None] * K.T)
            i1 = np.arange(ni)
            for b in (0, 1):
                G[nc + i1, nc + ni + 2 * i1 + b] = -sc
                G[nc + ni + 2 * i1 + b, nc + i1] = 1
            G[nc + i1, nc + i1] = sc * (s.flow if flow is None else flow)
            qv = np.concatenate([o, sc * Y, np.zeros(2 * ni)]) + K @ vf
            lam, _ = lemke(G, qv)
            if lam is None:
                return None
            v = vf + DT * s.Mi * (K.T @ lam)
            q = q + DT * v
            nodes.append(q[3:27].copy())
        return np.array(nodes).reshape(-1, 8, 3)


def lemke(M, q, max_iter=2000):
    """lcs_lcp.lemke with vectorized pivots."""
    n = len(q)
    if np.all(q >= 0):
        return np.zeros(n), 0
    T = np.hstack([np.eye(n), -M, -np.ones((n, 1)), q.reshape(-1, 1)])
    basis = np.arange(n)
    r, entering = int(np.argmin(q)), 2 * n
    for it in range(max_iter):
        T[r] /= T[r, entering]
        col = T[:, entering].copy()
        col[r] = 0
        T -= np.outer(col, T[r])
        leaving, basis[r] = basis[r], entering
        if leaving == 2 * n:
            break
        entering = leaving + n if leaving < n else leaving - n
        col = T[:, entering]
        k = np.where(col > 1e-11)[0]
        if not len(k):
            return None, it
        ratio = T[k, -1] / col[k]
        cand = k[ratio <= ratio.min() + 1e-12]
        z0 = cand[basis[cand] == 2 * n]
        r = z0[0] if len(z0) else cand[0]
    else:
        return None, it
    z = np.zeros(2 * n + 1)
    z[basis] = T[:, -1]
    return z[n:2 * n], it


def contact_area(P, c, h, r=R_EE, cell=0.004, column=0.005):
    """Area of the sphere (center c, moving along h) that has dough in front
    of it and has reached that dough, projected along h [m^2]."""
    a = np.cross(h, [0, 0, 1.0] if abs(h[2]) < 0.9 else [1.0, 0, 0])
    a /= np.linalg.norm(a)
    b = np.cross(h, a)
    q = P - c
    s, u, w = q @ h, q @ a, q @ b
    k = int(r / cell)
    count = 0
    for i in range(-k, k + 1):
        for j in range(-k, k + 1):
            l2 = (i * i + j * j) * cell ** 2
            if l2 >= r * r:
                continue
            col = (u - i * cell) ** 2 + (w - j * cell) ** 2 < column ** 2
            front = np.sqrt(r * r - l2)
            if col.any() and s[col].min() < front < s[col].max() + column:
                count += 1
    return count * cell ** 2


SPREAD = 0.1
OLD = dict(spread=0, mu_ee=1.0)
# What the controller does since T-060 (surf20): one LCS per sample.
NEW = dict(ground="own", mu=0.78, mu_ee=1.0, flow=1.0, dent="area", pressure=1.8e3, soft=0.004, frozen=True,
           static=True)
VARIANTS = {
    "old model": OLD,
    "repaired": NEW,
    "- ground at rest": dict(NEW, ground="dump"),
    "- table friction": dict(NEW, mu=0.4615),
    "- area yield": dict(NEW, dent="const"),
    "- smooth p": dict(NEW, soft=None),
    "- low flow": dict(NEW, flow=None),
    "- dent far field": dict(NEW, spread=0),
}


def evaluate(job):
    path, i = job
    z = np.load(path)
    name = sr.TARGETS[re.sub(r"_(surf|nv).*", "", str(z["config"]))]
    T = sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, name + ".obj")))
    t2 = lambda P: 1e6 * T.particle_distance(P)
    P0, P1, ee = z["P0"][i], z["P1"][i], z["ee"][i]
    e = ee[-1] - ee[0]
    press = -e[2] >= 0.7 * np.linalg.norm(e)
    h = np.r_[e[:2], 0] / max(np.linalg.norm(e[:2]), 1e-9)
    along = (lambda d: d[2]) if press else (lambda d: d @ h)
    b = t2(P0)
    row = [press, z["t"][i], np.linalg.norm(e), along(P1.mean(0) - P0.mean(0)), t2(P1) - b]
    finish = lambda S: flow(imprint(S, ee), S, ee)
    G = finish(P0 if press else slide(P0, ee))
    row += [along(G.mean(0) - P0.mean(0)), t2(G) - b]
    G = finish(P0)
    row += [along(G.mean(0) - P0.mean(0)), t2(G) - b]
    M = Model(z, i)
    for kw in VARIANTS.values():
        spread = kw.get("spread", SPREAD)
        n = M.rollout(ee, P0, **{k: v for k, v in kw.items() if k != "spread"})
        if n is None:
            row += [np.nan, np.nan]
            continue
        S = skin(P0, n[0], n[-1])
        if not press and spread:
            S = slide(S, ee, a=spread, d0=1.0)  # the dent's far field
        G = finish(S)
        row += [along(G.mean(0) - P0.mean(0)), t2(G) - b]
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--cache", required=True)
    ap.add_argument("--replay", action="store_true")
    ap.add_argument("--port", type=int, default=7790)
    ap.add_argument("--every", type=int, default=1)
    ap.add_argument("--pushes-only", action="store_true")
    a = ap.parse_args()
    runs = [r.rstrip("/") for r in a.runs]
    if a.replay:
        with mp.Pool(4) as pool:
            for s in pool.imap_unordered(replay, [(r, a.cache, a.port + 2 * k) for k, r in enumerate(runs)], chunksize=1):
                print(s, flush=True)
        return
    jobs = []
    for r in runs:
        f = op.join(a.cache, op.basename(r) + ".npz")
        e = np.diff(np.load(f)["ee"][:, [0, -1]], axis=1)[:, 0]
        keep = np.arange(len(e))
        if a.pushes_only:
            keep = keep[-e[:, 2] < 0.7 * np.linalg.norm(e, axis=1)]
        jobs += [(f, i) for i in keep[::a.every]]
    with mp.Pool(12) as pool:
        R = np.array(pool.map(evaluate, jobs, chunksize=4), float)
    np.save(op.join(a.cache, "rows.npy"), R)
    from scipy.stats import spearmanr
    names = ["slide rule", "imprint only", *VARIANTS]
    for label, m in (("presses", R[:, 0] == 1), ("pushes, t < 5 s", (R[:, 0] == 0) & (R[:, 1] < 5)),
                     ("pushes, 5 s on", (R[:, 0] == 0) & (R[:, 1] >= 5))):
        A = R[m]
        if len(A) < 5:
            continue
        print(f"\n{label}: {len(A)} steps, EE {1e3*A[:, 2].mean():.1f} mm; true centroid shift "
              f"{1e3*A[:, 3].mean():.2f} mm, change of T^2 {A[:, 4].mean():.2f} mm^2")
        for k, n in enumerate(names):
            s, d = A[:, 5 + 2 * k], A[:, 6 + 2 * k]
            ok = ~np.isnan(s)
            print(f"  {n:22} shift {1e3*np.nanmean(s):6.2f} (rms err {1e3*np.sqrt(np.nanmean((s-A[:, 3])**2)):5.2f}) | dT2 "
                  f"{np.nanmean(d):6.2f}, rms err {np.sqrt(np.nanmean((d-A[:, 4])**2)):5.2f}, rank corr "
                  f"{spearmanr(d[ok], A[ok, 4]).statistic:.2f}" + (f"  ({(~ok).sum()} unsolved)" if (~ok).any() else ""))


if __name__ == "__main__":
    main()
