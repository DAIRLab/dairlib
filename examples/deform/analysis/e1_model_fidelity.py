#!/usr/bin/env python3
"""E1 (paper): how well does a reduced LCS model predict the MPM dough?

Input: a directory of LCS dumps written by c3_replay.py with
DEFORM_LCS_DUMP_DIR set, one per replayed state at t0 + k * every (the
current location's first-knot LCS and its state x0).  Replaying the same
logged run (e.g. a scripted press baseline) with different controller
parameters gives one directory per model variant, on identical states.

For each dump k, the EE is driven along the logged EE path (the EE positions
of the later dumps, linearly interpolated to the LCS step dt) "kinematically":
each step solves for the EE force whose velocity puts the EE on the path
(vertical force by bisection, horizontal by iteration against the contact
impulse),
and the LCS is stepped as a true LCP (Lemke).  After a horizon H the predicted
positions of the 8 support-point nodes are compared with the nodes the
reducer extracts from the MPM particles at t + H (the x0 of dump k + H/every).
The ninth node is left out (it is a different material point every step).

Prints, per horizon, over all states and over "active" states (where the
nodes really moved, mean actual displacement > --active-mm):
  model   mean node error of the LCS prediction [mm]
  static  mean node error of predicting no motion [mm]
  ratio   model / static (< 1: the model beats standing still)
  ee      EE tracking error at the horizon [mm] (should be ~0)
and, for 9-node models, the error of the predicted height of p (the contact
node) on press steps (EE within 2 mm in xy, descending > 1 mm), against
predicting no motion: the support nodes barely move under a central press,
so p's dent is where the models differ.

Usage: e1_model_fidelity.py <dump_dir> [...] --every 0.25 [--horizons 0.25 1.0]
"""
import argparse
import glob
import os.path as op
import re
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import lcs_lcp as lc  # noqa: E402


def load_dir(d):
    files = glob.glob(op.join(d, "lcs_*.txt"))
    files.sort(key=lambda f: int(re.findall(r"lcs_(\d+)\.txt", f)[0]))
    return [lc.load(f) for f in files]


def drive(L, x0, ee_path, n_iter=2, n_bisect=20, f_max=50.0):
    """Steps the LCS with the EE following ee_path[1:] (positions at each dt).
    Returns the state trajectory, or None if Lemke fails.

    The vertical EE force is found by bisection (the EE's next vertical
    velocity is monotone in it, and a yield threshold makes fixed-point
    iteration stall below it); the horizontal force by fixed-point iteration
    against the contact impulse."""
    nq = len(x0) // 2
    dt = L["dt"]
    m_over_dt = 1.0 / L["B"][nq, 0]  # B_v = dt / m

    def solve(x, u):
        lam, _ = lc.lemke(L["F"], L["E"] @ x + L["H"] @ u + L["c"])
        if lam is None:
            return None, None
        return L["A"] @ x + L["B"] @ u + L["D"] @ lam + L["d"], lam

    x = x0.copy()
    xs = [x]
    for k in range(1, len(ee_path)):
        # Semi-implicit Euler (q_{k+1} = q_k + dt v_{k+1}): the velocity
        # chosen now puts the EE on ee_path[k] at this step.
        v_des = (ee_path[k] - x[:3]) / dt
        lam = np.zeros(L["F"].shape[0])
        u = np.zeros(3)
        # Fast path (no EE contact, or contact below yield that the force
        # solve gets exactly): two fixed-point steps on all three axes.
        for _ in range(2):
            free = (L["A"] @ x + L["D"] @ lam + L["d"])[nq:nq + 3]
            u = m_over_dt * (v_des - free)
            xn, lam = solve(x, u)
            if xn is None:
                return None
        if np.max(np.abs(xn[nq:nq + 3] - v_des)) < 1e-6:
            x = xn
            xs.append(x)
            continue
        for _ in range(n_iter):
            free = (L["A"] @ x + L["D"] @ lam + L["d"])[nq:nq + 3]
            u[:2] = m_over_dt * (v_des[:2] - free[:2])
            lo, hi = -f_max, f_max
            for _ in range(n_bisect):
                u[2] = 0.5 * (lo + hi)
                xn, lam_b = solve(x, u)
                if xn is None:
                    return None
                if xn[nq + 2] < v_des[2]:
                    lo = u[2]
                else:
                    hi = u[2]
            xn, lam = solve(x, u)
            if xn is None:
                return None
        x = xn
        xs.append(x)
    return xs


def hex_nodes(x):
    return x[3:27].reshape(8, 3)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("dirs", nargs="+")
    p.add_argument("--every", type=float, default=0.25)
    p.add_argument("--horizons", type=float, nargs="+", default=[0.25, 1.0])
    p.add_argument("--active-mm", type=float, default=1.0)
    p.add_argument("--csv")
    a = p.parse_args()
    rows = []
    print(f"{'variant':24s} {'H[s]':>5s} {'n':>4s} | {'model':>6s} {'static':>6s} "
          f"{'ratio':>5s} | active: {'n':>3s} {'model':>6s} {'static':>6s} "
          f"{'ratio':>5s} | {'ee':>5s} fails")
    for d in a.dirs:
        dumps = load_dir(d)
        name = op.basename(op.normpath(d))
        dt = dumps[0]["dt"]
        sub = int(round(a.every / dt))
        for H in a.horizons:
            m = int(round(H / a.every))
            res, fails, p_res = [], 0, []
            for k in range(len(dumps) - m):
                x0 = dumps[k]["x0"]
                # Logged EE path at dt resolution over the horizon.
                knots = np.array([dumps[k + j]["x0"][:3] for j in range(m + 1)])
                path = np.vstack([knots[j] + (knots[j + 1] - knots[j]) * i / sub
                                  for j in range(m) for i in range(sub)] + [knots[-1]])
                xs = drive(dumps[k], x0, path)
                if xs is None:
                    fails += 1
                    continue
                act = hex_nodes(dumps[k + m]["x0"])
                pred = hex_nodes(xs[-1])
                e_model = np.linalg.norm(pred - act, axis=1).mean() * 1e3
                e_static = np.linalg.norm(hex_nodes(x0) - act, axis=1).mean() * 1e3
                e_ee = np.linalg.norm(xs[-1][:3] - knots[-1]) * 1e3
                # Contact node p (9-node models): its height on press steps,
                # where the EE stays within 2 mm in xy and descends > 1 mm,
                # so p is the material under the EE at both ends.
                nq = len(x0) // 2
                press = (np.linalg.norm(knots[-1][:2] - knots[0][:2]) < 0.002
                         and knots[-1][2] - knots[0][2] < -0.001)
                if nq == 30 and press:
                    pz_act = dumps[k + m]["x0"][29]
                    p_res.append((abs(xs[-1][29] - pz_act) * 1e3,
                                  abs(x0[29] - pz_act) * 1e3))
                res.append((e_model, e_static, e_ee))
                rows.append((name, H, k, e_model, e_static, e_ee))
            r = np.array(res)
            act_mask = r[:, 1] > a.active_mm
            ra = r[act_mask]

            def fmt(v):
                return (f"{v[:, 0].mean():6.2f} {v[:, 1].mean():6.2f} "
                        f"{v[:, 0].mean() / max(v[:, 1].mean(), 1e-9):5.2f}"
                        if len(v) else f"{'-':>6s} {'-':>6s} {'-':>5s}")
            print(f"{name:24s} {H:5.2f} {len(r):4d} | {fmt(r)} | active: "
                  f"{len(ra):3d} {fmt(ra)} | {r[:, 2].mean():5.2f} {fails}")
            if p_res:
                pr = np.array(p_res)
                print(f"{'':24s} {'':5s}  p height on {len(pr)} press steps: model "
                      f"{pr[:, 0].mean():.2f} mm, static {pr[:, 1].mean():.2f} mm, "
                      f"ratio {pr[:, 0].mean() / max(pr[:, 1].mean(), 1e-9):.2f}")
    if a.csv:
        with open(a.csv, "w") as f:
            f.write("variant,horizon_s,k,model_mm,static_mm,ee_mm\n")
            for row in rows:
                f.write(",".join(str(v) for v in row) + "\n")


if __name__ == "__main__":
    main()
