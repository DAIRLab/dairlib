#!/usr/bin/env python3
"""T-022: offline study of one dumped LCS (see lcs_lcp.py for the dump).

Prints, for the LCS of one plan:
  1. the contact gaps phi (EE-node, 4 bottom nodes-platform) at the state;
  2. the true one-step LCP response of the contacted node to a vertical EE
     force, raw and with penetration removed ("clamped"), and with optional
     viscoplastic flow c [N s/m] (c3 option plastic_flow_damping);
  3. the numpy C3+ re-implementation (c3plus_np.py) at 3 and 40 ADMM
     iterations: planned EE contact force, plan vs true-LCP node error;
  4. the same with the EE moved to rest on top of the highest node.

Usage (from ~/dairlib):
  DEFORM_LCS_DUMP_DIR=/tmp/lcs python3 examples/deform/analysis/c3_replay.py \
      <run> --times 14          # writes /tmp/lcs/lcs_0.txt
  python3 examples/deform/analysis/t022_lcs_study.py /tmp/lcs/lcs_0.txt \
      --run <run> --time 14
The C3 target (C3_TARGET) is read from the run's log at --time.
"""
import argparse
import glob
import os.path as op
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import lcs_lcp as lc  # noqa: E402
from c3plus_np import C3PlusNP, dims, summarize, weights  # noqa: E402
from lcs_ee_contact import rebuild  # noqa: E402

NQ, NE, NI = 27, 20, 18  # reset from the LCS in main()


def gaps(L):
    x, dt = L["x0"], L["dt"]
    q = L["E"] @ x + L["c"]; qv = L["E"][:, NQ:] @ x[NQ:]
    grav = np.zeros(len(q)); grav[4:NE] = L["d"][NQ + 5]  # dt * g on nodes
    return np.array([(q[4 * k] - qv[4 * k] - grav[4 * k]) * dt for k in range(5)])


def clamp(L, ee_too=True):
    L = dict(L); L["c"] = L["c"].copy(); phi = gaps(L)
    for k in range(0 if ee_too else 1, 5):
        if phi[k] < 0:
            L["c"][4 * k:4 * k + 4] -= phi[k] / L["dt"]
    return L


def with_flow(L, visc=0.0, creep=0.0):
    L = dict(L); L["F"] = L["F"].copy()
    L["F"][NE:NE + NI, NE:NE + NI] += visc * np.eye(NI)
    # Net-force creep, as in c3 92acca8: e [1 -1; -1 1] per joint's (sigma+,
    # sigma-) pair (sigma pairs are interleaved after the NI slacks).
    o = NE + NI
    for j in range(NI):
        L["F"][o + 2 * j:o + 2 * j + 2, o + 2 * j:o + 2 * j + 2] += \
            creep * np.array([[1.0, -1.0], [-1.0, 1.0]])
    return L


def load_target(run, t):
    sys.path.insert(0, op.dirname(op.abspath(__file__)))
    import analyze_run  # noqa: F401  (lcmtypes path)
    import lcm
    from dairlib import lcmt_c3_state
    log = sorted(glob.glob(op.join(run, "simlog-*")))[0]
    for e in lcm.EventLog(log, "r"):
        if e.channel == "C3_TARGET":
            m = lcmt_c3_state.decode(e.data)
            if abs(m.utime * 1e-6 - t) < 0.13:
                return np.array(m.state)
    raise RuntimeError("no C3_TARGET near that time")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("lcs")
    p.add_argument("--run", required=True)
    p.add_argument("--time", type=float, required=True)
    a = p.parse_args()
    global NQ, NE, NI
    L = lc.load(a.lcs); xd = load_target(a.run, a.time)
    NQ, _, NE, NI = dims(L)
    tgt = xd[3:NQ].reshape(-1, 3)
    cols = np.where(np.abs(L["E"][0, :NQ]) > 1e-9)[0]
    node = (cols[-1] - 3) // 3
    print(f"EE contact node {node}; gaps phi [mm] (EE, 4 ground):",
          np.round(gaps(L) * 1e3, 2))
    print("\nOne-step LCP: contacted node dz [mm] under EE force u_z [N]")
    for name, LL in (("raw", L), ("clamped", clamp(L)),
                     ("clamped + c=50", with_flow(clamp(L), 50)),
                     ("clamped + c=200", with_flow(clamp(L), 200))):
        row = []
        for uz in (0.6, 0, -2, -5, -10, -20):
            xn, lam, w = lc.step(LL, LL["x0"], np.array([0, 0, uz]))
            d = (xn[3:NQ] - LL["x0"][3:NQ]).reshape(-1, 3)
            row.append(f"{uz:+}: {d[node, 2] * 1e3:+7.1f}")
        print(f"  {name:16}", " ".join(row))
    print("\nnumpy C3+ (no workspace/input limits)")
    for name, LL in (("raw", L), ("clamped", clamp(L)),
                     ("clamped + c=50", with_flow(clamp(L), 50))):
        c3 = C3PlusNP(LL, xd)
        for it, rho in ((3, 3.0), (40, 1.4)):
            out = c3.solve(LL["x0"], weights(NE=NE, NI=NI), admm_iter=it, rho_scale=rho)
            summarize(LL, out, tgt, f"  {name:15} iter {it:2} rho {rho} "
                      f"res {out['hist'][-1][1]:.0e}")
    hi = int(np.argmax(L["x0"][3:NQ].reshape(-1, 3)[:4, 2]))
    x = L["x0"].copy(); x[NQ:] = 0
    x[0:3] = x[3 + 3 * hi:6 + 3 * hi] + np.array([0, 0, 0.0295])
    Lb, _ = rebuild(L, x, hi)
    Lb = clamp(Lb, ee_too=False)
    print(f"\nEE resting on the highest top node ({hi}):")
    for name, LL in (("plastic", Lb), ("c=50", with_flow(Lb, 50))):
        c3 = C3PlusNP(LL, xd)
        for it, rho in ((3, 3.0), (40, 1.4)):
            out = c3.solve(LL["x0"], weights(NE=NE, NI=NI), admm_iter=it, rho_scale=rho)
            summarize(LL, out, tgt, f"  {name:8} iter {it:2} res "
                      f"{out['hist'][-1][1]:.0e}")


if __name__ == "__main__":
    main()
