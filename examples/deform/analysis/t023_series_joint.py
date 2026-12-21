#!/usr/bin/env python3
"""T-023: series elastoplastic joints (paper Fig. 2: a spring of stiffness k
in series with each plastic slider) built offline from a dumped rigid-plastic
LCS (lcs_lcp.py), then the same tests as t022_lcs_study.py: the one-step
push response and whether converged C3+ plans pushes.

Model, per joint i with relative-velocity row Jg_i (the sigma+ row of the
dumped LCS) and yield force Y_i:
  s+   = s + dt*Jg*v+ - dt*(g+ - g-)          elastic stretch (new state)
  f    = -K s+                                spring force (implicit)
  v+   = v_free+ + dt*Minv*Jg^T f             joint force on the nodes
  0 <= g+ _|_ Y - K s+ >= 0,  0 <= g- _|_ Y + K s+ >= 0   slider (plastic flow)
Below yield the joint is a stiff spring, so a push moves the nodes in
proportion to the force; at yield it slides.  Every term comes from blocks
of the dump: Jg*v_free+ is the sigma+ row without its internal columns,
dt*Minv*Jg^T is D's sigma+ column, and Jg*Minv*Jg^T = F[sigma+, sigma+]/dt.
The state grows by NI (stretch, zero cost); s = 0 at the start of a plan
(dough relaxed).  Complementarity per joint: 2 (g+, g-) instead of 3.

Usage (from ~/dairlib):
  python3 examples/deform/analysis/t023_series_joint.py <lcs_dump.txt> \
      --xd <target.npy> [--k 300 1000 3000]
"""
import argparse
import os.path as op
import sys

import numpy as np

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import lcs_lcp as lc  # noqa: E402
from c3plus_np import C3PlusNP, dims  # noqa: E402


def series_lcs(L, k, c_flow=0.0, row_scale=None):
    """Series elastoplastic LCS from a rigid-plastic dump; k [N/m] scalar or
    per joint; c_flow [N s/m] > 0 makes the slider viscoplastic (slide rate
    (|K s| - Y) / c_flow above yield).  Returns a dict like lc.load() plus
    'n_series' = NI."""
    nq, _, NE, NI = dims(L)
    nx = 2 * nq
    dt = L["dt"]
    A, B, D, d, E, F, H, c = (L[q] for q in "ABDdEFHc")
    sp = NE + NI + 2 * np.arange(NI)           # sigma+ rows / columns
    Y = c[NE:NE + NI].copy()                   # slack rows hold the yields
    K = np.diag(np.broadcast_to(np.asarray(k, float), (NI,)))
    G = F[np.ix_(sp, sp)] / dt                 # Jg Minv Jg^T
    P = np.linalg.inv(np.eye(NI) + dt * dt * G @ K)
    Ew, Fw, Hw, cw = E[sp], F[np.ix_(sp, np.arange(NE))], H[sp], c[sp]
    Ds = D[:, sp]                              # dt Minv Jg^T (x rows)
    Fs = F[np.ix_(np.arange(NE), sp)]          # ext rows per unit joint force
    nl = NE + 2 * NI; nxs = nx + NI
    # s+ = Sx x' + Sl lam' + Su u + s0
    Sx = np.hstack([dt * P @ Ew, P])
    Sl = np.hstack([dt * P @ Fw, -dt * P, dt * P])
    Su = dt * P @ Hw
    s0 = dt * P @ cw
    # x' rows: [x; s];  map of s+ into them: [-Ds K; I]
    Mx = np.vstack([-Ds @ K, np.eye(NI)])
    A2 = np.zeros((nxs, nxs)); A2[:nx, :nx] = A; A2 += Mx @ Sx
    B2 = np.vstack([B, np.zeros((NI, B.shape[1]))]) + Mx @ Su
    D2 = np.zeros((nxs, nl)); D2[:nx, :NE] = D[:, :NE]; D2 += Mx @ Sl
    d2 = np.r_[d, np.zeros(NI)] + Mx @ s0
    # complementarity rows: [ext; g+; g-];  map of s+: [-Fs K; -K; K]
    Mc = np.vstack([-Fs @ K, -K, K])
    E2 = np.zeros((nl, nxs)); E2[:NE, :nx] = E[:NE]; E2 += Mc @ Sx
    F2 = np.zeros((nl, nl)); F2[:NE, :NE] = F[:NE, :NE]; F2 += Mc @ Sl
    H2 = np.vstack([H[:NE], np.zeros((2 * NI, H.shape[1]))]) + Mc @ Su
    c2 = np.r_[c[:NE], Y, Y] + Mc @ s0
    if c_flow > 0:
        F2[NE:, NE:] += c_flow * np.eye(2 * NI)
    # Row scaling of the slider rows (same LCP solutions): with rows in N and
    # slide rates in m/s, C3's per-pair projection has a spurious fixed point
    # (gamma < 0, eta ~ 0); dividing by c_flow puts both in m/s.
    a = row_scale if row_scale is not None else (1.0 / c_flow if c_flow > 0 else 1.0)
    E2[NE:] *= a; F2[NE:] *= a; H2[NE:] *= a; c2[NE:] *= a
    return dict(x0=np.r_[L["x0"], np.zeros(NI)], dt=dt, n_internal=NI,
                A=A2, B=B2, D=D2, d=d2, E=E2, F=F2, H=H2, c=c2, n_series=NI,
                nq=nq, NE=NE, Y=Y)


def push_response(L, nq, node, label, uzs=(0.6, 0, -1, -2, -5, -10)):
    row = []
    for uz in uzs:
        xn, lam, w = lc.step(L, L["x0"], np.array([0, 0, uz]))
        if xn is None:
            row.append(f"{uz:+}: fail"); continue
        dzn = (xn[3:nq] - L["x0"][3:nq]).reshape(-1, 3)[node, 2] * 1e3
        row.append(f"{uz:+}: {dzn:+7.2f}")
    print(f"  {label:18}", " ".join(row))


class C3Series(C3PlusNP):
    """C3PlusNP with the stretch states appended (zero cost on them)."""

    def __init__(self, L, xd, N=5, w_Q=45.0, w_R=1.0, nq=27, NI=18, **kw):
        self._nq, self._NI = nq, NI
        super().__init__(L, np.r_[xd, np.zeros(NI)], N=N, w_Q=w_Q, w_R=w_R, **kw)

    def _build(self):
        nn = (self._nq - 3) // 3
        qv = np.array([10, 10, 0.01] + [200] * 3 * nn + [5] * 3 + [0.05] * 3 * nn
                      + [0.0] * self._NI)
        self.Q = 45.0 * qv
        super()._build()


def weights_series(NE, NI, w_G=0.03, w_U=0.26, g_int=1.0, g_eta_int=1.0,
                   g_eta_ee=100.0, g_lam=1.0):
    gl = np.r_[np.full(NE, g_lam), np.full(2 * NI, g_int)]
    ge = np.r_[np.full(4, g_eta_ee), np.ones(NE - 4), np.full(2 * NI, g_eta_int)]
    ul = np.r_[np.full(4, 400.0), np.full(NE - 4, 4.0), np.ones(2 * NI)]
    ue = np.ones(NE + 2 * NI)
    return dict(Gl=w_G * gl, Ge=w_G * ge, Ul=w_U * ul, Ue=w_U * ue)


def summarize(L, out, tgt, nq, label):
    X, lam, U = out["X"], out["lam"], out["U"]
    ee_f = max(l[:4].sum() for l in lam)
    ee_fd = max(l[:4].sum() for l in out["dlam"])
    err = lambda x: np.linalg.norm(x[3:nq].reshape(-1, 3) - tgt, axis=1).mean() * 100
    x = X[0].copy(); ok = True
    for u in U:
        x, _, _ = lc.step(L, x, u)
        if x is None:
            ok = False; break
    errT = err(x) if ok else np.nan
    smax = max(np.abs(xx[2 * nq:]).max() for xx in X) * 1e3
    print(f"{label}: res {out['hist'][-1][1]:.0e} | EE lam max z {ee_f:.2f} delta "
          f"{ee_fd:.2f} N | u0 {np.round(U[0], 2)} | plan err {err(X[0]):.2f} -> "
          f"{err(X[-1]):.2f} cm, true-LCP rollout -> {errT:.2f} cm | max stretch {smax:.2f} mm")
    return errT


def main():
    p = argparse.ArgumentParser()
    p.add_argument("lcs")
    p.add_argument("--xd", required=True, help=".npy C3 target state")
    p.add_argument("--k", type=float, nargs="+", default=[300.0, 1000.0, 3000.0])
    p.add_argument("--iters", type=int, nargs="+", default=[3, 20, 40])
    p.add_argument("--rho", type=float, default=1.4)
    a = p.parse_args()
    L = lc.load(a.lcs)
    xd = np.load(a.xd)
    nq, nn, NE, NI = dims(L)
    tgt = xd[3:nq].reshape(-1, 3)
    cols = np.where(np.abs(L["E"][0, :nq]) > 1e-9)[0]
    node = (cols[-1] - 3) // 3
    print(f"{nn} nodes, {NI} joints, EE contact node {node}, dt {L['dt']}; "
          f"yields [N] {np.round(L['c'][NE:NE + NI].min(), 2)}..{np.round(L['c'][NE:NE + NI].max(), 2)}")
    print("\nOne-step LCP: contacted node dz [mm] under EE force u_z [N]")
    push_response(L, nq, node, "rigid-plastic")
    Ls = {kk: series_lcs(L, kk) for kk in a.k}
    for kk, S in Ls.items():
        push_response(S, nq, node, f"series k={kk:g}")
    print("\nSag with no input over 5 steps (EE lifted off), max |node dz| [mm]:")
    for kk, S in Ls.items():
        S2 = dict(S); S2["c"] = S["c"].copy(); S2["c"][0:4] += 100
        x = S2["x0"].copy()
        for _ in range(5):
            x, _, _ = lc.step(S2, x, np.zeros(3))
        print(f"  k={kk:g}: {np.abs((x[3:nq] - S2['x0'][3:nq]).reshape(-1, 3)[:, 2]).max() * 1e3:.2f}")
    print("\nnumpy C3+ (no workspace/input limits), N = 5")
    from c3plus_np import weights
    c3 = C3PlusNP(L, xd)
    for it in a.iters:
        out = c3.solve(L["x0"], weights(NE=NE, NI=NI), admm_iter=it,
                       rho_scale=3.0 if it <= 3 else a.rho)
        X, lam = out["X"], out["lam"]
        print(f"  rigid-plastic iter {it:2}: res {out['hist'][-1][1]:.0e} | EE lam max "
              f"{max(l[:4].sum() for l in lam):.2f} N")
    for kk, S in Ls.items():
        c3s = C3Series(S, xd, nq=nq, NI=NI)
        for it in a.iters:
            out = c3s.solve(S["x0"], weights_series(NE, NI), admm_iter=it,
                            rho_scale=3.0 if it <= 3 else a.rho)
            summarize(S, out, tgt, nq, f"  series k={kk:<5g} iter {it:2}")


if __name__ == "__main__":
    main()
