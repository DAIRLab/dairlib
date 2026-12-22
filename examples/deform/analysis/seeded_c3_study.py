#!/usr/bin/env python3
"""T-062 study (slow: ~1 min per state): does C3+ find useful contact when ADMM starts from the contact
mode of the best sampled primitive instead of from zero?

For LCS dumps of a surf20 replay (DEFORM_LCS_DUMP_DIR): roll out primitives
(PD-tracked straight strokes in 16 horizontal directions and down) through the
true LCP, take the one with the lowest C3 cost, and compare that cost with the
true-LCP rollouts of the inputs that C3+ plans from zero (cold) and from the
primitive's complementarity variables (seeded).

Usage: seeded_c3_study.py <node targets as goal_params.yaml> <lcs_k.txt> ...
"""
import re
import sys

import numpy as np

import lcs_lcp as lc
from c3plus_np import C3PlusNP, dims, weights
from node_motion_study import lemke

lc.lemke = lemke
KP, KD, N = 2000.0, 200.0, 5


def rollout(L, U=None, ref=None, ff=None):
    x, nq = L["x0"].copy(), len(L["x0"]) // 2
    X, lam, eta, Us = [x], [], [], []
    for k in range(N):
        if U is None:
            u = KP * (ref[k][0] - x[:3]) + KD * (ref[k][1] - x[nq:nq + 3]) + ff[k]
        else:
            u = U[k]
        x, l, w = lc.step(L, x, u)
        if x is None:
            return None
        X.append(x), lam.append(l), eta.append(w), Us.append(u)
    return X, lam, eta, Us


def cost(c3, X, U):
    return sum((c3.Q * (x - c3.xd) ** 2).sum() for x in X) + sum((c3.R * u ** 2).sum() for u in U)


def main():
    s = open(sys.argv[1]).read()
    s = re.search(r"(?m)^fixed_node_targets_vector: (\[\[.*?\]\])", s, re.S).group(1)
    tgt = np.array(eval(re.sub(r"#.*", "", s)))
    for f in sys.argv[2:]:
        L = lc.load(f)
        nq, nn, NE, NI = dims(L)
        x0 = L["x0"].copy()
        x0[nq:] = 0
        L["x0"] = x0
        xd = np.zeros(2 * nq)
        xd[:3] = x0[:3]
        xd[3:27] = tgt.ravel()
        lo, hi = tgt.min(0), tgt.max(0)
        xd[27:30] = np.clip(x0[27:30], lo, hi)
        c3 = C3PlusNP(L, xd, N=N)
        c3.Q[:3] = 0  # score and plan the dough only
        c3._build()
        hold = cost(c3, *(lambda r: (r[0], r[3]))(rollout(L, U=[np.zeros(3)] * N)))
        best = None
        dirs = [np.array([np.cos(a), np.sin(a), 0]) for a in np.arange(16) * np.pi / 8] + [np.array([0, 0, -1.0])]
        for d in dirs:
            for dist in (0.01, 0.02, 0.03):
                ref = [(x0[:3] + d * dist * k / N, d * dist / (N * L["dt"])) for k in range(N)]
                r = rollout(L, ref=ref, ff=[3 * d] * N)
                if r and (best is None or cost(c3, r[0], r[3]) < best[0]):
                    best = (cost(c3, r[0], r[3]), r, d, dist)
        J, r, d, dist = best
        out = [f"{f[-9:-4]} hold {hold:7.1f} | primitive {J:7.1f} ({np.round(d, 1)}, {1e3*dist:.0f} mm)"]
        for name, W, scale, it in (("cold", weights(NE=NE, NI=NI), 1.15, 60),
                                   ("seeded", weights(NE=NE, NI=NI), 1.15, 60),
                                   ("seeded, 10x G", weights(w_G=0.3, NE=NE, NI=NI), 1.15, 40)):
            if name == "cold":
                sol = c3.solve(x0, W, it, scale)
            else:
                sol = solve_seeded(c3, x0, W, it, scale, r[1], r[2])
            q = rollout(L, U=sol["U"])
            out.append(f"{name} {cost(c3, q[0], sol['U']):7.1f} (F {max(l[:4].sum() for l in sol['lam']):.1f} N, "
                       f"res {sol['hist'][-1][1]:.1e})" if q else f"{name} failed")
        print(" | ".join(out), flush=True)


def solve_seeded(c3, x0, W, iters, rho_scale, lam, eta):
    """C3PlusNP.solve with per-knot initial projections."""
    s, N_ = c3.s, c3.N
    Gl, Ge = [W["Gl"].copy() for _ in range(N_)], [W["Ge"].copy() for _ in range(N_)]
    # eta = E x + F lam + H u + c, all divided by s in the scaled LCS
    dl, de = [l / s for l in lam], [e / s for e in eta]
    wl, we = [0 * l for l in dl], [0 * e for e in de]
    hist = []
    for it in range(iters):
        X, Lm, U, Et = c3.qp(x0, Gl, Ge, [a - b for a, b in zip(dl, wl)], [a - b for a, b in zip(de, we)])
        res = 0
        for i in range(N_):
            a, b = wl[i] + Lm[i], we[i] + Et[i]
            larger = b * np.sqrt(W["Ue"]) > a * np.sqrt(W["Ul"])
            dl[i], de[i] = np.maximum(np.where(larger, 0, a), 0), np.maximum(np.where(larger, b, 0), 0)
            res = max(res, np.abs(Lm[i] - dl[i]).max(), np.abs(Et[i] - de[i]).max())
            wl[i], we[i] = (a - dl[i]) / rho_scale, (b - de[i]) / rho_scale
            Gl[i], Ge[i] = Gl[i] * rho_scale, Ge[i] * rho_scale
        hist.append((it, res))
    X, Lm, U, Et = c3.qp(x0, Gl, Ge, dl, de)
    return dict(X=X, lam=[l * s for l in Lm], U=U, hist=hist)


if __name__ == "__main__":
    main()
