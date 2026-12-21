#!/usr/bin/env python3
"""T-022: load an LCS dumped by franka_deform_controller (env DEFORM_LCS_DUMP_DIR=<dir>, one lcs_<k>.txt per plan:
first knot of the current-location LCS and its state) and solve it forward as a true LCP (Lemke)."""
import sys
import numpy as np


def load(path):
    out, lines = {}, open(path).read().split("\n")
    i = 0
    while i < len(lines):
        h = lines[i].split()
        if len(h) == 3 and not h[0][0].isdigit() and h[0][0] != "-":
            r, c = int(h[1]), int(h[2])
            vals = [list(map(float, lines[i + 1 + k].split())) for k in range(r)]
            out[h[0]] = np.array(vals).reshape(r, c)
            i += 1 + r
        else:
            i += 1
    for k in ("x0", "d", "c"):
        out[k] = out[k].ravel()
    out["n_internal"] = int(out["n_internal"][0, 0])
    out["dt"] = float(out["dt"][0, 0])
    return out


def lemke(M, q, max_iter=10000, tol=1e-12):
    """Solve 0 <= z _|_ Mz + q >= 0 with Lemke's method (covering vector 1)."""
    n = len(q)
    if np.all(q >= 0):
        return np.zeros(n), 0
    # Tableau: w - M z - e z0 = q
    T = np.hstack([np.eye(n), -M, -np.ones((n, 1)), q.reshape(-1, 1)])
    basis = list(range(n))  # w basic
    r = int(np.argmin(q))
    entering = 2 * n  # z0
    for it in range(max_iter):
        # pivot on (r, entering)
        T[r] /= T[r, entering]
        for i in range(n):
            if i != r and abs(T[i, entering]) > 0:
                T[i] -= T[i, entering] * T[r]
        leaving = basis[r]
        basis[r] = entering
        if leaving == 2 * n:
            break
        # complement of leaving
        entering = leaving + n if leaving < n else leaving - n
        col = T[:, entering]
        mask = col > tol
        if not np.any(mask):
            return None, it  # ray termination
        ratios = np.full(n, np.inf)
        ratios[mask] = T[mask, -1] / col[mask]
        rmin = ratios.min()
        cand = np.where(ratios <= rmin + 1e-12)[0]
        # prefer z0 leaving
        r = next((i for i in cand if basis[i] == 2 * n), cand[0])
    z = np.zeros(2 * n + 1)
    for i, b in enumerate(basis):
        z[b] = T[i, -1]
    return z[n:2 * n], it


def step(L, x, u):
    q = L["E"] @ x + L["H"] @ u + L["c"]
    lam, it = lemke(L["F"], q)
    if lam is None:
        return None, None, None
    w = L["F"] @ lam + q
    xn = L["A"] @ x + L["B"] @ u + L["D"] @ lam + L["d"]
    return xn, lam, w


def report(L, x, u, label):
    nq = len(x) // 2
    ni = L["n_internal"]
    ne = L["F"].shape[0] - 3 * ni
    xn, lam, w = step(L, x, u)
    if xn is None:
        print(f"{label}: Lemke ray termination")
        return None
    comp = np.max(np.abs(lam * w))
    dq = (xn[:nq] - x[:nq]).reshape(-1, 3) * 1e3  # mm
    li = lam[ne:]
    gamma = li[:ni]
    sig = li[ni:].reshape(ni, 2)
    slide = np.sum(gamma > 1e-9)
    print(f"{label}: u={np.round(u, 2)} minw={w.min():.2e} comp={comp:.1e} "
          f"ext_lam_sum={lam[:ne].sum():.3f} sliding={slide}/{ni} "
          f"EE dz={dq[0, 2]:+.3f} mm  node dz mm (min/max)="
          f"{dq[1:, 2].min():+.3f}/{dq[1:, 2].max():+.3f} "
          f"|node dq| max={np.abs(dq[1:]).max():.3f}")
    return xn, lam, w, dq, gamma, sig


if __name__ == "__main__":
    L = load(sys.argv[1])
    x0 = L["x0"]
    nq = len(x0) // 2
    ni = L["n_internal"]
    ne = L["F"].shape[0] - 3 * ni
    print("n_x", len(x0), "n_u", L["B"].shape[1], "n_lam_ext", ne, "n_int", ni,
          "dt", L["dt"])
    print("EE pos", x0[:3], "nodes z", np.round(x0[3:nq:3 + 0][:0], 3))
    nodes = x0[3:nq].reshape(-1, 3)
    print("nodes:\n", np.round(nodes, 4))
    print("yield (c_int slack rows):", np.round(L["c"][ne:ne + ni], 3))
    print("c_ext:", np.round(L["c"][:ne], 4))
    # which state columns each external contact row touches (q part)
    for k in range(0, ne, 4):
        cols = np.where(np.abs(L["E"][k, :nq]) > 1e-9)[0]
        print(f"ext row {k}: q cols {cols.tolist()}")
    report(L, x0, np.zeros(3), "u=0")
    report(L, x0, np.array([0, 0, 0.6]), "logged-ish u")
