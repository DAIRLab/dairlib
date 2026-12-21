#!/usr/bin/env python3
"""T-022: rebuild the Anitescu EE-node contact block (rows/cols 0-3) of a
dumped LCS for a chosen node and EE position (point masses, 2 friction
directions), following c3/multibody/lcs_factory.cc and
elastoplastic_lcs_factory.cc.  Verified against the dumped block."""
import numpy as np

R_EE = 0.0195
NQ = 27; NE = 20; NI = 18  # module defaults; set_dims(L) updates them


def set_dims(L):
    global NQ, NE, NI
    NQ = len(L["x0"]) // 2; NI = L["n_internal"]; NE = L["F"].shape[0] - 3 * NI


def minv_diag(L):
    dt = L["dt"]; D = L["D"]
    set_dims(L)
    m = np.zeros(NQ)
    m[0:3] = L["B"][NQ:NQ + 3, :].diagonal() / dt
    # nodes from internal sigma columns: D[v, col] = dt * Minv * Jp^T
    for col in range(NE + NI, NE + 3 * NI):
        v = D[NQ:, col] / dt
        for b in range(1, NQ // 3):
            seg = v[3 * b:3 * b + 3]
            if np.abs(seg).max() > 1e-12 and m[3 * b] == 0:
                # Jp entry for this node is a unit vector (+-n); |Minv n| = Minv
                m[3 * b:3 * b + 3] = np.linalg.norm(seg)
    return m


def tangents(n):
    a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    t1 = np.cross(n, a); t1 /= np.linalg.norm(t1); t2 = np.cross(n, t1)
    return t1, t2


def contact_rows(x, node, mu, r_node, t_dirs=None):
    pe = x[0:3]; pn = x[3 + 3 * node:6 + 3 * node]
    dvec = pe - pn; dist = np.linalg.norm(dvec); n = dvec / dist
    phi = dist - R_EE - r_node
    t1, t2 = tangents(n) if t_dirs is None else t_dirs
    def J(vec):
        j = np.zeros(NQ); j[0:3] = vec; j[3 + 3 * node:6 + 3 * node] = -vec
        return j
    Jn = J(n)
    Jt = np.array([J(t1), J(-t1), J(t2), J(-t2)])
    Jc = Jn[None, :] + mu * Jt
    return phi, Jn, Jc


def rebuild(L, x, node, mu=1.0, r_node=0.01, t_dirs=None):
    """Return a copy of L whose EE contact block uses (node, x)."""
    L = {k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in L.items()}
    dt = L["dt"]; Mi = minv_diag(L)
    phi, Jn, Jc = contact_rows(x, node, mu, r_node, t_dirs)
    MiJcT = Mi[:, None] * Jc.T  # 27 x 4
    L["D"][:NQ, 0:4] = dt * dt * MiJcT
    L["D"][NQ:, 0:4] = dt * MiJcT
    # E rows: q part Jn/dt (Jf_q = 0 for point masses), v part Jc (Jf_v = 0)
    L["E"][0:4, :] = 0
    L["E"][0:4, :NQ] = np.tile(Jn / dt, (4, 1))
    L["E"][0:4, NQ:] = Jc
    # F: ext-ext block rows/cols 0-3 with all ext contacts; and coupling
    D_v = L["D"][NQ:, :]  # dt * Minv * J^T for every lambda column
    F = L["F"]
    # rows 0-3 (Anitescu): dt * Jc * Minv * J_other^T = Jc @ D_v[:, other]
    F[0:4, :] = Jc @ D_v
    # columns 0-3 for other ext rows: their J_c @ (dt Minv Jc^T)
    # other rows k: F[k, 0:4] = J_k @ D_v[:, 0:4]; recover J_k from E's v part
    for k in range(4, F.shape[0]):
        if k < NE:
            Jk = L["E"][k, NQ:]
        else:  # internal rows: sigma rows have E v part = Jp, slack rows 0
            Jk = L["E"][k, NQ:]
        F[k, 0:4] = Jk @ D_v[:, 0:4]
    # H: dt * Jc * Jf_u, Jf_u = Minv * B_dyn (EE force on EE xyz)
    L["H"][0:4, :] = Jc[:, 0:3] * Mi[0:3] * dt
    # c: phi/dt + dt*Jc*d_v - Jn*q*/dt
    dv = L["d"][NQ:] / dt
    L["c"][0:4] = phi / dt + dt * Jc @ dv - (Jn @ x[:NQ]) / dt
    L["x0"] = x.copy()
    return L, phi


if __name__ == "__main__":
    import sys
    import lcs_lcp as lc
    L = lc.load(sys.argv[1])
    x = L["x0"]
    # which node is in the dumped EE contact?
    cols = np.where(np.abs(L["E"][0, :NQ]) > 1e-9)[0]
    node = (cols[-1] - 3) // 3
    # recover tangent dirs from the dumped E v-part rows (Jc = Jn + mu*Jt)
    n = L["E"][0, :NQ][0:3] * L["dt"]; n /= np.linalg.norm(n)
    Ev = L["E"][0:4, NQ:NQ + 3]
    for mu in (0.4165, 1.0, 0.4615):
        T = (Ev - n[None, :]) / mu
        t1, t2 = T[0], T[2]
        L2, phi = rebuild(L, x, node, mu=mu, t_dirs=(t1, t2))
        errs = {k: np.abs(L2[k][0:4] - L[k][0:4]).max() for k in ("E", "H", "c")}
        errs["D"] = np.abs(L2["D"][:, 0:4] - L["D"][:, 0:4]).max()
        errs["Fcol"] = np.abs(L2["F"][:, 0:4] - L["F"][:, 0:4]).max()
        print(f"mu {mu}: node {node} phi {phi*1e3:.2f} mm |t1| {np.linalg.norm(t1):.3f}", {k: f"{v:.1e}" for k, v in errs.items()})
