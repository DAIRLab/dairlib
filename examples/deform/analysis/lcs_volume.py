#!/usr/bin/env python3
"""T-022: augment a dumped LCS with linearized volume preservation for each
tetrahedron of the reduced model (incompressible plastic flow, as in the MPM
dough).  Each tet t adds two complementarity pairs (p+, p-) that act like a
plastic joint with infinite yield on the volume rate:
    0 <= p+ _|_  J_t v_next >= 0,   0 <= p- _|_ -J_t v_next >= 0,
so J_t v_next = 0 (dV_t/dt = 0), with generalized force J_t^T (p+ - p-).
J_t = dV_t/dq (point-mass nodes).  New lambdas are appended at the end."""
import numpy as np

TETS = [[2, 5, 7, 6], [0, 2, 7, 3], [0, 2, 5, 7], [0, 1, 5, 2], [0, 4, 7, 5]]


def tet_grad(P):
    a, b, c, d = P
    V = np.dot(b - a, np.cross(c - a, d - a)) / 6
    gb = np.cross(c - a, d - a) / 6
    gc = np.cross(d - a, b - a) / 6
    gd = np.cross(b - a, c - a) / 6
    ga = -(gb + gc + gd)
    return V, [ga, gb, gc, gd]


def augment(L, tets=TETS, scale=1e3):
    """scale multiplies J (units: 1e3 -> rows in (1e-3 m^3)/s) to keep the
    LCP well conditioned; it only rescales the multipliers."""
    nq = len(L["x0"]) // 2
    x = L["x0"]
    nodes = x[3:nq].reshape(-1, 3)
    rows = []
    for t in tets:
        V, g = tet_grad(nodes[t])
        j = np.zeros(nq)
        for k, gk in zip(t, g):
            j[3 + 3 * k:6 + 3 * k] = gk * scale
        rows += [j, -j]
    Jv = np.array(rows)  # (2T) x nq, acts on velocities
    nv = len(rows); dt = L["dt"]
    # Minv on velocity rows: D_v col = dt * Minv * J^T; recover Minv diag
    # from B (EE) and internal columns, as in lcs_ee_contact.minv_diag
    from lcs_ee_contact import minv_diag
    Mi = minv_diag(L)
    Dq_new = dt * dt * (Mi[:, None] * Jv.T)
    Dv_new = dt * (Mi[:, None] * Jv.T)
    out = {k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in L.items()}
    D = np.hstack([L["D"], np.vstack([Dq_new, Dv_new])])
    Dv = D[nq:, :]
    E_new = Jv @ L["A"][nq:, :]
    F_new_rows = Jv @ Dv                       # new rows, all columns
    H_new = Jv @ L["B"][nq:, :]
    c_new = Jv @ L["d"][nq:]
    nl = L["F"].shape[0]
    F = np.zeros((nl + nv, nl + nv))
    F[:nl, :nl] = L["F"]
    # coupling: existing rows' velocity Jacobian (E's v part) times new D_v
    F[:nl, nl:] = L["E"][:, nq:] @ Dv_new
    F[nl:, :] = F_new_rows
    out.update(D=D, E=np.vstack([L["E"], E_new]), F=F,
               H=np.vstack([L["H"], H_new]), c=np.r_[L["c"], c_new])
    out["n_volume"] = nv
    return out
