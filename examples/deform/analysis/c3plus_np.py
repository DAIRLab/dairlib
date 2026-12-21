#!/usr/bin/env python3
"""T-022: numpy re-implementation of C3+ (c3/core/c3.cc + c3_plus.cc) on a
dumped LCS, without the inequality constraints (workspace / input limits),
so ADMM settings can be swept offline.  z = [x, lambda, u, eta] per knot."""
import numpy as np
import lcs_lcp as lc

NE, NI = 20, 18


def weights(w_G=0.03, w_U=0.26, g_int=1.0, g_eta_int=1.0, g_eta_ee=100.0,
            g_lam=1.0, NE=NE, NI=NI):
    """ADMM penalty G and projection weights U (diagonals) as in
    parameters/elastoplastic_sc3_options.yaml; NE external and NI internal
    (joint) complementarity sizes come from dims(L)."""
    nl = NE + 3 * NI
    gl = np.r_[np.full(NE, g_lam), np.full(3 * NI, g_int)]
    ge = np.r_[np.full(4, g_eta_ee), np.ones(NE - 4), np.full(3 * NI, g_eta_int)]
    ul = np.r_[np.full(4, 400.0), np.full(NE - 4, 4.0), np.ones(3 * NI)]
    ue = np.ones(nl)
    return dict(Gl=w_G * gl, Ge=w_G * ge, Ul=w_U * ul, Ue=w_U * ue)


def dims(L):
    """(n_q, n_nodes, NE, NI) of a dumped LCS."""
    nq = len(L["x0"]) // 2
    ni = L["n_internal"]
    return nq, (nq - 3) // 3, L["F"].shape[0] - 3 * ni, ni


class C3PlusNP:
    def __init__(self, L, xd, N=5, w_Q=45.0, w_R=1.0, scale=True,
                 final_scaling=1000.0, final_idx=(0, 1, 2, 3)):
        self.L = L; self.N = N
        A, B, D, d, E, F, H, c = (L[k] for k in "ABDdEFHc")
        self.s = np.linalg.norm(A) / np.linalg.norm(D) if scale else 1.0
        s = self.s
        self.A, self.B, self.D, self.d = A, B, D * s, d
        self.E, self.F, self.H, self.c = E / s, F, H / s, c / s
        self.nx, self.nu, self.nl = A.shape[0], B.shape[1], D.shape[1]
        nn = (self.nx // 2 - 3) // 3
        qv = np.array([10, 10, 0.01] + [200] * 3 * nn + [5] * 3 + [0.05] * 3 * nn)
        self.Q = w_Q * qv; self.R = w_R * np.full(self.nu, 0.01)
        self.xd = xd
        self.final_scaling = final_scaling; self.final_idx = list(final_idx)
        self._build()

    def _idx(self, i):
        """Offsets of x_i (i <= N) and of lambda_i, u_i, eta_i (i < N)."""
        nx, nl, nu, N = self.nx, self.nl, self.nu, self.N
        nxs = nx * (N + 1); per = nl + nu + nl
        xo = nx * i
        b = nxs + per * i
        return xo, b, b + nl, b + nl + nu

    def _build(self):
        nx, nl, nu, N = self.nx, self.nl, self.nu, self.N
        self.nvar = nx * (N + 1) + (2 * nl + nu) * N
        rows = []
        neq = nx + N * nx + N * nl
        Aeq = np.zeros((neq, self.nvar)); beq = np.zeros(neq)
        r = 0
        x0o = self._idx(0)[0]
        Aeq[r:r + nx, x0o:x0o + nx] = np.eye(nx); r += nx  # x0 set at solve
        self.r_x0 = 0
        for i in range(N):
            xo, lo, uo, eo = self._idx(i)
            xn = self._idx(i + 1)[0]
            Aeq[r:r + nx, xn:xn + nx] = -np.eye(nx)
            Aeq[r:r + nx, xo:xo + nx] = self.A
            Aeq[r:r + nx, uo:uo + nu] = self.B
            Aeq[r:r + nx, lo:lo + nl] = self.D
            beq[r:r + nx] = -self.d; r += nx
            Aeq[r:r + nl, eo:eo + nl] = -np.eye(nl)
            Aeq[r:r + nl, xo:xo + nx] = self.E
            Aeq[r:r + nl, lo:lo + nl] = self.F
            Aeq[r:r + nl, uo:uo + nu] = self.H
            beq[r:r + nl] = -self.c; r += nl
        self.Aeq, self.beq = Aeq, beq
        h = np.zeros(self.nvar); g = np.zeros(self.nvar)
        for i in range(N + 1):
            xo = self._idx(i)[0]
            h[xo:xo + nx] = 2 * self.Q; g[xo:xo + nx] = -2 * self.Q * self.xd
        for i in range(N):
            uo = self._idx(i)[2]
            h[uo:uo + nu] = 2 * self.R
        self.h0, self.g0 = h, g

    def qp(self, x0, Gl, Ge, WDl, WDe):
        h = self.h0.copy(); g = self.g0.copy()
        for i in range(self.N):
            _, lo, uo, eo = self._idx(i)
            nl = self.nl
            h[lo:lo + nl] += 2 * Gl[i]; g[lo:lo + nl] += -2 * Gl[i] * WDl[i]
            h[eo:eo + nl] += 2 * Ge[i]; g[eo:eo + nl] += -2 * Ge[i] * WDe[i]
        beq = self.beq.copy(); beq[:self.nx] = x0
        n, m = self.nvar, len(beq)
        K = np.zeros((n + m, n + m))
        K[:n, :n] = np.diag(h + 1e-9); K[:n, n:] = self.Aeq.T; K[n:, :n] = self.Aeq
        sol = np.linalg.solve(K, np.r_[-g, beq])
        y = sol[:n]
        X = [y[self._idx(i)[0]:self._idx(i)[0] + self.nx] for i in range(self.N + 1)]
        Lm = [y[self._idx(i)[1]:self._idx(i)[1] + self.nl] for i in range(self.N)]
        U = [y[self._idx(i)[2]:self._idx(i)[2] + self.nu] for i in range(self.N)]
        Et = [y[self._idx(i)[3]:self._idx(i)[3] + self.nl] for i in range(self.N)]
        return X, Lm, U, Et

    def solve(self, x0, W, admm_iter=3, rho_scale=3.0, verbose=False,
              dl0=None, de0=None):
        """dl0, de0: optional initial projections (unscaled lambda / eta),
        to warm-start ADMM in a chosen contact mode."""
        N, nl = self.N, self.nl
        Gl = [W["Gl"].copy() for _ in range(N)]; Ge = [W["Ge"].copy() for _ in range(N)]
        dl = [np.zeros(nl) if dl0 is None else dl0 / self.s for _ in range(N)]
        de = [np.zeros(nl) if de0 is None else de0 / self.s for _ in range(N)]
        wl = [np.zeros(nl) for _ in range(N)]; we = [np.zeros(nl) for _ in range(N)]
        hist = []
        for it in range(admm_iter):
            X, Lm, U, Et = self.qp(x0, Gl, Ge, [dl[i] - wl[i] for i in range(N)],
                                   [de[i] - we[i] for i in range(N)])
            res = []
            for i in range(N):
                lc_ = wl[i] + Lm[i]; ec = we[i] + Et[i]
                larger = ec * np.sqrt(W["Ue"]) > lc_ * np.sqrt(W["Ul"])
                dl[i] = np.maximum(np.where(larger, 0, lc_), 0)
                de[i] = np.maximum(np.where(larger, ec, 0), 0)
                res.append(max(np.abs(Lm[i] - dl[i]).max(), np.abs(Et[i] - de[i]).max()))
                wl[i] = (wl[i] + Lm[i] - dl[i]) / rho_scale
                we[i] = (we[i] + Et[i] - de[i]) / rho_scale
                Gl[i] = Gl[i] * rho_scale; Ge[i] = Ge[i] * rho_scale
            hist.append((it, max(res), self.s * sum(Lm[i][:4].sum() for i in range(N)),
                         self.s * sum(dl[i][:4].sum() for i in range(N))))
            if verbose:
                print(f"  it {it}: max|z-delta| {max(res):.3e}  EE lam sum z {hist[-1][2]:.3f} delta {hist[-1][3]:.3f}")
        # final solve
        Glf, Gef = [], []
        for i in range(N):
            gl, ge = Gl[i].copy(), Ge[i].copy()
            for k in self.final_idx:
                if dl[i][k] == 0:
                    gl[k] *= self.final_scaling
                else:
                    ge[k] *= self.final_scaling
            Glf.append(gl); Gef.append(ge)
        X, Lm, U, Et = self.qp(x0, Glf, Gef, dl, de)
        return dict(X=X, lam=[l * self.s for l in Lm], U=U, eta=Et,
                    dlam=[l * self.s for l in dl], hist=hist)


def summarize(L, out, tgt, label):
    X, lam, U = out["X"], out["lam"], out["U"]
    nq = len(X[0]) // 2
    ee_f = max(l[:4].sum() for l in lam)
    ee_fd = max(l[:4].sum() for l in out["dlam"])
    dz = (X[1][3:nq] - X[0][3:nq]).reshape(-1, 3)[:, 2] * 1e3
    err0 = np.linalg.norm(X[0][3:nq].reshape(-1, 3) - tgt, axis=1).mean() * 100
    errN = np.linalg.norm(X[-1][3:nq].reshape(-1, 3) - tgt, axis=1).mean() * 100
    # true LCP rollout with the planned inputs
    x = X[0].copy()
    for k in range(len(U)):
        x, _, _ = lc.step(L, x, U[k])
        if x is None:
            break
    errT = np.nan if x is None else np.linalg.norm(x[3:nq].reshape(-1, 3) - tgt, axis=1).mean() * 100
    print(f"{label}: EE lam max(z) {ee_f:.2f} max(delta) {ee_fd:.2f} N | u0 {np.round(U[0], 2)} "
          f"| plan node err {err0:.2f} -> {errN:.2f} cm, true LCP rollout -> {errT:.2f} cm "
          f"| plan node dz0 mm {np.round(dz, 1)}")
