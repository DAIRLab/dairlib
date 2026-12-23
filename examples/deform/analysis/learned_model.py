#!/usr/bin/env python3
"""T-071: a learned particle model as an alternative to the reduced model, offline.

A graph network in the style of RoboCraft: particles are nodes, joined to their
nearest neighbours, and the network maps the stroke (reference path of the tool and
feedforward force) to the displacement of every particle after one plan (0.25 s),
relative to holding still.  It is trained on the strokes that stroke_oracle simulated
(oracle_study.py simulate) and scored on runs it has not seen, by the same measures as the
planner's model: does it rank the candidate strokes of a state, and how much of the
best stroke's gain does its first choice reach?

Fixed before any result: folds are whole runs; the settings of the network are chosen on
the runs 000057 and 000058 (cross, bowl), which are not in the paper's table.

  train   needs torch (venv in /home/bibit/logs/learned_study).  Writes the predicted
          clouds of the held-out run: <work>/<tag>_<run><material>.npz
          With --export <file>, also the weights for the controller (learned_model_file).
  check   compares the controller's inference (bazel-bin/.../particle_net_check) with PyTorch.
  score   needs the environment of oracle_study.py.

Usage: learned_model.py train --out <oracle dir> --work <dir> --tag gnn --test 000022
           --train 000056 000057 ... [--materials friction05 ...] [--hidden 64] ...
       learned_model.py score --out <oracle dir> --work <dir> --tag gnn <run_dir> ...
"""
import argparse
import glob
import os.path as op
import re
import sys
import time

import numpy as np

R_EE = 0.0195
SCALE = 1e-3  # displacements in mm


def load(out, run, material=""):
    """Strokes of one run: particles of each state, and per stroke its state, reference
    path (6 x 3), mean feedforward force and true displacement relative to holding."""
    S = np.load(op.join(out, run + ".npz"))["S"]
    P, I, X, F, U, T = [], [], [], [], [], []
    for f in sorted(glob.glob(op.join(out, f"{run}{material}_sim_*.npz"))):
        t = float(re.search(r"_sim_([\d.]+)\.npz", f).group(1))
        s, z = S[np.abs(S[:, 0] - t) < 1e-3], np.load(f)
        assert len(s) == len(z["P"]) - 1, f
        I += [len(P)] * len(s)
        P.append(z["P0"])
        X.append(s[:, 5:41].reshape(-1, 6, 6)[:, :, :3])
        F.append(s[:, 41:56].reshape(-1, 5, 3).mean(1))
        U.append(z["P"][1:] - z["P"][0])
        T += [t] * len(s)
    return dict(P=np.array(P), I=np.array(I), X=np.vstack(X), F=np.vstack(F),
                U=np.vstack(U).astype(np.float32), T=np.array(T))


def join(parts):
    out, n = {k: [] for k in parts[0]}, 0
    for p in parts:
        for k in p:
            out[k].append(p[k] + n if k == "I" else p[k])
        n += len(p["P"])
    return {k: np.concatenate(v) for k, v in out.items()}


def train(a):
    import torch
    from torch import nn
    from scipy.spatial import cKDTree
    torch.set_num_threads(a.threads)
    torch.manual_seed(a.seed)
    rng = np.random.default_rng(a.seed)

    def tensors(D):
        nb = np.array([cKDTree(p).query(p, a.k + 1)[1][:, 1:] for p in D["P"]])
        return {"nb": torch.tensor(nb), **{k: torch.tensor(np.asarray(D[k], np.float32) if k != "I" else D[k])
                                           for k in "PIXFU"}}

    def mlp(i, o, h):
        return nn.Sequential(nn.Linear(i, h), nn.SiLU(), nn.Linear(h, h), nn.SiLU(), nn.Linear(h, o))

    class Net(nn.Module):
        def __init__(self, h, layers):
            super().__init__()
            self.enc = mlp(1 + 6 * 4 + 6, h, h)
            self.edge = nn.ModuleList(mlp(2 * h + 4, h, h) for _ in range(layers))
            self.node = nn.ModuleList(mlp(4 * h, h, h) for _ in range(layers))
            self.dec = mlp(h, 3, h)

        def forward(self, P, nb, X, F):
            B, N, K = nb.shape
            d = (P[:, None] - X[:, :, None]) / R_EE  # B x 6 x N x 3
            r = d.norm(dim=-1, keepdim=True)
            z = (P[..., 2:] - P[..., 2:].amin(1, keepdim=True)) / R_EE
            glob_ = torch.cat([(X[:, -1] - X[:, 0]) / 0.01, F], -1)[:, None].expand(B, N, 6)
            h = self.enc(torch.cat([z, torch.cat([d, r - 1], -1).permute(0, 2, 1, 3).reshape(B, N, -1),
                                    glob_], -1))
            touch = torch.softmax(-4 * r.amin(1), 1)  # weights the particles near the tool
            flat = (nb + N * torch.arange(B)[:, None, None]).reshape(-1)
            e = (P.reshape(-1, 3)[flat].reshape(B, N, K, 3) - P[:, :, None]) / 0.01
            e = torch.cat([e, e.norm(dim=-1, keepdim=True)], -1)
            for edge, node in zip(self.edge, self.node):
                hj = h.reshape(B * N, -1)[flat].reshape(B, N, K, -1)
                m = edge(torch.cat([h[:, :, None].expand(-1, -1, K, -1), hj, e], -1)).mean(2)
                h = h + node(torch.cat([h, m, h.mean(1, keepdim=True).expand_as(h),
                                        (touch * h).sum(1, keepdim=True).expand_as(h)], -1))
            return self.dec(h)  # mm

    D = join([load(a.out, r) for r in a.train])
    if a.fraction < 1:  # a random part of the strokes
        keep = rng.permutation(len(D["I"]))[:round(a.fraction * len(D["I"]))]
        D = {k: v if k == "P" else v[keep] for k, v in D.items()}
    Q, net = tensors(D), Net(a.hidden, a.layers)
    n = len(Q["I"])
    steps = a.steps
    opt = torch.optim.AdamW(net.parameters(), a.lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, a.lr, total_steps=steps, pct_start=0.1)
    t0, avg = time.time(), 0
    for i in range(steps):
        b = torch.tensor(rng.integers(n, size=a.batch))
        # the physics does not depend on the heading: random turn, half of them mirrored
        w = torch.tensor(rng.uniform(0, 2 * np.pi, a.batch), dtype=torch.float32)
        M = torch.zeros(a.batch, 3, 3)
        M[:, 0, 0], M[:, 0, 1], M[:, 1, 0], M[:, 1, 1], M[:, 2, 2] = w.cos(), -w.sin(), w.sin(), w.cos(), 1
        M[::2, :, 1] *= -1
        s = Q["I"][b]
        P, X = Q["P"][s] @ M.mT, Q["X"][b] @ M.mT
        F, U = (Q["F"][b][:, None] @ M.mT)[:, 0], Q["U"][b] @ M.mT / SCALE
        c = P.mean(1, keepdim=True)
        loss = ((net(P - c, Q["nb"][s], X - c, F) - U) ** 2).sum(-1).mean()
        opt.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(net.parameters(), 1.0)
        opt.step()
        sched.step()
        avg = 0.99 * avg + 0.01 * loss.item()
        if (i + 1) % max(steps // 8, 1) == 0:
            print(f"step {i + 1} loss {avg / (1 - 0.99 ** (i + 1)):.3f} mm^2, {time.time() - t0:.0f} s", flush=True)
    net.eval()
    if a.export:
        export(a, net, D, Q)
    for run in a.test or []:
        for mat in ["", *a.materials]:
            E = load(a.out, run, mat)
            q, out = tensors(E), []
            with torch.no_grad():
                for b in torch.arange(len(q["I"])).split(64):
                    s = q["I"][b]
                    c = q["P"][s].mean(1, keepdim=True)
                    out.append(net(q["P"][s] - c, q["nb"][s], q["X"][b] - c, q["F"][b]))
            u = torch.cat(out).numpy() * SCALE
            err, mag = (1e3 * np.sqrt(np.mean(np.sum(v ** 2, -1))) for v in (u - E["U"], E["U"]))
            print(f"{a.tag} {run}{mat}: displacement {mag:.2f} mm RMS, error {err:.2f}", flush=True)
            np.savez(op.join(a.work, f"{a.tag}_{run}{mat}.npz"), u=u.astype(np.float32), T=E["T"])


def export(a, net, D, Q):
    """Weights for the controller (format: particle_net.cc), and 64 random training strokes
    of one state with PyTorch's answers (<export>.cases, <export>.npy) for `check`."""
    import torch
    def ints(*v):
        return np.array(v, np.int32).tobytes()
    with open(a.export, "wb") as f:
        f.write(ints(a.k, a.layers))
        for m in [net.enc, *net.edge, *net.node, net.dec]:
            linear = [x for x in m if isinstance(x, torch.nn.Linear)]
            f.write(ints(len(linear)))
            for x in linear:
                f.write(ints(*x.weight.shape) + x.weight.detach().numpy().astype(np.float32).tobytes()
                        + x.bias.detach().numpy().astype(np.float32).tobytes())
    s = 0
    b = np.flatnonzero(D["I"] == s)[:64]
    c = D["P"][s].mean(0)
    with torch.no_grad():
        P = torch.tensor((D["P"][s] - c)[None].repeat(len(b), 0), dtype=torch.float32)
        u = net(P, Q["nb"][s][None].expand(len(b), -1, -1), torch.tensor(D["X"][b] - c, dtype=torch.float32), Q["F"][b])
    np.save(a.export + ".npy", u.numpy() * SCALE)
    with open(a.export + ".cases", "wb") as f:
        f.write(ints(D["P"].shape[1], len(b)) + D["P"][s].astype(np.float64).tobytes())
        for i in b:
            f.write(D["X"][i].astype(np.float64).tobytes() + D["F"][i].astype(np.float64).tobytes())


def check(a):
    """Compare the controller's C++ inference with PyTorch on the exported cases."""
    import subprocess
    root = op.join(op.dirname(op.abspath(__file__)), "../../..")
    out = a.export + ".out"
    subprocess.run([op.join(root, "bazel-bin/examples/deform/particle_net_check"), a.export, a.export + ".cases", out], check=True)
    u = np.load(a.export + ".npy")
    v = np.fromfile(out).reshape(u.shape)
    print(f"{len(u)} strokes: displacement up to {1e3 * np.abs(u).max():.2f} mm, C++ and PyTorch differ by at most "
          f"{1e3 * np.abs(u - v).max():.5f} mm")


def score_state(job):
    out, work, tag, d, mat, t, c = job
    import oracle_study as o
    run = op.basename(d.rstrip("/"))
    src = op.join(work, f"{tag}_{run}{mat}.npz")
    cache = op.join(work, f"cost_{tag}_{run}{mat}_{t:06.2f}.npy")
    if op.exists(cache) and op.getmtime(cache) > op.getmtime(src):
        return np.load(cache)
    P0 = np.load(op.join(out, f"{run}{mat}_sim_{t:06.2f}.npz"))["P0"].astype(float)
    z = np.load(src)
    target = o.target_of(d)
    J = [o.cost(target, p) + 1e6 * np.sum((p[:, :2].mean(0) - c) ** 2)
         for p in [P0, *(P0 + z["u"][np.abs(z["T"] - t) < 1e-3])]]
    np.save(cache, J[0] - np.array(J[1:]))
    return J[0] - np.array(J[1:])


def score(a):
    import multiprocessing as mp
    sys.path.insert(0, op.dirname(op.abspath(__file__)))
    import oracle_study as o
    from scipy.stats import spearmanr
    rng = np.random.default_rng(0)
    for mat in ["", *a.materials]:
        jobs, truth, ours = [], [], []
        for d in a.runs:
            run = op.basename(d.rstrip("/"))
            if not op.exists(op.join(a.work, f"{a.tag}_{run}{mat}.npz")):
                continue
            S, G = o.gains(argparse.Namespace(out=a.out, material=mat), d)
            c = np.load(op.join(a.out, run + ".npz"))["c"]
            V = np.load(op.join(a.out, run + ("_" + mat if mat else "") + ".npz"))["S"]
            for t, g in G.items():
                s, w = S[S[:, 0] == t], V[np.abs(V[:, 0] - t) < 1e-3]
                key = {(int(x[1]), int(x[2]), *np.round(x[5:8], 4)): x[3] - x[4] for x in w}
                p = np.array([key.get((int(x[1]), int(x[2]), *np.round(x[5:8], 4)), np.nan) for x in s])
                jobs.append((a.out, a.work, a.tag, d, mat, t, c))
                truth.append(g.sum(1))
                ours.append(p)
        if not jobs:
            continue
        with mp.Pool(a.jobs) as pool:
            learned = pool.map(score_state, jobs, chunksize=1)
        late = np.array([j[5] > 5 for j in jobs])

        def rows(pred):
            r = []
            for p, J in zip(pred, truth):
                ok = np.isfinite(p)
                i = np.flatnonzero(ok)[np.argmax(p[ok])]
                r.append((spearmanr(p[ok], J[ok])[0], J[i], J[ok].max()))
            return np.array(r)
        A, B = rows(ours), rows(learned)
        if a.tex and not mat:  # columns of oracle_study.write_tex: rank over all states, gain after 5 s
            i = rng.integers(len(A), size=(10000, len(A)))
            dr = np.quantile(np.median(B[i, 0] - A[i, 0], 1), [.025, .975])
            p, q = A[late], B[late]
            i = rng.integers(len(p), size=(10000, len(p)))
            ds = np.quantile(100 * (q[i, 1] - p[i, 1]).sum(1) / p[i, 2].sum(1), [.025, .975])
            with open(a.tex, "a") as f:
                f.write(f"{a.name} & {np.median(B[:, 0]):.2f} & $[{dr[0]:.2f}, {dr[1]:.2f}]$ & "
                        f"${100 * q[:, 1].sum() / q[:, 2].sum():.0f}$ & $[{ds[0]:.0f}, {ds[1]:.0f}]$ \\\\\n")
        for name, m in (("t<5", ~late), ("t>5", late)):
            p, q = A[m], B[m]
            i = rng.integers(len(p), size=(4000, len(p)))
            ds = 100 * (q[i, 1] - p[i, 1]).sum(1) / p[i, 2].sum(1)
            dr = np.median(q[i, 0] - p[i, 0], 1)
            f = "rank %.2f gain %3.0f harm %2.0f"
            v = lambda x: (np.median(x[:, 0]), 100 * x[:, 1].sum() / x[:, 2].sum(), 100 * np.mean(x[:, 1] < 0))
            print(f"{a.tag:10s} {mat or 'original':10s} {name} n {len(p):2d}  learned " + f % v(q) + "  model " + f % v(p)
                  + "  difference: gain [%.0f, %.0f], rank [%.2f, %.2f]" % (
                      *np.quantile(ds, [.025, .975]), *np.quantile(dr, [.025, .975])), flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("stage", choices=["train", "score", "check"])
    p.add_argument("runs", nargs="*")
    p.add_argument("--out")
    p.add_argument("--work")
    p.add_argument("--export", help="train: write the weights for the controller here")
    p.add_argument("--tag", default="gnn")
    p.add_argument("--train", nargs="+")
    p.add_argument("--test", nargs="+")
    p.add_argument("--materials", nargs="*", default=[])
    p.add_argument("--fraction", type=float, default=1)
    p.add_argument("--hidden", type=int, default=64)
    p.add_argument("--layers", type=int, default=3)
    p.add_argument("--k", type=int, default=8)
    p.add_argument("--batch", type=int, default=16)
    p.add_argument("--steps", type=int, default=6000)
    p.add_argument("--lr", type=float, default=2e-3)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--threads", type=int, default=2)
    p.add_argument("--jobs", type=int, default=6)
    p.add_argument("--tex", help="score: append one row of the paper's table to this file")
    p.add_argument("--name", default="Learned model")
    a = p.parse_intermixed_args()
    dict(train=train, score=score, check=check)[a.stage](a)


if __name__ == "__main__":
    main()
