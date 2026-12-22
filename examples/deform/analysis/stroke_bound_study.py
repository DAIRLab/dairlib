#!/usr/bin/env python3
"""T-061 study: how much of the remaining error could richer strokes remove?

Takes the dough at the end of finished runs and scores random single strokes
with the geometric prediction (skin_cost_study.py): starts spread over the
dough's surface, then
  family   what SC3 has: horizontal toward the dough's centroid (10-30 mm) and
           straight down (to the target's top at most);
  any dir  any direction into the dough, 5-30 mm.
Then it applies the best stroke 8 times over (greedy, re-sampled every time)
to see where each family would plateau if the prediction were exact.
Usage: stroke_bound_study.py <run> ...
"""
import multiprocessing as mp
import sys

from scipy.spatial import cKDTree

from skin_cost_study import R_EE, flow, imprint, np, op, re, sd, slide, sr
from node_motion_study import load_run

STARTS, ROUNDS = 120, 8


class FastT2:
    """T^2 [mm^2] as MeshTarget.particle_distance, with the depth from a 3 mm grid and fewer surface points."""

    def __init__(s, T, h=0.003, margin=0.04):
        s.h, s.lo = h, T.tris.reshape(-1, 3).min(0) - margin
        n = np.ceil((T.tris.reshape(-1, 3).max(0) + margin - s.lo) / h).astype(int) + 1
        G = s.lo + h * np.stack(np.meshgrid(*map(np.arange, n), indexing="ij"), -1).reshape(-1, 3)
        t = T.tris.reshape(-1, 3)
        box = ((G > t.min(0)) & (G < t.max(0))).all(1)
        inside = np.zeros(len(G), bool)
        inside[box] = sd.winding_number(G[box], T.tris) > 0.5
        S = cKDTree(T.points)
        depth = S.query(G)[0]
        depth[inside] = 0
        s.D = depth.reshape(n)
        k = np.random.default_rng(1).choice(len(T.points), min(1500, len(T.points)), replace=False,
                                            p=T.weights / T.weights.sum())
        s.Y = T.points[k]

    def __call__(s, P):
        i = np.round((P - s.lo) / s.h).astype(int)
        i = np.clip(i, 0, np.array(s.D.shape) - 1)
        return 1e6 * ((cKDTree(P).query(s.Y)[0] ** 2).mean() + (s.D[tuple(i.T)] ** 2).mean())


def job(d):
    _, _, config, seed, _ = sr.describe(d)
    name = sr.TARGETS[re.sub(r"_(surf|nv).*", "", config)]
    T = sd.MeshTarget(sd.load_obj(op.join(sr.TARGET_DIR, name + ".obj")))
    f = FastT2(T)
    _, times, frames, _, _ = load_run(d)
    rng = np.random.default_rng(0)
    out = [1e6 * T.particle_distance(frames[-1])]
    for family in ("family", "any dir"):
        P = frames[-1].copy()
        t2 = [f(P)]
        first = None
        for r in range(ROUNDS):
            c = P.mean(0)
            best = (t2[-1], None)
            for _ in range(STARTS):
                # a surface point: the farthest particle in a random direction
                u = rng.normal(size=3)
                u[2] = abs(u[2]) if rng.random() < 0.5 else 0.2 * u[2]
                u /= np.linalg.norm(u)
                p = P[np.argmax((P - c) @ u + 0.004 * rng.normal(size=len(P)))]
                for k in range(3):
                    if family == "family":
                        if u[2] > 0.6:
                            e = np.array([0, 0, -1.0])
                        else:
                            e = np.r_[c[:2] - p[:2], 0]
                    else:
                        e = -u + 0.8 * rng.normal(size=3)
                        e[2] = min(e[2], 0.2)
                    e /= np.linalg.norm(e)
                    L = (0.01, 0.02, 0.03)[k] if family == "family" else rng.uniform(0.003, 0.03)
                    a = p - e * R_EE
                    path = np.array([a + e * L * s for s in np.linspace(0, 1, 6)])
                    path[:, 2] = np.maximum(path[:, 2], 0.1 + R_EE)
                    if np.linalg.norm(path[-1] - path[0]) < 1e-3:
                        continue
                    e1 = path[-1] - path[0]
                    side = np.linalg.norm(e1[:2]) > 1e-6 and -e1[2] < 0.7 * np.linalg.norm(e1)
                    S = slide(P, path) if side else P
                    Q = flow(imprint(S, path), S, path)
                    v = f(Q)
                    if v < best[0]:
                        best = (v, Q)
            if best[1] is None:
                break
            P = best[1]
            t2.append(best[0])
        out.append(t2)
    return f"{op.basename(d)} {config} s{seed}", out


if __name__ == "__main__":
    with mp.Pool(12) as pool:
        for label, o in pool.imap(job, sys.argv[1:]):
            print(label, f"(exact T {o[0]**.5:.2f})", " | ".join(f"{n}: first stroke {100*(1-t[1]/t[0]) if len(t) > 1 else 0:.1f}%, T {t[0]**.5:.2f} -> "
                  + " ".join(f"{v**.5:.2f}" for v in t[1:]) for n, t in zip(("family", "any dir"), o[1:])), flush=True)
