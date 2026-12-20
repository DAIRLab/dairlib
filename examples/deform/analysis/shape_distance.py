#!/usr/bin/env python3
"""T-007 prototype: a full-shape error that is comparable across SC3 samples.

The reduced shape S is the closed surface of the 8 support-point nodes (the 12
boundary triangles of the 5 fixed tetrahedra), optionally with the 9th node p
(T-006): the hex face that the ray centroid -> p crosses is replaced by the
4-triangle tent through p.  The target is the box spanned by the goal's node
targets.  The error is the two-sided L2 surface distance

  E(S, T) = mean_{y on dT} d(y, dS)^2 + mean_{z on dS} d(z, dT)^2

with area-weighted, deterministic quadrature on both surfaces, so it does not
depend on how dS is triangulated or which face p is on.  sqrt(E) is reported
in mm.

The same two terms computed from the MPM particles (target surface -> nearest
particle, and the depth of particles outside the target) give the "true"
shape error, so a run log shows how well each reduced error tracks it.

Usage:
  python3 examples/deform/analysis/shape_distance.py <run_dir> [<run_dir> ...]
      [--stride N] [--csv out.csv] [--target-mesh target.obj]
Prints, per run, the correlation over time of the true shape error with (a)
the 8-node error used today and (b) the reduced shape distance.
"""

import argparse
import os.path as op
import sys

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import analyze_run  # noqa: E402  (sets the lcmtypes path)
import lcm  # noqa: E402
from dairlib import (lcmt_tetrahedra, lcmt_material_points,  # noqa: E402
                     lcmt_elastoplastic_network)

# reduced_model_params.yaml: support directions and fixed tetrahedra.
DIRECTIONS = np.array([[1, 1, 1], [-1, 1, 1], [-1, -1, 1], [1, -1, 1],
                       [1, 1, -1], [-1, 1, -1], [-1, -1, -1], [1, -1, -1]],
                      float)
TETS = np.array([[2, 5, 7, 6], [0, 2, 7, 3], [0, 2, 5, 7], [0, 1, 5, 2],
                 [0, 4, 7, 5]])


def boundary_triangles(tets=TETS, ref=DIRECTIONS):
    """Triangles in exactly one tet, oriented outward on `ref`; and the index
    of each one's coplanar partner (same hex face)."""
    count = {}
    for t in tets:
        for f in ([t[0], t[1], t[2]], [t[0], t[1], t[3]], [t[0], t[2], t[3]],
                  [t[1], t[2], t[3]]):
            key = tuple(sorted(f))
            count[key] = count.get(key, 0) + 1
    tris = [list(k) for k, c in count.items() if c == 1]
    centroid = ref.mean(axis=0)
    for tri in tris:
        a, b, c = ref[tri]
        if np.cross(b - a, c - a) @ (a - centroid) < 0:
            tri[1], tri[2] = tri[2], tri[1]
    tris = np.array(tris)
    normals = np.cross(ref[tris[:, 1]] - ref[tris[:, 0]],
                       ref[tris[:, 2]] - ref[tris[:, 0]])
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    partner = np.full(len(tris), -1)
    for i in range(len(tris)):
        for j in range(len(tris)):
            if i != j and len(set(tris[i]) & set(tris[j])) == 2 and \
                    normals[i] @ normals[j] > 0.999:
                partner[i] = j
    assert len(tris) == 12 and (partner >= 0).all()
    return tris, partner


TRIS, PARTNER = boundary_triangles()


def ray_hits_triangle(origin, direction, a, b, c):
    """Moller-Trumbore; returns the ray parameter or None."""
    e1, e2 = b - a, c - a
    h = np.cross(direction, e2)
    det = e1 @ h
    if abs(det) < 1e-14:
        return None
    s = origin - a
    u = (s @ h) / det
    q = np.cross(s, e1)
    v = (direction @ q) / det
    if u < -1e-9 or v < -1e-9 or u + v > 1 + 1e-9:
        return None
    t = (e2 @ q) / det
    return t if t > 0 else None


def surface_triangles(nodes, p=None):
    """Triangles (K x 3 x 3) of the reduced surface, with p's tent if given."""
    if p is None:
        return nodes[TRIS]
    centroid = nodes.mean(axis=0)
    direction = p - centroid
    hit, best_t = None, np.inf
    for i, tri in enumerate(TRIS):
        t = ray_hits_triangle(centroid, direction, *nodes[tri])
        if t is not None and t < best_t:
            hit, best_t = i, t
    if hit is None:  # p at the centroid: no tent
        return nodes[TRIS]
    keep = [i for i in range(12) if i not in (hit, PARTNER[hit])]
    tris = [nodes[TRIS[i]] for i in keep]
    for i in (hit, PARTNER[hit]):
        a, b, c = nodes[TRIS[i]]
        # Replace (a, b, c) by the fan through p, but only the two edges on
        # the face boundary (the shared diagonal disappears).
        diag = set(TRIS[hit]) & set(TRIS[PARTNER[hit]])
        idx = TRIS[i]
        for k in range(3):
            u, v = idx[k], idx[(k + 1) % 3]
            if {u, v} != diag:
                tris.append(np.array([nodes[u], nodes[v], p]))
    return np.array(tris)


def _barycentric_grid(level=6):
    pts = []
    for i in range(level):
        for j in range(level - i):
            pts.append(((i + 1 / 3) / level, (j + 1 / 3) / level))
    return np.array(pts)


BARY = _barycentric_grid()


def sample_triangles(tris):
    """Deterministic quadrature points and weights (area / points)."""
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    areas = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    u, v = BARY[:, 0], BARY[:, 1]
    pts = (a[:, None] + u[None, :, None] * (b - a)[:, None] +
           v[None, :, None] * (c - a)[:, None])
    w = np.repeat(areas / len(BARY), len(BARY))
    return pts.reshape(-1, 3), w


def point_triangle_distance(points, tris):
    """Unsigned distance from each point (N x 3) to the nearest triangle."""
    best = np.full(len(points), np.inf)
    for a, b, c in tris:
        ab, ac, ap = b - a, c - a, points - a
        n = np.cross(ab, ac)
        nn = n @ n
        if nn < 1e-20:
            continue
        # Project onto the plane and test the barycentric coordinates.
        dist_plane = ap @ n / np.sqrt(nn)
        proj = points - np.outer(ap @ n / nn, n)
        v0, v1, v2 = ab, ac, proj - a
        d00, d01, d11 = v0 @ v0, v0 @ v1, v1 @ v1
        d20, d21 = v2 @ v0, v2 @ v1
        denom = d00 * d11 - d01 * d01
        bv = (d11 * d20 - d01 * d21) / denom
        bw = (d00 * d21 - d01 * d20) / denom
        inside = (bv >= 0) & (bw >= 0) & (bv + bw <= 1)
        d = np.where(inside, np.abs(dist_plane), np.inf)
        for e0, e1 in ((a, b), (b, c), (c, a)):
            e = e1 - e0
            t = np.clip((points - e0) @ e / (e @ e), 0, 1)
            d = np.minimum(d, np.linalg.norm(points - (e0 + np.outer(t, e)),
                                             axis=1))
        best = np.minimum(best, d)
    return best


def box_triangles(lo, hi):
    c = np.array([[x, y, z] for z in (lo[2], hi[2]) for y in (lo[1], hi[1])
                  for x in (lo[0], hi[0])])
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6),
             (0, 2, 6, 4), (1, 5, 7, 3)]
    tris = []
    for q in quads:
        tris += [c[[q[0], q[1], q[2]]], c[[q[0], q[2], q[3]]]]
    return np.array(tris)


def box_signed_distance(points, lo, hi):
    center, half = (lo + hi) / 2, (hi - lo) / 2
    q = np.abs(points - center) - half
    outside = np.linalg.norm(np.maximum(q, 0), axis=1)
    inside = np.minimum(q.max(axis=1), 0)
    return outside + inside


class Target:
    def __init__(self, node_targets):
        self.lo, self.hi = node_targets.min(axis=0), node_targets.max(axis=0)
        self.points, self.weights = sample_triangles(box_triangles(self.lo,
                                                                   self.hi))

    def shape_distance(self, tris):
        """Two-sided L2 surface distance [m^2] of a triangulated shape."""
        d_t = point_triangle_distance(self.points, tris)
        z, w = sample_triangles(tris)
        d_s = np.abs(box_signed_distance(z, self.lo, self.hi))
        return (np.average(d_t ** 2, weights=self.weights) +
                np.average(d_s ** 2, weights=w))

    def particle_distance(self, particles):
        """The same two terms from the MPM particles: target surface to the
        nearest particle, and the depth of particles outside the target."""
        d_t, _ = cKDTree(particles).query(self.points)
        depth = np.maximum(box_signed_distance(particles, self.lo, self.hi),
                           0)
        return (np.average(d_t ** 2, weights=self.weights) +
                np.mean(depth ** 2))


def load_obj(path):
    """Triangles (K x 3 x 3) of a Wavefront OBJ (polygons fanned)."""
    verts, tris = [], []
    with open(path) as f:
        for line in f:
            parts = line.split()
            if not parts:
                continue
            if parts[0] == "v":
                verts.append([float(x) for x in parts[1:4]])
            elif parts[0] == "f":
                idx = [int(tok.split("/")[0]) for tok in parts[1:]]
                idx = [i - 1 if i > 0 else len(verts) + i for i in idx]
                for k in range(2, len(idx)):
                    tris.append([verts[idx[0]], verts[idx[k - 1]],
                                 verts[idx[k]]])
    if not tris:
        raise ValueError(f"no triangles in {path}")
    return np.array(tris, float)


def winding_number(points, tris):
    """Generalized winding number of a closed oriented mesh at each point
    (1 inside, 0 outside; Van Oosterom-Strackee solid angles)."""
    w = np.zeros(len(points))
    for a, b, c in tris:
        ra, rb, rc = a - points, b - points, c - points
        la, lb, lc = (np.linalg.norm(r, axis=1) for r in (ra, rb, rc))
        num = np.einsum("ij,ij->i", ra, np.cross(rb, rc))
        den = (la * lb * lc + np.einsum("ij,ij->i", ra, rb) * lc +
               np.einsum("ij,ij->i", rb, rc) * la +
               np.einsum("ij,ij->i", rc, ra) * lb)
        w += 2 * np.arctan2(num, den)
    return w / (4 * np.pi)


class MeshTarget:
    """T-009: a closed triangle-mesh target (see target_meshes.py), with
    the same interface as Target.  Unsigned distances for the shape terms;
    the particle depth outside uses the winding number."""

    def __init__(self, tris):
        self.tris = tris
        self.lo = tris.reshape(-1, 3).min(axis=0)
        self.hi = tris.reshape(-1, 3).max(axis=0)
        self.points, self.weights = sample_triangles(tris)
        # Orient outward (positive volume) for the winding number.
        a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
        if np.einsum("ij,ij->i", a, np.cross(b, c)).sum() < 0:
            self.tris = tris[:, ::-1]

    def shape_distance(self, tris):
        d_t = point_triangle_distance(self.points, tris)
        z, w = sample_triangles(tris)
        d_s = point_triangle_distance(z, self.tris)
        return (np.average(d_t ** 2, weights=self.weights) +
                np.average(d_s ** 2, weights=w))

    def particle_distance(self, particles):
        d_t, _ = cKDTree(particles).query(self.points)
        outside = winding_number(particles, self.tris) < 0.5
        depth = np.zeros(len(particles))
        if outside.any():
            depth[outside] = point_triangle_distance(particles[outside],
                                                     self.tris)
        return (np.average(d_t ** 2, weights=self.weights) +
                np.mean(depth ** 2))


def read_states(log_path, stride):
    """(t, hex nodes 8x3, p or None, particles) at node-message times."""
    log = lcm.EventLog(log_path, "r")
    nodes, ps, particles = {}, {}, None
    out = []
    for event in log:
        if event.channel == "MPM_POINT_POSITIONS":
            particles = event.data
        elif event.channel == "ELASTOPLASTIC_REDUCED_MODEL":
            msg = lcmt_elastoplastic_network.decode(event.data)
            if msg.num_points == 9:
                ps[msg.utime] = np.array(msg.points[8])
        elif event.channel == "TETRAHEDRA":
            msg = lcmt_tetrahedra.decode(event.data)
            if msg.num_points == 8 and particles is not None:
                nodes[msg.utime] = (np.array(msg.points), particles)
    for k, utime in enumerate(sorted(nodes)):
        if k % stride:
            continue
        hex_nodes, data = nodes[utime]
        pts = np.array(lcmt_material_points.decode(data).points)
        out.append((utime * 1e-6, hex_nodes, ps.get(utime), pts))
    return out


def analyze(run_dir, stride, target_mesh=None):
    log_path = analyze_run.find_log(run_dir)
    node_targets, _ = analyze_run.load_goal(op.dirname(log_path))
    target = (MeshTarget(load_obj(target_mesh)) if target_mesh else
              Target(node_targets))
    rows = []
    for t, hex_nodes, p, pts in read_states(log_path, stride):
        node_err = np.linalg.norm(hex_nodes - node_targets, axis=1).mean()
        e8 = target.shape_distance(surface_triangles(hex_nodes))
        e9 = (np.nan if p is None else
              target.shape_distance(surface_triangles(hex_nodes, p)))
        true = target.particle_distance(pts)
        rows.append((t, node_err, e8, e9, true))
    return np.array(rows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("runs", nargs="+")
    parser.add_argument("--stride", type=int, default=4)
    parser.add_argument("--csv")
    parser.add_argument("--target-mesh",
                        help="OBJ target (T-009) instead of the node box")
    args = parser.parse_args()
    all_rows = []
    print(f"{'run':>7} {'n':>4} {'true_i':>6} {'true_f':>6} "
          f"{'r(node)':>7} {'r(S8)':>6} {'r(S9)':>6}   (shape errors: RMS mm)")
    for run in args.runs:
        rows = analyze(run, args.stride, args.target_mesh)
        if len(rows) < 3:
            continue
        name = op.basename(op.normpath(run))
        true = rows[:, 4]
        r = [np.corrcoef(rows[:, k], true)[0, 1] for k in (1, 2)]
        r9 = (np.corrcoef(rows[:, 3], true)[0, 1]
              if np.isfinite(rows[:, 3]).all() else np.nan)
        print(f"{name:>7} {len(rows):4d} {1e3 * np.sqrt(true[0]):6.2f} "
              f"{1e3 * np.sqrt(true[-1]):6.2f} {r[0]:7.2f} {r[1]:6.2f} "
              f"{r9:6.2f}")
        for row in rows:
            all_rows.append((name, *row))
    if args.csv:
        with open(args.csv, "w") as f:
            f.write("run,t,node_err_m,shape8_m2,shape9_m2,true_m2\n")
            for row in all_rows:
                f.write(",".join(str(x) for x in row) + "\n")


if __name__ == "__main__":
    main()
