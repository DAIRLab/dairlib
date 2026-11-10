#!/usr/bin/env python3
"""Exact convex collision pieces for the 3D-printer ramp.

new_ramp.urdf declares each rampN.obj collision convex, so Drake replaces it
with its convex hull. For each piece this script measures how much the hull
fills (volume and depth, from a dense inside/outside test with the
generalized winding number). Pieces within MAX_DEPTH of convex keep their
mesh. Any other piece is cut exactly along the planes of its own faces (binary
space partition) until every cell's part is convex. Cells whose union is
convex are merged, and the pieces are written as rampN_convex_K.obj in the
mesh's frame and units (mm). The piece's collision element in new_ramp.urdf
is replaced by one per convex piece; visuals are unchanged.

Run from the dairlib root:
  python3 examples/sampling_c3/urdf/three_d_printer/ramp/decompose_ramp.py
"""
import glob
import os
import re

import numpy as np
import trimesh
from scipy.spatial import ConvexHull, HalfspaceIntersection

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "new_ramp.urdf")
MAX_DEPTH = 0.5      # mm; deeper hull fill means the piece is not convex
LEAF_DEPTH = 0.05    # mm; a cell is convex when its hull fills less than this
SAMPLES = 60000
RNG = np.random.default_rng(0)


def winding(V, F, P, batch=1500):
    """Generalized winding number (about 1 inside, 0 outside)."""
    out = []
    for i in range(0, len(P), batch):
        Q = P[i:i + batch]
        A, B, C = (V[F[:, k]][None] - Q[:, None] for k in range(3))
        a, b, c = (np.linalg.norm(X, axis=2) for X in (A, B, C))
        det = np.einsum("pij,pij->pi", A, np.cross(B, C))
        den = (a * b * c + np.einsum("pij,pij->pi", A, B) * c +
               np.einsum("pij,pij->pi", B, C) * a +
               np.einsum("pij,pij->pi", C, A) * b)
        out.append(np.arctan2(det, den).sum(1) / (2 * np.pi))
    return np.concatenate(out)


def hull_planes(points):
    h = ConvexHull(points)
    return h.equations  # n.x + d <= 0 inside


def sample_in_hull(points, n):
    eq = hull_planes(points)
    lo, hi = points.min(0), points.max(0)
    P = lo + (hi - lo) * RNG.random((4 * n, 3))
    P = P[(P @ eq[:, :3].T + eq[:, 3] <= 0).all(1)]
    return P[:n], eq


def fill_depth(V, F, points):
    """Max depth (inside the hull) of hull points outside the solid, and the
    filled fraction of the hull."""
    P, eq = sample_in_hull(points, SAMPLES)
    outside = P[winding(V, F, P) < 0.5]
    if len(outside) == 0:
        return 0.0, 0.0
    depth = -(outside @ eq[:, :3].T + eq[:, 3]).max(1)
    return depth.max(), len(outside) / len(P)


def clip_polygon(poly, n, d):
    """Keep the part of a polygon with n.x + d <= 0."""
    out = []
    for i in range(len(poly)):
        p, q = poly[i], poly[(i + 1) % len(poly)]
        sp, sq = n @ p + d, n @ q + d
        if sp <= 0:
            out.append(p)
        if sp * sq < 0:
            out.append(p + (q - p) * sp / (sp - sq))
    return out


def cell_part(V, F, halfspaces, interior):
    """Vertices of (solid ∩ cell): the solid's surface clipped to the cell,
    plus the cell corners inside the solid."""
    corners = HalfspaceIntersection(halfspaces, interior).intersections
    pts = [corners[winding(V, F, corners) > 0.5]]
    for tri in V[F]:
        poly = list(tri)
        for h in halfspaces:
            poly = clip_polygon(poly, h[:3], h[3])
            if not poly:
                break
        if poly:
            pts.append(np.array(poly))
    pts = np.vstack(pts) if pts else np.zeros((0, 3))
    return np.unique(np.round(pts, 9), axis=0)


def candidate_planes(V, F):
    """Distinct planes of the solid's faces (area-weighted, slivers dropped)."""
    m = trimesh.Trimesh(V, F, process=False)
    keep = m.area_faces > 1e-3 * m.area_faces.max()
    planes = []
    for n, p in zip(m.face_normals[keep], m.triangles[keep][:, 0]):
        d = -n @ p
        if not any(abs(n @ q[:3]) > 1 - 1e-6 and abs(d - np.sign(n @ q[:3]) * q[3]) < 1e-3
                   for q in planes):
            planes.append(np.r_[n, d])
    return planes


def decompose(V, F):
    lo, hi = V.min(0) - 1.0, V.max(0) + 1.0
    box = [np.r_[-np.eye(3)[i], lo[i]] for i in range(3)] + \
          [np.r_[np.eye(3)[i], -hi[i]] for i in range(3)]
    planes = candidate_planes(V, F)
    leaves = []

    def recurse(halfspaces, depth_left):
        hs = np.array(halfspaces)
        # A strictly interior point of the cell (Chebyshev center).
        from scipy.optimize import linprog
        norm = np.linalg.norm(hs[:, :3], axis=1)
        res = linprog(np.r_[0, 0, 0, -1], A_ub=np.c_[hs[:, :3], norm],
                      b_ub=-hs[:, 3], bounds=[(None, None)] * 3 + [(0, None)])
        if not res.success or res.x[3] < 1e-6:
            return
        pts = cell_part(V, F, hs, res.x[:3])
        if len(pts) < 4 or np.linalg.matrix_rank(pts - pts.mean(0), 1e-9) < 3:
            return
        depth, _ = fill_depth(V, F, pts)
        if depth < LEAF_DEPTH or depth_left == 0:
            leaves.append(pts)
            return
        # Split along the face plane that best divides this cell's part.
        best, score = None, 0.0
        for q in planes:
            s = pts @ q[:3] + q[3]
            balance = min(s.max(), -s.min())
            if balance > score:
                best, score = q, balance
        if best is None or score < 1e-6:
            leaves.append(pts)
            return
        recurse(halfspaces + [best], depth_left - 1)
        recurse(halfspaces + [-best], depth_left - 1)

    recurse(box, 12)
    # Merge leaves whose union is convex (hull adds no volume).
    merged = True
    while merged:
        merged = False
        for i in range(len(leaves)):
            for j in range(i + 1, len(leaves)):
                union = np.vstack([leaves[i], leaves[j]])
                if fill_depth(V, F, union)[0] < LEAF_DEPTH:
                    leaves[i] = union
                    leaves.pop(j)
                    merged = True
                    break
            if merged:
                break
    return [ConvexHull(p).points[ConvexHull(p).vertices] for p in leaves]


def write_obj(path, points):
    h = trimesh.convex.convex_hull(points)
    with open(path, "w") as f:
        f.write("# Exact convex piece generated by decompose_ramp.py (mm)\n")
        for v in h.vertices:
            f.write(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}\n")
        for t in h.faces:
            f.write(f"f {t[0] + 1} {t[1] + 1} {t[2] + 1}\n")
    return h


COLLISION = """    <collision name="{name}">
      <origin xyz="0 0 0" rpy="1.5708 0 0"/>
      <geometry>
        <mesh filename="{mesh}" scale="0.001 0.001 0.001">
          <drake:declare_convex/>
        </mesh>
      </geometry>
      <drake:proximity_properties>
        <drake:point_contact_stiffness value="1e7"/>
      </drake:proximity_properties>
    </collision>
"""


def main():
    urdf = open(URDF).read()
    files = sorted(glob.glob(os.path.join(HERE, "ramp[0-9]*.obj")),
                   key=lambda s: int(re.findall(r"ramp(\d+)\.obj", s)[0]))
    for path in files:
        index = int(re.findall(r"ramp(\d+)\.obj", path)[0])
        mesh = trimesh.load(path, force="mesh")
        V, F = np.asarray(mesh.vertices), np.asarray(mesh.faces)
        depth, fraction = fill_depth(V, F, V)
        name = f"ramp_part_{index}"
        pattern = re.compile(r'    <collision name="%s(_convex_\d+)?">.*?</collision>\n' % name, re.S)
        old = pattern.findall(urdf)
        if depth <= MAX_DEPTH:
            print(f"ramp{index}: convex (hull fills {100 * fraction:.2f}%, "
                  f"at most {depth:.2f} mm deep); keeping its mesh")
            continue
        for stale in glob.glob(os.path.join(HERE, f"ramp{index}_convex_*.obj")):
            os.remove(stale)
        pieces = decompose(V, F)
        blocks = ""
        for k, pts in enumerate(pieces):
            obj = f"ramp{index}_convex_{k}.obj"
            write_obj(os.path.join(HERE, obj), pts)
            blocks += COLLISION.format(name=f"{name}_convex_{k}", mesh=obj)
        # Validate: pieces stay inside the solid and cover it.
        worst = max(fill_depth(V, F, p)[0] for p in pieces)
        lo, hi = V.min(0), V.max(0)
        P = lo + (hi - lo) * RNG.random((80000, 3))
        P = P[winding(V, F, P) > 0.5]
        covered = np.zeros(len(P), bool)
        for p in pieces:
            eq = hull_planes(p)
            covered |= (P @ eq[:, :3].T + eq[:, 3] <= 1e-6).all(1)
        print(f"ramp{index}: hull filled {100 * fraction:.2f}% up to "
              f"{depth:.2f} mm deep -> {len(pieces)} exact convex pieces "
              f"(deepest overfill {worst:.3f} mm, covers "
              f"{100 * covered.mean():.3f}% of the solid)")
        # Replace this piece's collision element(s) in place.
        first = pattern.search(urdf)
        urdf = pattern.sub("", urdf)
        urdf = urdf[:first.start()] + blocks + urdf[first.start():]
    open(URDF, "w").write(urdf)


if __name__ == "__main__":
    main()
