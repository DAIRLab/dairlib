"""LCS palm models from the true (non-convex) wrist collision mesh.

The wrist mesh is a shallow cup. Writes, in the world frame:
  <hand>_palm_surface.obj: watertight solid under the mesh's top surface,
      sampled on a CELL grid (the CAD has needle triangles that Drake's
      mesh signed-distance query rejects).
  <hand>_palm_boxes.json: one box per TILE x TILE patch of that surface,
      top face on a plane resting on the patch's upper points.

  python3 examples/wuji/calibration/fit_palm.py right
"""
import json
import re
import sys

import numpy as np
from pydrake.math import RigidTransform, RollPitchYaw, RotationMatrix
from scipy.ndimage import median_filter

URDF_DIR = "examples/wuji/urdf/wuji"
CELL = .001
TILE = .012
THICKNESS = .015
FLOOR = .005  # Bottom of the solid (world z).


def wrist_mesh(hand):
    side = hand[0]
    kin = json.load(open(f"examples/wuji/calibration/{hand}_kinematics.json"))
    urdf = open(f"{URDF_DIR}/urdf/{hand}.urdf").read()
    joint = re.search(r'name="%s_wrist_fixed"[\s\S]*?<origin xyz="([^"]+)" '
                      r'rpy="([^"]+)"' % side, urdf)
    X = RigidTransform(RollPitchYaw(kin["mount_rpy"]), [0, 0, 0]).multiply(
        RigidTransform(RollPitchYaw([float(v) for v in joint.group(2).split()]),
                       [float(v) for v in joint.group(1).split()]))
    V, F = [], []
    for line in open(f"{URDF_DIR}/meshes/{hand}/{side}_wrist.obj"):
        if line.startswith("v "):
            V.append([float(x) for x in line.split()[1:4]])
        elif line.startswith("f "):
            F.append([int(t.split("/")[0]) - 1 for t in line.split()[1:4]])
    V = (X.rotation().matrix() @ np.array(V).T).T + X.translation()
    return V, np.array(F)


def top_surface(V, F):
    """Highest mesh point over each grid node (NaN where no triangle)."""
    A, B, C = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    lo, hi = V[:, :2].min(0), V[:, :2].max(0)
    xs = np.arange(lo[0], hi[0] + CELL, CELL)
    ys = np.arange(lo[1], hi[1] + CELL, CELL)
    Z = np.full((len(xs), len(ys)), np.nan)
    e0, e1 = B[:, :2] - A[:, :2], C[:, :2] - A[:, :2]
    det = e0[:, 0] * e1[:, 1] - e1[:, 0] * e0[:, 1]
    ok = np.abs(det) > 1e-14
    A, B, C, e0, e1, det = A[ok], B[ok], C[ok], e0[ok], e1[ok], det[ok]
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            d = np.array([x, y]) - A[:, :2]
            u = (d[:, 0] * e1[:, 1] - e1[:, 0] * d[:, 1]) / det
            w = (e0[:, 0] * d[:, 1] - d[:, 0] * e0[:, 1]) / det
            hit = (u >= 0) & (w >= 0) & (u + w <= 1)
            if hit.any():
                Z[i, j] = (A[hit, 2] + u[hit] * (B[hit, 2] - A[hit, 2]) +
                           w[hit] * (C[hit, 2] - A[hit, 2])).max()
    # Ray misses between CAD triangles leave pinholes: fill them with the
    # neighborhood median, then median filter isolated spikes.
    filled = np.where(np.isnan(Z), -1., Z)
    med = median_filter(filled, size=5)
    Z = np.where(np.isnan(Z) & (med > 0), med, Z)
    valid = ~np.isnan(Z)
    Z = np.where(valid, median_filter(np.where(valid, Z, 0.), size=3), np.nan)
    return xs, ys, Z


def write_solid(path, xs, ys, Z):
    """Closed heightfield solid: top grid over valid nodes, floor at FLOOR.
    Invalid nodes are dropped to the floor, so the solid has no holes."""
    H = np.where(np.isnan(Z), FLOOR, Z)
    nx, ny = H.shape
    top = lambda i, j: i * ny + j
    bottom = lambda i, j: nx * ny + i * ny + j
    lines = [f"v {x} {y} {H[i, j]}" for i, x in enumerate(xs)
             for j, y in enumerate(ys)]
    lines += [f"v {x} {y} {FLOOR - .005}" for x in xs for y in ys]
    faces = []
    for i in range(nx - 1):
        for j in range(ny - 1):
            a, b, c, d = top(i, j), top(i + 1, j), top(i + 1, j + 1), top(i, j + 1)
            faces += [(a, b, c), (a, c, d)]
            a, b, c, d = (bottom(i, j), bottom(i + 1, j), bottom(i + 1, j + 1),
                          bottom(i, j + 1))
            faces += [(a, c, b), (a, d, c)]
    ring = ([(i, 0) for i in range(nx - 1)] +
            [(nx - 1, j) for j in range(ny - 1)] +
            [(i, ny - 1) for i in range(nx - 1, 0, -1)] +
            [(0, j) for j in range(ny - 1, 0, -1)])
    for k in range(len(ring)):
        (i0, j0), (i1, j1) = ring[k], ring[(k + 1) % len(ring)]
        faces += [(top(i0, j0), bottom(i0, j0), bottom(i1, j1)),
                  (top(i0, j0), bottom(i1, j1), top(i1, j1))]
    lines += ["f %d %d %d" % (a + 1, b + 1, c + 1) for a, b, c in faces]
    open(path, "w").write("\n".join(lines) + "\n")


def fit_tiles(xs, ys, Z):
    boxes = []
    for x0 in np.arange(xs[0], xs[-1], TILE):
        for y0 in np.arange(ys[0], ys[-1], TILE):
            m = ((xs[:, None] >= x0) & (xs[:, None] < x0 + TILE) &
                 (ys[None, :] >= y0) & (ys[None, :] < y0 + TILE) &
                 ~np.isnan(Z))
            if m.sum() < .5 * (TILE / CELL) ** 2:
                continue
            X, Y = np.meshgrid(xs, ys, indexing="ij")
            P = np.column_stack([X[m], Y[m], Z[m]])
            # z = a x + b y + c on the patch's upper points: least squares,
            # dropping points > 1.5 mm below the plane (slots and holes in the
            # CAD that a resting cube bridges), then lifted onto the highest
            # kept point so no kept point is above the box.
            keep = np.ones(len(P), bool)
            for _ in range(5):
                a, b, c = np.linalg.lstsq(
                    np.column_stack([P[keep, 0], P[keep, 1],
                                     np.ones(keep.sum())]), P[keep, 2],
                    rcond=None)[0]
                below = P[:, 2] - (a * P[:, 0] + b * P[:, 1] + c) < -.0015
                if (~below).sum() < 3 or (keep == ~below).all():
                    break
                keep = ~below
            residual = P[keep, 2] - (a * P[keep, 0] + b * P[keep, 1] + c)
            c += residual.max()
            n = np.array([-a, -b, 1.]) / np.linalg.norm([-a, -b, 1.])
            xa = np.array([1., 0, a]) / np.linalg.norm([1., 0, a])
            R = np.column_stack([xa, np.cross(n, xa), n])
            center_xy = np.array([x0 + TILE / 2, y0 + TILE / 2])
            top = np.array([*center_xy, a * center_xy[0] + b * center_xy[1] + c])
            # Plane extent covering the tile's xy footprint.
            size_x = TILE * np.sqrt(1 + a * a)
            size_y = TILE * np.sqrt(1 + b * b)
            boxes.append(dict(
                center=(top - n * THICKNESS / 2).tolist(),
                size=[size_x, size_y, THICKNESS],
                rpy=RollPitchYaw(RotationMatrix(R)).vector().tolist(),
                residual_mm=float(1e3 * (residual.max() - residual.min()))))
    return boxes


if __name__ == "__main__":
    hand = sys.argv[1]
    V, F = wrist_mesh(hand)
    xs, ys, Z = top_surface(V, F)
    write_solid(f"examples/wuji/calibration/{hand}_palm_surface.obj", xs, ys, Z)
    boxes = fit_tiles(xs, ys, Z)
    json.dump(dict(boxes=boxes, description=(
        "Tiles (%g mm) of the true wrist mesh top surface; each box's top "
        "face is the tile's least-squares plane (fit_palm.py)" % (TILE * 1e3))),
        open(f"examples/wuji/calibration/{hand}_palm_boxes.json", "w"),
        indent=2)
    print(hand, "surface grid", Z.shape, "boxes", len(boxes),
          "max residual %.1f mm" % max(b["residual_mm"] for b in boxes))
