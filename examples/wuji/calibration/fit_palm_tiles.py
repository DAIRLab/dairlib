"""Convex decomposition of the true wrist mesh's top surface for the LCS.
Drake's signed-distance queries treat a Mesh as its convex hull, which fills
the palm's cup; a union of small convex pieces keeps the cup. Each piece is
the convex hull of one TILE x TILE patch of the top surface (fit_palm.py's
1 mm grid, the patch's boundary nodes shared with its neighbors) and the same
points dropped to the floor. Pieces cover the palm within REACH of the
cube's resting center. Writes, in the world frame:
  <hand>_palm_tiles/tile_<k>.obj and <hand>_palm_tiles.txt (their paths).
  python3 examples/wuji/calibration/fit_palm_tiles.py right
"""
import os
import sys
import numpy as np
from scipy.spatial import ConvexHull
import fit_palm

TILE = .008
REACH = np.array([[-.045, .045], [-.055, .040]])  # x, y about the cube (m)
CUBE_XY = np.array([.001, .059])  # The yaw grasp's resting cube center.


def write_hull(path, points):
    hull = ConvexHull(points)
    center = points.mean(0)
    lines = ["v %.7f %.7f %.7f" % tuple(p) for p in points]
    for simplex in hull.simplices:
        a, b, c = points[simplex]
        # Outward winding.
        if np.dot(np.cross(b - a, c - a), a - center) < 0:
            simplex = simplex[[0, 2, 1]]
        lines.append("f %d %d %d" % tuple(simplex + 1))
    open(path, "w").write("\n".join(lines) + "\n")


if __name__ == "__main__":
    hand = sys.argv[1]
    V, F = fit_palm.wrist_mesh(hand)
    xs, ys, Z = fit_palm.top_surface(V, F)
    folder = f"examples/wuji/calibration/{hand}_palm_tiles"
    os.makedirs(folder, exist_ok=True)
    paths = []
    x0s = np.arange(CUBE_XY[0] + REACH[0, 0], CUBE_XY[0] + REACH[0, 1], TILE)
    y0s = np.arange(CUBE_XY[1] + REACH[1, 0], CUBE_XY[1] + REACH[1, 1], TILE)
    for x0 in x0s:
        for y0 in y0s:
            # Nodes in the tile including its far boundary (shared seams).
            m = ((xs[:, None] >= x0 - 1e-9) & (xs[:, None] <= x0 + TILE + 1e-9) &
                 (ys[None, :] >= y0 - 1e-9) & (ys[None, :] <= y0 + TILE + 1e-9) &
                 ~np.isnan(Z))
            if m.sum() < .5 * (TILE / fit_palm.CELL) ** 2:
                continue
            X, Y = np.meshgrid(xs, ys, indexing="ij")
            top = np.column_stack([X[m], Y[m], Z[m]])
            bottom = top.copy()
            bottom[:, 2] = fit_palm.FLOOR - .005
            path = f"{folder}/tile_{len(paths)}.obj"
            write_hull(path, np.vstack([top, bottom]))
            paths.append(path)
    open(f"examples/wuji/calibration/{hand}_palm_tiles.txt", "w").write(
        "\n".join(paths) + "\n")
    print(hand, "palm tiles", len(paths), "of", TILE * 1e3, "mm")
