#!/usr/bin/env python3
"""Coarse convex hulls of the Wuji objects for wuji_sim's hydroelastic contact.

wuji_sim's object is hydroelastic: compliant against the bare hand's rigid
palm, rigid against the glove's compliant pieces (--glove_covers). Either way
its hull's triangles (or tetrahedra, one per face) are intersected against
the hand every step, so fewer faces keep the simulator in real time. Each
coarse hull keeps a subset of the hull's vertices,
added greedily until every original vertex is within --tolerance of it (so it
is inscribed: never larger than the object). The simulator swaps it in
(--coarse_object) for <mesh>_sim.obj next to the object's <mesh>.obj; the
visuals and every controller keep the original.

  python3 examples/wuji/helpers/make_sim_object_meshes.py [--tolerance 1e-3]
"""
import argparse
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import ConvexHull

URDF = Path(__file__).resolve().parents[1] / "urdf"
MESHES = ("cube/cube_filleted_convex.obj", "rod/rod_filleted_convex.obj")


def coarse_hull(points, tolerance):
    hull = ConvexHull(points)
    vertices = points[hull.vertices]
    chosen = sorted({int(i) for axis in range(3)
                     for i in (vertices[:, axis].argmin(), vertices[:, axis].argmax())})
    while True:
        coarse = ConvexHull(vertices[chosen])
        # Distance outside the coarse hull (its facet planes: n.x + d <= 0).
        outside = (coarse.equations[:, :3] @ vertices.T + coarse.equations[:, 3:]).max(0)
        worst = int(outside.argmax())
        if outside[worst] <= tolerance:
            return trimesh.Trimesh(vertices[chosen], coarse.simplices).convex_hull, outside[worst]
        chosen.append(worst)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--tolerance", type=float, default=1e-3,
                        help="Largest distance (m) of a hull vertex outside the coarse hull")
    args = parser.parse_args()
    for name in MESHES:
        source = URDF / name
        mesh = trimesh.load(source, force="mesh")
        coarse, error = coarse_hull(np.asarray(mesh.vertices), args.tolerance)
        target = source.with_name(source.stem + "_sim.obj")
        coarse.export(target)
        print(f"{name}: {len(mesh.faces)} -> {len(coarse.faces)} faces "
              f"(max {1e3 * error:.2f} mm inside) -> {target.name}")


if __name__ == "__main__":
    main()
