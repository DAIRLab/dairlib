#!/usr/bin/env python3
"""Decimated copies of the Wuji hand's visual meshes for the C3 inspector.

The C3 inspector (wuji_visualizer --c3_inspection_channel) draws the hand at
every knot of every layer; the full visual meshes are ~225k triangles a hand.
For each urdf/wuji/meshes/<side>/{visual,cover}/<name>.obj this writes
<name>_inspector.obj next to it: plain geometry (no materials) with about
--fraction of the triangles (at least --min_faces). wuji_visualizer uses it
when it exists, else the mesh's convex hull.

Usage: python3 examples/wuji/helpers/make_inspector_meshes.py
"""
import argparse
from pathlib import Path

import fast_simplification
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1] / "urdf/wuji/meshes"


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--fraction", type=float, default=.08)
    parser.add_argument("--min_faces", type=int, default=300)
    args = parser.parse_args()
    total_in = total_out = 0
    for side in ("right", "left"):
        for folder in ("visual", "cover"):
            for path in sorted((ROOT / side / folder).glob("*.obj")):
                if path.stem.endswith("_inspector"):
                    continue
                mesh = trimesh.load(path, force="mesh", process=True)
                faces = len(mesh.faces)
                target = max(args.min_faces, int(args.fraction * faces))
                if faces > target:
                    vertices, triangles = fast_simplification.simplify(
                        np.asarray(mesh.vertices, np.float32), np.asarray(mesh.faces),
                        target_reduction=1 - target / faces)
                    mesh = trimesh.Trimesh(vertices, triangles, process=True)
                out = path.with_name(path.stem + "_inspector.obj")
                out.write_text(trimesh.exchange.obj.export_obj(
                    mesh, include_normals=False, include_texture=False, include_color=False))
                total_in += faces
                total_out += len(mesh.faces)
    print(f"{total_in} -> {total_out} triangles")


if __name__ == "__main__":
    main()
