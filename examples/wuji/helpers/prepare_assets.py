#!/usr/bin/env python3
"""Convert hand2_1 meshes from a local wuji-description checkout for Drake.

Usage: python3 examples/wuji/helpers/prepare_assets.py /path/to/wuji-description
Upstream source and licenses are recorded in urdf/README.md.
"""
import argparse
from pathlib import Path
import shutil
import trimesh


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source",type=Path)
    args = parser.parse_args()
    source = args.source/"hand2/hand2_1/body"
    target = Path(__file__).resolve().parents[1]/"urdf/wuji"
    for side in ("left","right"):
        meshes = target/"meshes"/side
        meshes.mkdir(parents=True,exist_ok=True)
        for mesh in (source/"meshes"/side).glob("*.STL"):
            trimesh.load(str(mesh),force="mesh").export(str(meshes/(mesh.stem+".obj")))
        urdf = (source/"urdf"/f"{side}.urdf").read_text().replace(".STL",".obj")
        (target/"urdf").mkdir(parents=True,exist_ok=True)
        (target/"urdf"/f"{side}.urdf").write_text(urdf)
    shutil.copyfile(args.source/"LICENSE",target/"LICENSE")


if __name__ == "__main__":
    main()
