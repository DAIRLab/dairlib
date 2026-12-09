#!/usr/bin/env python3
"""Colored visual meshes for the Wuji hand (the real hand's color scheme).

Writes urdf/wuji/meshes/<side>/visual/*.obj with a shared wuji_visual.mtl and
points the URDFs' <visual> meshes at them (collision meshes are unchanged):

  - mount (forearm): matte black,
  - wrist (palm): brushed steel, with black finger-base housings and a black
    badge on the back of the hand,
  - proximal (finger base, MCP flex): black, steel joint caps, orange flex,
  - proximal_abd and middle (phalanges): steel bodies between black joints,
    an orange flex label on the back,
  - distal (fingertip): glossy black.

Meshcat shows an OBJ's own materials (the URDF rgba is then ignored); the URDF
<material> colors are set to each link's main color for other renderers.

Usage: python3 examples/wuji/helpers/make_visual_meshes.py
"""
from pathlib import Path
import re

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1] / "urdf/wuji"
MTL = "wuji_visual.mtl"
MATERIALS = {
    # name: (diffuse, specular, shininess)
    "black": ((0.2, 0.2, 0.21), (0.3, 0.3, 0.3), 70),
    "matte_black": ((0.17, 0.17, 0.17), (0.08, 0.08, 0.08), 10),
    "steel": ((0.4, 0.41, 0.42), (0.4, 0.4, 0.4), 50),
    "palm_steel": ((0.44, 0.45, 0.46), (0.38, 0.38, 0.38), 40),
    "orange": ((0.93, 0.42, 0.05), (0.25, 0.2, 0.1), 30),
}
URDF_COLOR = {"black": "0.2 0.2 0.21 1", "matte_black": "0.17 0.17 0.17 1",
              "steel": "0.4 0.41 0.42 1", "palm_steel": "0.44 0.45 0.46 1"}
JOINT = 0.0065   # half length of a black joint housing along the link [m]
FLEX_WIDTH = 0.0025  # half width of an orange flex label [m]


def cut(mesh, origin, normal):
    """Splits `mesh` along a plane: (the part on the normal side, the rest)."""
    normal = np.asarray(normal, float)
    parts = []
    for n in (normal, -normal):
        part = trimesh.intersections.slice_mesh_plane(mesh, n, origin, cap=False)
        parts.append(part if part is not None and len(part.faces) else None)
    return parts


def cut_all(mesh, planes):
    pieces = [mesh]
    for origin, normal in planes:
        pieces = [p for piece in pieces for p in cut(piece, origin, normal) if p is not None]
    return trimesh.util.concatenate(pieces)


def joints(urdf):
    """Child joint origins (in the parent link's frame) and each link's joint."""
    children, axis = {}, {}
    for m in re.finditer(r'<joint\s+name="[^"]+"\s+type="(\w+)">(.*?)</joint>', urdf, re.S):
        body = m.group(2)
        parent = re.search(r'<parent\s+link="([^"]+)"', body).group(1)
        child = re.search(r'<child\s+link="([^"]+)"', body).group(1)
        xyz = np.array(re.search(r'<origin xyz="([^"]+)"', body).group(1).split(), float)
        if not child.endswith("_tip") and not child.endswith("_frame"):
            children.setdefault(parent, []).append(xyz)
        a = re.search(r'<axis xyz="([^"]+)"', body)
        if a: axis[child] = np.array(a.group(1).split(), float)
    return children, axis


def color(link, mesh, children, palmar):
    """Material name per face of `link`'s mesh (after the cuts it needs)."""
    dorsal = -palmar
    kind = link.split("_", 1)[1]
    if kind == "mount":
        return mesh, np.full(len(mesh.faces), "matte_black")
    if kind == "wrist":
        # Badge on the back of the hand, near the wrist (the real hand's logo).
        center_x = np.mean(mesh.bounds[:, 0])
        badge_z = (-0.024, -0.014)
        mesh = cut_all(mesh, [((center_x - .011, 0, 0), (1, 0, 0)),
                              ((center_x + .011, 0, 0), (1, 0, 0)),
                              ((0, 0, badge_z[0]), (0, 0, 1)),
                              ((0, 0, badge_z[1]), (0, 0, 1))])
        c, n = mesh.triangles_center, mesh.face_normals
        names = np.full(len(c), "palm_steel", dtype=object)
        for joint in children[link]:
            names[np.linalg.norm(c - joint, axis=1) < 0.0085] = "black"
        badge = ((np.abs(c[:, 0] - center_x) < .011) & (c[:, 2] > badge_z[0]) &
                 (c[:, 2] < badge_z[1]) & (n @ dorsal > .6))
        names[badge] = "black"
        return mesh, names
    if kind.endswith("distal"):
        return mesh, np.full(len(mesh.faces), "black")
    child_z = children[link][0][2]
    if kind.endswith("proximal"):
        # Finger base: black, steel caps on the flex joint, orange flex label.
        z = (child_z + .002, child_z * .35)
        mesh = cut_all(mesh, [((-FLEX_WIDTH, 0, 0), (1, 0, 0)), ((FLEX_WIDTH, 0, 0), (1, 0, 0)),
                              ((0, 0, z[0]), (0, 0, 1)), ((0, 0, z[1]), (0, 0, 1))])
        c, n = mesh.triangles_center, mesh.face_normals
        names = np.full(len(c), "black", dtype=object)
        names[(c[:, 2] > -.004) & (np.abs(n[:, 0]) > .9)] = "steel"
        flex = ((np.abs(c[:, 0]) < FLEX_WIDTH) & (c[:, 2] > z[0]) & (c[:, 2] < z[1]) &
                (n @ dorsal > .5))
        names[flex] = "orange"
        return mesh, names
    # Phalanx: black joints at both ends, steel body, orange flex label on the
    # back of its distal half.
    top, bottom = -JOINT, child_z + JOINT
    flex_z = (bottom + .0015, (top + bottom) / 2)
    mesh = cut_all(mesh, [((0, 0, top), (0, 0, 1)), ((0, 0, bottom), (0, 0, 1)),
                          ((0, 0, flex_z[0]), (0, 0, 1)), ((0, 0, flex_z[1]), (0, 0, 1)),
                          ((-FLEX_WIDTH, 0, 0), (1, 0, 0)), ((FLEX_WIDTH, 0, 0), (1, 0, 0))])
    c, n = mesh.triangles_center, mesh.face_normals
    names = np.where((c[:, 2] < top) & (c[:, 2] > bottom), "steel", "black").astype(object)
    flex = ((np.abs(c[:, 0]) < FLEX_WIDTH) & (c[:, 2] > flex_z[0]) & (c[:, 2] < flex_z[1]) &
            (n @ dorsal > .5))
    names[flex] = "orange"
    return mesh, names


def write_obj(path, mesh, names):
    lines = [f"mtllib {MTL}"]
    lines += [f"v {x:.7g} {y:.7g} {z:.7g}" for x, y, z in mesh.vertices]
    for name in MATERIALS:
        faces = mesh.faces[names == name]
        if len(faces) == 0: continue
        lines.append(f"usemtl {name}")
        lines += [f"f {a + 1} {b + 1} {c + 1}" for a, b, c in faces]
    path.write_text("\n".join(lines) + "\n")
    counts = {}
    for name in names: counts[name] = counts.get(name, 0) + 1
    return max(counts, key=counts.get)


def main():
    mtl = []
    for name, (kd, ks, ns) in MATERIALS.items():
        mtl += [f"newmtl {name}", "Ka 0 0 0", "Kd %g %g %g" % kd, "Ks %g %g %g" % ks,
                f"Ns {ns}", "d 1", "illum 2", ""]
    for side in ("right", "left"):
        urdf_path = ROOT / "urdf" / f"{side}.urdf"
        urdf = urdf_path.read_text()
        children, axis = joints(urdf)
        # Fingers flex toward the palm: a positive flexion turns the link's -z
        # (toward the fingertip) toward the palm.
        index = [k for k in axis if k.endswith("index_finger_middle")][0]
        palmar = np.cross(axis[index], (0, 0, -1))
        out = ROOT / "meshes" / side / "visual"
        out.mkdir(exist_ok=True)
        (out / MTL).write_text("\n".join(mtl))

        def visual(match):
            block, link = match.group(0), match.group(1)
            source = re.search(r'<visual>.*?<mesh filename="\.\./meshes/[^/]+/(?:visual/)?([^"]+)"',
                               block, re.S)
            if source is None: return block
            mesh = trimesh.load(ROOT / "meshes" / side / source.group(1), force="mesh")
            mesh, names = color(link, mesh, children, palmar)
            main = write_obj(out / source.group(1), mesh, names)
            vis = re.search(r"<visual>.*?</visual>", block, re.S)
            text = re.sub(r'<mesh filename="\.\./meshes/[^/]+/(?:visual/)?',
                          f'<mesh filename="../meshes/{side}/visual/', vis.group(0))
            text = re.sub(r'<material name="[^"]+">\s*<color rgba="[^"]+" />',
                          f'<material name="{main}">\n        <color rgba="{URDF_COLOR[main]}" />',
                          text)
            print(f"{side} {link}: {len(mesh.faces)} faces, mostly {main}")
            return block[:vis.start()] + text + block[vis.end():]

        urdf = re.sub(r'<link\s+name="([^"]+)">.*?</link>', visual, urdf, flags=re.S)
        urdf_path.write_text(urdf)


if __name__ == "__main__":
    main()
