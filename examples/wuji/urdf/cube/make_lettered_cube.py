#!/usr/bin/env python3
"""Writes cube_letters.{obj,mtl}, cube_letters_texture.png: the 4 cm cube with
the colors of cube_v2, the fillets of cube.sdf (make_filleted_cube.py) and a
big letter on each face, so its orientation reads
at a glance in figures (wuji_visualizer --object_vis_model=.../cube_letters.sdf).

    +X: A  -X: E  +Y: C  -Y: D  +Z: B  -Z: F   (cube body frame)

B (pink) is on +Z, the face up at the start (the sim's cube starts unturned).

The side faces' letters are upright along the cube's +z; the top and bottom
faces' along its +y. Run from anywhere: python3 make_lettered_cube.py
"""

from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from make_filleted_cube import (FILLET_COLOR, FILLET_RADIUS, HALF, filleted_cube,
                                vertex_normals)

HERE = Path(__file__).resolve().parent
# Coarser than the collision hull (at most 0.38 mm inside the true fillet):
# this file is also the cube OBJ pasted into the LLM prompt (~8 KB).
ARC_STEPS = 2
CELL = 512  # texture pixels per face
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"

# (letter, outward normal, up, cube_v2 atlas cell (column, row) of its color)
FACES = [
    ("A", (1, 0, 0), (0, 0, 1), (1, 1)),
    ("B", (0, 0, 1), (0, 1, 0), (1, 3)),
    ("C", (0, 1, 0), (0, 0, 1), (2, 1)),
    ("D", (0, -1, 0), (0, 0, 1), (0, 1)),
    ("E", (-1, 0, 0), (0, 0, 1), (1, 0)),
    ("F", (0, 0, -1), (0, 1, 0), (1, 2)),
]


def main():
    source = Image.open(HERE / "cube_v2_texture.png").convert("RGB")
    cell = source.width // 3
    atlas = Image.new("RGB", (3 * CELL, 2 * CELL))
    draw = ImageDraw.Draw(atlas)
    font = ImageFont.truetype(FONT, int(CELL * 0.78))
    face_frames = []
    for i, (letter, n, u, (column, row)) in enumerate(FACES):
        color = source.getpixel((column * cell + cell // 2, row * cell + cell // 2))
        luminance = (0.2126 * color[0] + 0.7152 * color[1] + 0.0722 * color[2]) / 255
        ink = (255, 255, 255) if luminance < 0.55 else (20, 20, 20)
        x0, y0 = (i % 3) * CELL, (i // 3) * CELL
        draw.rectangle([x0, y0, x0 + CELL - 1, y0 + CELL - 1], fill=color)
        # A thin dark border marks the cube's edges.
        draw.rectangle([x0, y0, x0 + CELL - 1, y0 + CELL - 1], outline=(30, 30, 30),
                       width=CELL // 64)
        # Centered on the glyph's ink, not the font's line box.
        stroke = CELL // 100
        left, top, right, bottom = draw.textbbox((0, 0), letter, font=font,
                                                 anchor="lt", stroke_width=stroke)
        draw.text((x0 + (CELL - left - right) / 2, y0 + (CELL - top - bottom) / 2),
                  letter, font=font, fill=ink, anchor="lt", stroke_width=stroke,
                  stroke_fill=(20, 20, 20) if ink[0] > 128 else (255, 255, 255))
        face_frames.append((np.array(n, float), np.array(u, float)))
    atlas.save(HERE / "cube_letters_texture.png", optimize=True)
    (HERE / "cube_letters.mtl").write_text(
        "# Written by make_lettered_cube.py\n"
        "newmtl lettered\nKa 1 1 1\nKd 1 1 1\nKs 0.2 0.2 0.2\nNs 50\nd 1\nillum 2\n"
        "map_Kd cube_letters_texture.png\n"
        "newmtl fillet\nKa 1 1 1\nKd {:.4f} {:.4f} {:.4f}\nKs 0.2 0.2 0.2\nNs 50\nd 1\n"
        "illum 2\n".format(*FILLET_COLOR))
    # The filleted cube (make_filleted_cube.py). Each flat face is textured by
    # projecting it onto its atlas cell, the cell spanning the full sharp face
    # (so the face shows the cell's central part); fillets are plain dark.
    mesh = filleted_cube(ARC_STEPS)
    lines = [f"# Written by make_lettered_cube.py: {2 * HALF} m cube with "
             f"{FILLET_RADIUS} m fillets, a letter per face",
             "mtllib cube_letters.mtl", "o cube_letters"]
    lines += [f"v {x:.6f} {y:.6f} {z:.6f}" for x, y, z in mesh.vertices]
    lines += [f"vn {x:.4f} {y:.4f} {z:.4f}" for x, y, z in vertex_normals(mesh)]
    textured, fillet, uvs = [], [], []
    for tri, normal in zip(mesh.faces, mesh.face_normals):
        k = next((i for i, (n, _) in enumerate(face_frames) if normal @ n > 1 - 1e-6), -1)
        if k < 0:
            fillet.append(tri)
            continue
        n, u = face_frames[k]
        r = np.cross(u, n)
        corners = []
        for vi in tri:
            p = mesh.vertices[vi]
            a, b = (p @ r / HALF + 1) / 2, (p @ u / HALF + 1) / 2  # in [0, 1]
            uvs.append(((k % 3 + a) / 3, 1 - (k // 3 + 1 - b) / 2))
            corners.append(f"{vi + 1}/{len(uvs)}/{vi + 1}")
        textured.append(" ".join(corners))
    lines += [f"vt {a:.4f} {b:.4f}" for a, b in uvs]
    lines += ["usemtl lettered", "s off"] + [f"f {t}" for t in textured]
    lines += ["usemtl fillet"] + ["f " + " ".join(f"{i + 1}//{i + 1}" for i in t) for t in fillet]
    (HERE / "cube_letters.obj").write_text("\n".join(lines) + "\n")
    print("wrote", HERE / "cube_letters.obj")


if __name__ == "__main__":
    main()
