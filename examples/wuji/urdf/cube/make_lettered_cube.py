#!/usr/bin/env python3
"""Writes cube_letters.{obj,mtl}, cube_letters_texture.png: the 4 cm cube with
the colors of cube_v2 and a big letter on each face, so its orientation reads
at a glance in figures (wuji_visualizer --object_vis_model=.../cube_letters.sdf).

    +X: A  -X: E  +Y: C  -Y: D  +Z: B  -Z: F   (cube body frame)

B (pink) is on +Z, the face up at the start (the sim's cube starts unturned).

The side faces' letters are upright along the cube's +z; the top and bottom
faces' along its +y. Run from anywhere: python3 make_lettered_cube.py
"""

from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
HALF = 0.02  # m, half the cube edge (the collision box is 0.04 m)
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
    vertices, uvs, faces = [], [], []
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
        # Corners seen from outside: bottom-left, bottom-right, top-right,
        # top-left (counterclockwise), right = up x normal.
        n, u = np.array(n, float), np.array(u, float)
        r = np.cross(u, n)
        c = HALF * n
        base = len(vertices)
        for sr, su in [(-1, -1), (1, -1), (1, 1), (-1, 1)]:
            vertices.append(c + HALF * (sr * r + su * u))
        # Texture v runs up from the image bottom; inset half a pixel.
        e = 0.5 / CELL
        u0, u1 = (i % 3 + e) / 3, (i % 3 + 1 - e) / 3
        v1, v0 = 1 - (i // 3 + e) / 2, 1 - (i // 3 + 1 - e) / 2
        uvs += [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]
        faces.append((base, n))
    atlas.save(HERE / "cube_letters_texture.png", optimize=True)
    (HERE / "cube_letters.mtl").write_text(
        "# Written by make_lettered_cube.py\n"
        "newmtl lettered\nKa 1 1 1\nKd 1 1 1\nKs 0.2 0.2 0.2\nNs 50\nd 1\nillum 2\n"
        "map_Kd cube_letters_texture.png\n")
    lines = ["# Written by make_lettered_cube.py: 4 cm cube, a letter per face",
             "mtllib cube_letters.mtl", "o cube_letters"]
    lines += [f"v {x:.6f} {y:.6f} {z:.6f}" for x, y, z in vertices]
    lines += [f"vt {a:.6f} {b:.6f}" for a, b in uvs]
    lines += [f"vn {x:.0f} {y:.0f} {z:.0f}" for _, (x, y, z) in faces]
    lines += ["usemtl lettered", "s off"]
    for k, (base, _) in enumerate(faces):
        lines.append("f " + " ".join(f"{base + j + 1}/{base + j + 1}/{k + 1}" for j in range(4)))
    (HERE / "cube_letters.obj").write_text("\n".join(lines) + "\n")
    print("wrote", HERE / "cube_letters.obj")


if __name__ == "__main__":
    main()
