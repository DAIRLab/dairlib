#!/usr/bin/env python3
"""T-009: target shapes as closed triangle meshes (Wavefront OBJ, meters).

The controller reads one through elastoplastic_sc3_options.target_mesh_file;
shape_distance.py --target-mesh scores runs against it.  The dough is
plastic and nearly incompressible (its particle hull keeps ~195-200 cm^3
over a run), so each target is sized to a given volume: the block's height
is solved so that block minus dent has `--volume` cm^3.

Shapes (all on the table, centered at --center-xy):
  box       rectangular block (the 8-node model can represent it)
  pyramid   block with an inverted pyramid pushed into the top face, apex
            --depth below it: exactly the 9th node's tent, so reachable
  dimple    block with a spherical-cap dimple of the EE sphere (radius
            --radius) pressed --depth into the top face at --dent-xy
  carve     block carved by the EE sphere, its lowest point `--depth` below
            the top, swept along --path "x,y;x,y;..." (offsets from the
            center [m]; "|" starts a new stroke), so the sphere can reach the
            whole surface: a groove, bowl, cross or letter (T-043).  Strokes
            may run past the block's edge (open grooves)
  bent      a flat bar (--bar) with left turns of 90 degrees at --places: an L
            or a U; with --angles any other turns, e.g. a Z, a C or a V (T-107)

Usage:
  python3 examples/deform/analysis/target_meshes.py dimple --out \
      examples/deform/targets/dimple.obj [--size 0.06 0.06] [--volume 200]
      [--depth 0.015] [--dent-xy 0 0] [--z0 0.1]
Prints the volume, the bounding box and the 8 hex node targets for
goal_params.yaml (bounding-box corners, in the controller's node order).
"""

import argparse

import numpy as np

# Node order of reduced_model_params.yaml's support directions.
DIRECTIONS = np.array([[1, 1, 1], [-1, 1, 1], [-1, -1, 1], [1, -1, 1],
                       [1, 1, -1], [-1, 1, -1], [-1, -1, -1], [1, -1, -1]])
EE_RADIUS = 0.0195


def mesh_volume(vertices, faces):
    v = vertices[faces]
    return np.einsum("ij,ij->i", v[:, 0], np.cross(v[:, 1], v[:, 2])).sum() / 6


def block_with_top(lo, hi, top_z, xs, ys, split_toward):
    """Closed block whose top face is the grid xs x ys (from lo to hi) with
    heights top_z(x, y) (equal to hi[2] on the boundary).  Each grid cell is
    split along the diagonal through its corner nearest `split_toward`.
    Faces outward."""
    n = len(xs) - 1
    assert len(ys) == n + 1
    verts, index = [], {}

    def vid(key, p):
        if key not in index:
            index[key] = len(verts)
            verts.append(p)
        return index[key]

    faces = []
    for i in range(n + 1):
        for j in range(n + 1):
            vid(("t", i, j), (xs[i], ys[j], top_z(xs[i], ys[j])))
    for i in range(n):
        for j in range(n):
            a, b = index[("t", i, j)], index[("t", i + 1, j)]
            c, d = index[("t", i + 1, j + 1)], index[("t", i, j + 1)]
            near = min((a, b, c, d), key=lambda k: np.hypot(
                verts[k][0] - split_toward[0], verts[k][1] - split_toward[1]))
            if near in (a, c):
                faces += [(a, b, c), (a, c, d)]
            else:
                faces += [(a, b, d), (b, c, d)]
    corners = {}
    for cx, x in ((0, lo[0]), (1, hi[0])):
        for cy, y in ((0, lo[1]), (1, hi[1])):
            corners[cx, cy] = vid(("b", cx, cy), (x, y, lo[2]))
    faces += [(corners[0, 0], corners[0, 1], corners[1, 1]),
              (corners[0, 0], corners[1, 1], corners[1, 0])]  # bottom
    # Sides: the top edge's grid points fanned to a bottom corner.
    sides = [  # (top edge keys in order, bottom corner start, end)
        ([("t", i, 0) for i in range(n + 1)], (0, 0), (1, 0)),        # y = lo
        ([("t", n, j) for j in range(n + 1)], (1, 0), (1, 1)),        # x = hi
        ([("t", i, n) for i in range(n, -1, -1)], (1, 1), (0, 1)),    # y = hi
        ([("t", 0, j) for j in range(n, -1, -1)], (0, 1), (0, 0)),    # x = lo
    ]
    for keys, b0, b1 in sides:
        top = [index[k] for k in keys]
        for k in range(n):
            faces.append((corners[b0], top[k + 1], top[k]))
        faces.append((corners[b0], corners[b1], top[n]))
    verts, faces = np.array(verts, float), np.array(faces)
    if mesh_volume(verts, faces) < 0:
        faces = faces[:, ::-1]
    return verts, faces


def heightfield_block(lo, hi, top_z, m):
    """Closed block on an m x m grid with top heights top_z(x, y) anywhere,
    boundary included (vertical side strips, flat bottom)."""
    xs, ys = np.linspace(lo[0], hi[0], m + 1), np.linspace(lo[1], hi[1], m + 1)
    T = [(x, y, top_z(x, y)) for x in xs for y in ys]
    ring = ([(i, 0) for i in range(m)] + [(m, j) for j in range(m)] +
            [(i, m) for i in range(m, 0, -1)] + [(0, j) for j in range(m, 0, -1)])
    B = [(xs[i], ys[j], lo[2]) for i, j in ring]
    c = [((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2])]
    verts = np.array(T + B + c, float)
    t = lambda i, j: i * (m + 1) + j
    nb, b0 = len(ring), len(T)
    center = b0 + nb
    faces = []
    for i in range(m):
        for j in range(m):
            a, b, d, e = t(i, j), t(i + 1, j), t(i + 1, j + 1), t(i, j + 1)
            if abs(verts[a, 2] - verts[d, 2]) <= abs(verts[b, 2] - verts[e, 2]):
                faces += [(a, b, d), (a, d, e)]
            else:
                faces += [(a, b, e), (b, d, e)]
    for k in range(nb):
        k2 = (k + 1) % nb
        ta, tb = t(*ring[k]), t(*ring[k2])
        faces += [(b0 + k, b0 + k2, tb), (b0 + k, tb, ta),
                  (center, b0 + k2, b0 + k)]
    faces = np.array(faces)
    if mesh_volume(verts, faces) < 0:
        faces = faces[:, ::-1]
    return verts, faces


def path_points(path, step=0.001):
    """Points every `step` along the strokes "x,y;x,y;...|x,y;..."."""
    out = []
    for stroke in path.split("|"):
        p = np.array([[float(c) for c in q.split(",")]
                      for q in stroke.split(";")])
        out.append(p[:1])
        for a, b in zip(p[:-1], p[1:]):
            k = max(1, int(np.ceil(np.linalg.norm(b - a) / step)))
            out.append(a + (b - a) * np.linspace(0, 1, k + 1)[1:, None])
    return np.concatenate(out)


def make(shape, size, volume, depth, dent_xy, center_xy, z0, radius, n,
         path=None):
    cx, cy = center_xy
    lo_xy = np.array([cx - size[0] / 2, cy - size[1] / 2])
    hi_xy = lo_xy + size
    dx, dy = cx + dent_xy[0], cy + dent_xy[1]

    def lo_xy_hi(m):
        return (np.linspace(lo_xy[0], hi_xy[0], m + 1),
                np.linspace(lo_xy[1], hi_xy[1], m + 1))

    def build(height):
        lo = np.array([*lo_xy, z0])
        hi = np.array([*hi_xy, z0 + height])
        top = hi[2]
        if shape == "box":
            f = lambda x, y: top
            xs, ys = lo_xy_hi(1)
        elif shape == "pyramid":
            # Linear in the max-norm distance to the dent point, scaled so it
            # reaches the face edge: four planes meeting at the apex.
            def f(x, y):
                u = (x - dx) / ((hi_xy[0] - dx) if x >= dx else (dx - lo_xy[0]))
                v = (y - dy) / ((hi_xy[1] - dy) if y >= dy else (dy - lo_xy[1]))
                return top - depth * (1 - max(abs(u), abs(v)))
            # Grid lines through the apex; cells split along the ridges.
            xs, ys = [lo_xy[0], dx, hi_xy[0]], [lo_xy[1], dy, hi_xy[1]]
        elif shape == "dimple":
            # Sphere of the EE's radius, its lowest point `depth` below top.
            zc = top - depth + radius
            def f(x, y):
                r2 = (x - dx) ** 2 + (y - dy) ** 2
                return min(top, zc - np.sqrt(max(radius ** 2 - r2, 0.0))
                           if r2 < radius ** 2 else top)
            # Fine grid lines across the dimple only; flat cells outside.
            a = np.sqrt(max(radius ** 2 - (radius - depth) ** 2, 0.0))
            xs = np.unique(np.clip(np.r_[lo_xy[0], hi_xy[0], np.linspace(
                dx - a, dx + a, n + 1)], lo_xy[0], hi_xy[0]))
            ys = np.unique(np.clip(np.r_[lo_xy[1], hi_xy[1], np.linspace(
                dy - a, dy + a, n + 1)], lo_xy[1], hi_xy[1]))
        elif shape == "carve":
            zc = top - depth + radius  # sphere center height along the path
            pts = path_points(path) + [cx, cy]
            def f(x, y):
                r2 = np.min((pts[:, 0] - x) ** 2 + (pts[:, 1] - y) ** 2)
                if r2 >= radius ** 2:
                    return top
                # Above the sphere's equator the wall is vertical.
                return min(top, zc - np.sqrt(radius ** 2 - r2))
            return lo, hi, heightfield_block(lo, hi, f, n)
        else:
            raise ValueError(shape)
        return lo, hi, block_with_top(lo, hi, f, xs, ys, (dx, dy))

    # Solve the height for the volume (volume is monotone in height).
    a, b = 1e-3, 0.2
    for _ in range(60):
        h = (a + b) / 2
        _, _, (v, f) = build(h)
        if mesh_volume(v, f) * 1e6 < volume:
            a = h
        else:
            b = h
    return build((a + b) / 2)


def bent_bar(length, width, height, places, arc, center_xy, z0, cell=0.004,
             angles=None):
    """A flat bar along x with a left turn of 90 degrees (or --angles), over the
    arc length `arc`, around each place [m from the middle] (T-107): one place
    gives an L whose left arm stays, two give a U whose middle stays; with
    --angles, the middle always stays.  The turns keep the
    volume, since the middle line keeps its length.  Same map as bend_map in
    bend_control.py.  Faces outward."""
    fine = np.linspace(-length / 2, length / 2, 4001)
    turns = np.radians(angles if angles else [90] * len(places))
    middle = bool(angles) or len(places) == 2
    th = sum(np.clip((fine - p) / arc + 0.5, 0, 1) * a for p, a in zip(places, turns))
    if middle:
        th = th - th[2000]
    step = np.diff(fine)
    mid = 0.5 * (th[1:] + th[:-1])
    x = np.r_[0, np.cumsum(np.cos(mid) * step)]
    y = np.r_[0, np.cumsum(np.sin(mid) * step)]
    k = 2000 if middle else 0
    x, y = x - x[k] + fine[k], y - y[k]
    n, m, h = (max(1, int(round(q / cell))) for q in (length, width, height))
    s = np.linspace(-length / 2, length / 2, n + 1)
    X, Y, T = (np.interp(s, fine, q) for q in (x, y, th))

    def point(i, w, z):
        return [X[i] - w * np.sin(T[i]) + center_xy[0],
                Y[i] + w * np.cos(T[i]) + center_xy[1], z0 + z]
    # the outline of the section, counterclockwise seen from the start (-x)
    W, H = np.linspace(-width / 2, width / 2, m + 1), np.linspace(0, height, h + 1)
    ring = ([(w, height) for w in W[:-1]] + [(width / 2, z) for z in H[::-1][:-1]]
            + [(w, 0) for w in W[::-1][:-1]] + [(-width / 2, z) for z in H[:-1]])
    v = [point(i, w, z) for i in range(n + 1) for w, z in ring]
    q, f = len(ring), []
    for i in range(n):
        for j in range(q):
            a, b = i * q + j, i * q + (j + 1) % q
            f += [[a, a + q, b], [b, a + q, b + q]]
    for i, flip in ((0, False), (n, True)):  # the two ends
        base = len(v)
        v += [point(i, w, z) for w in W for z in H]
        for a in range(m):
            for b in range(h):
                p = base + a * (h + 1) + b
                for t in ([p, p + 1, p + h + 2], [p, p + h + 2, p + h + 1]):
                    f.append(t[::-1] if flip else t)
    v, f = np.array(v), np.array(f)
    return v.min(0), v.max(0), (v, f)


def write_obj(path, vertices, faces, comment):
    with open(path, "w") as out:
        for line in comment.splitlines():
            out.write(f"# {line}\n")
        for v in vertices:
            out.write(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}\n")
        for f in faces:
            out.write(f"f {f[0] + 1} {f[1] + 1} {f[2] + 1}\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("shape", choices=["box", "pyramid", "dimple",
                                          "carve", "bent"])
    parser.add_argument("--bar", type=float, nargs=3, default=[0.20, 0.036, 0.03],
                        help="bent: length, width and height [m]")
    parser.add_argument("--places", type=float, nargs="+", default=[0],
                        help="bent: where the bar turns [m from its middle]")
    parser.add_argument("--angles", type=float, nargs="+",
                        help="bent: left turn at each place [degrees], default 90")
    parser.add_argument("--arc", type=float, default=0.05)
    parser.add_argument("--along-y", action="store_true",
                        help="bent: bar along y, turned by -90 degrees about --center-xy")
    parser.add_argument("--out", required=True)
    parser.add_argument("--size", type=float, nargs=2, default=[0.06, 0.06])
    parser.add_argument("--volume", type=float, default=200.0,
                        help="cm^3 (the dough's particle hull: ~195-200)")
    parser.add_argument("--depth", type=float, default=0.015)
    parser.add_argument("--dent-xy", type=float, nargs=2, default=[0, 0])
    parser.add_argument("--center-xy", type=float, nargs=2,
                        default=[0.38, 0.25])
    parser.add_argument("--z0", type=float, default=0.10,
                        help="table height under the dough")
    parser.add_argument("--radius", type=float, default=EE_RADIUS)
    parser.add_argument("--grid", type=int, default=8,
                        help="cells across the dimple, or across the whole "
                             "block for carve (use 24)")
    parser.add_argument("--path", help="carve: strokes, see above")
    args = parser.parse_args()
    if args.shape == "bent":
        lo, hi, (v, f) = bent_bar(*args.bar, args.places, args.arc, args.center_xy, args.z0,
                                 angles=args.angles)
        if args.along_y:
            cx, cy = args.center_xy
            v = np.array(v, float)
            v[:, :2] = np.c_[cx + v[:, 1] - cy, cy - (v[:, 0] - cx)]
            lo, hi = v.min(0), v.max(0)
    else:
        lo, hi, (v, f) = make(args.shape, np.array(args.size), args.volume,
                              args.depth, args.dent_xy, args.center_xy, args.z0,
                              args.radius, args.grid, args.path)
    vol = mesh_volume(v, f) * 1e6
    nodes = (lo + hi) / 2 + DIRECTIONS * (hi - lo) / 2
    comment = (f"target_meshes.py {args.shape}: {len(f)} triangles, {vol:.1f} cm^3, "
               + (f"bar {args.bar} m, turns at {args.places} m"
                  + (f" by {args.angles} degrees" if args.angles else "") + f" over {args.arc} m"
                  if args.shape == "bent" else f"depth {args.depth} m, dent at {args.dent_xy}")
               + f"\nbox {lo.round(4).tolist()} to "
               f"{hi.round(4).tolist()}")
    write_obj(args.out, v, f, comment)
    print(comment)
    print("fixed_node_targets_vector: [" + ",\n                            ".join(
        "[" + ", ".join(f"{c:.4f}" for c in node) + "]" for node in nodes)
          + "]")


if __name__ == "__main__":
    main()
