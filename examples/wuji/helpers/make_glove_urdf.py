#!/usr/bin/env python3
"""Wuji Hand 2.1 glove URDFs (urdf/<hand>_glove.urdf) and contact pieces.

Wuji's glove model (https://github.com/wuji-technology/wuji-description, MIT;
hand2/hand2_1/body/urdf/<hand>_with_glove.urdf): 21 rigid cover pieces welded
to the palm (thenar, adductor pollicis, midpalm, hypothenar, palm
index/middle/ring), the knuckles (proximal links), the MCP abduction housings
and the middle phalanges; the distal links are uncovered. Used directly
(visuals, mass and contact), except the thumb's padding: the thenar and
adductor pollicis pads (on the palm) and the thumb's palm cover (on the
thumb's proximal link, the CMC housing), which at rest pad the same thumb
base as one blob that mostly lies over the palm. On 1 mm voxels, the
proximal link (--thumb_cut_links) is swept through the thumb's full range
of motion (--thumb_samples postures): it carries what it passes through
and its cover within --thumb_cover_skin of itself
(cover/<p>thumb_palm_cover.obj, the cover's mass and inertia scaled to that
share); the rest stays on the palm, so moving the thumb leaves the palm
padded (the thumb's further links press into that padding, as into the
glove). Both are drawn as smooth surfaces (blurred voxels, marching cubes;
the palm's is cover/<p>thumb_pads.obj); the palm's share collides as convex
pieces (recursive bisection until no piece's hull reaches into the thumb's
share, --sweep_tolerance).

Contact pieces (meshes/<hand>/cover/compliant/, listed with each piece's depth,
its centroid's distance to its nearest face, in compliant.json): the palm is
the wrist with its other pads (V-HACD, --palm_hulls) plus the thumb pads'
pieces; each covered finger link is the link with its covers (--cover_hulls).
Convex pieces keep the pads' shape under point contact (a single mesh is its
convex hull). They are wuji_sim --glove_covers's object contact (rigid point
contact; --compliant_contact for hydroelastic), C3's (LCS palm tiles, finger
planner spheres via helpers/fit_contact_spheres.py --glove), the repositioner's
and the planning model's; they never touch the hand itself.

  git clone --depth 1 https://github.com/wuji-technology/wuji-description.git /tmp/wuji-description
  python3 examples/wuji/helpers/make_glove_urdf.py /tmp/wuji-description
"""
import argparse
import json
import copy
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.cluster.vq import kmeans2
from scipy.spatial import ConvexHull, HalfspaceIntersection, cKDTree
import trimesh

from make_sim_object_meshes import coarse_hull

ROOT = Path(__file__).resolve().parents[1] / "urdf" / "wuji"
GLOVE_RGBA = "0.05 0.05 0.05 1"


def grown(piece, thickness):
    """A convex piece with every face plane moved out by `thickness`."""
    planes = ConvexHull(np.asarray(piece.vertices)).equations.copy()
    planes[:, 3] -= thickness
    corners = HalfspaceIntersection(planes, np.asarray(piece.vertices).mean(axis=0)).intersections
    return trimesh.Trimesh(corners).convex_hull


THUMB_PADS = ("adductor_pollicis_cover", "thenar_cover")
# The thumb's cover on its proximal link, split between that link and the palm.
THUMB_COVER, THUMB_COVER_BODY = "thumb_palm_cover", "thumb_proximal"
PITCH = 0.001  # m, voxels for the thumb sweep


def pieces_of(mesh, hulls, tolerance):
    """V-HACD convex pieces of a mesh, each simplified within `tolerance`."""
    out = mesh.convex_decomposition(maxConvexHulls=hulls, resolution=1_000_000)
    out = out if isinstance(out, list) else [out]
    out = [(trimesh.Trimesh(**p) if isinstance(p, dict) else p).convex_hull for p in out]
    return [coarse_hull(np.asarray(p.vertices), tolerance)[0] if tolerance > 0 else p for p in out]


def hull_contains(hull, points, margin=0.):
    planes = ConvexHull(np.asarray(hull.vertices)).equations
    return (points @ planes[:, :3].T + planes[:, 3] <= -margin).all(axis=1)


def rest_pose(hand, body):
    """`body`'s pose in the wrist frame at the URDF's zero posture (the glove
    model's), as a 4x4 matrix."""
    from pydrake.all import MultibodyPlant, Parser
    plant = MultibodyPlant(0)
    Parser(plant).AddModels(str(ROOT / "urdf" / f"{hand}.urdf"))
    plant.WeldFrames(plant.world_frame(), plant.GetFrameByName(hand[0] + "_mount"))
    plant.Finalize()
    context = plant.CreateDefaultContext()
    pose = plant.EvalBodyPoseInWorld
    return (pose(context, plant.GetBodyByName(hand[0] + "_wrist")).inverse()
            .multiply(pose(context, plant.GetBodyByName(body))).GetAsMatrix4())


def thumb_sweep(hand, points, args):
    """Which of `points` (wrist frame) the thumb's links --thumb_cut_links
    pass through over the thumb's full joint range."""
    from pydrake.all import MultibodyPlant, Parser
    p = hand[0] + "_"
    plant = MultibodyPlant(0)
    model = Parser(plant).AddModels(str(ROOT / "urdf" / f"{hand}.urdf"))[0]
    plant.WeldFrames(plant.world_frame(), plant.GetFrameByName(p + "mount"))
    plant.Finalize()
    context = plant.CreateDefaultContext()
    meshes = ROOT / "meshes" / hand
    glove = ET.parse(args.source / "hand2/hand2_1/body/urdf" / f"{hand}_with_glove.urdf").getroot()
    parents = {j.find("child").get("link"): j.find("parent").get("link") for j in glove.findall("joint")}
    solids = []  # (body, convex piece in its frame)
    for segment in args.thumb_cut_links:
        body = f"{p}thumb_{segment}"
        solids += [(body, piece) for piece in pieces_of(
            trimesh.load(meshes / f"{body}.obj", force="mesh"), 4, 0)]
    # The thumb's own covers pad the same thumb base as these pads (they
    # overlap at rest): only the thumb's rigid links must stay clear of them.
    planes = [(plant.GetBodyByName(b), ConvexHull(np.asarray(s.vertices)).equations,
               s.vertices.mean(axis=0), np.linalg.norm(s.vertices - s.vertices.mean(axis=0), axis=1).max())
              for b, s in solids]
    thumb = [i for i, j in enumerate(plant.GetJointIndices(model))
             if plant.get_joint(j).num_positions() and "thumb" in plant.get_joint(j).name()]
    starts = [plant.get_joint(j).position_start() for j in plant.GetJointIndices(model)
              if plant.get_joint(j).num_positions() and "thumb" in plant.get_joint(j).name()]
    lower, upper = plant.GetPositionLowerLimits(), plant.GetPositionUpperLimits()
    tree, hit = cKDTree(points), np.zeros(len(points), bool)
    wrist = plant.GetBodyByName(p + "wrist")
    rng = np.random.default_rng(0)
    q = np.zeros(plant.num_positions())
    for _ in range(args.thumb_samples):
        q[starts] = lower[starts] + rng.random(len(starts)) * (upper[starts] - lower[starts])
        plant.SetPositions(context, q)
        X_BW = plant.EvalBodyPoseInWorld(context, wrist).inverse()
        for body, E, center, radius in planes:
            X = X_BW.multiply(plant.EvalBodyPoseInWorld(context, body))
            R, t = X.rotation().matrix(), X.translation()
            near = tree.query_ball_point(R @ center + t, radius + PITCH)
            if near:
                local = (points[near] - t) @ R
                hit[np.asarray(near)[(local @ E[:, :3].T + E[:, 3] <= 0).all(axis=1)]] = True
    return hit


def smooth_mesh(points, sigma):
    """A smooth closed surface around solid voxels (centres on a PITCH grid):
    marching cubes of their occupancy blurred by `sigma` voxels."""
    from scipy.ndimage import gaussian_filter
    from skimage.measure import marching_cubes
    lower = points.min(axis=0) - 4 * PITCH
    index = np.round((points - lower) / PITCH).astype(int)
    grid = np.zeros(index.max(axis=0) + 5)
    grid[tuple(index.T)] = 1
    vertices, faces, _, _ = marching_cubes(gaussian_filter(grid, sigma), .5, spacing=(PITCH,) * 3)
    mesh = trimesh.Trimesh(vertices + lower, faces[:, ::-1])
    # Crumbs of the cut would float.
    parts = mesh.split(only_watertight=False)
    biggest = max(len(m.faces) for m in parts)
    mesh = trimesh.util.concatenate([m for m in parts if len(m.faces) > .02 * biggest])
    trimesh.repair.fix_normals(mesh)
    return mesh


def mass_properties(points, mass):
    """Centre of mass and inertia about it of `mass` spread over voxels."""
    com = points.mean(axis=0)
    r = points - com
    m = mass / len(r)
    return com, m * (np.eye(3) * (r * r).sum() - r.T @ r) + np.eye(3) * m * PITCH ** 2 / 6 * len(r)


def thumb_pad_pieces(hand, args):
    """The thumb's padding on the palm (the thumb pads and its palm cover at
    rest) split between the palm and the thumb's proximal link. Returns the
    palm's convex contact pieces and smooth visual (wrist frame) and the
    thumb's part: its smooth visual (link frame), its voxels (link frame)
    and its share of the cover's voxels."""
    p = hand[0] + "_"
    meshes = ROOT / "meshes" / hand
    source = args.source / "hand2/hand2_1/body/meshes" / hand
    wrist = trimesh.load(meshes / f"{p}wrist.obj", force="mesh")
    X_WT = rest_pose(hand, p + THUMB_COVER_BODY)  # thumb's proximal link -> wrist, at rest
    cover = trimesh.load(source / f"{p}{THUMB_COVER}.STL", force="mesh").apply_transform(X_WT)
    pads = [trimesh.load(source / f"{p}{name}.STL", force="mesh") for name in THUMB_PADS] + [cover]
    solid = trimesh.util.concatenate([wrist] + pads).voxelized(PITCH).fill()
    points = solid.points[~wrist.voxelized(PITCH).fill().is_filled(solid.points)]
    # Only the pads' voxels (nearest pad surface within 3 mm: not the fill
    # between the pads and the wrist's cup).
    distance = cKDTree(np.vstack([pad.sample(40000) for pad in pads])).query(points)[0]
    points = points[distance < .003]
    on_cover = cover.voxelized(PITCH).fill().is_filled(points)
    # The thumb's proximal link carries what it passes through and a skin
    # around itself; everything else stays on the palm. The thumb's further
    # links press into the palm's padding as they would into the glove.
    link = trimesh.load(meshes / f"{p}{THUMB_COVER_BODY}.obj", force="mesh").apply_transform(X_WT)
    swept = thumb_sweep(hand, points, args)
    near = cKDTree(link.sample(60000)).query(points)[0] < args.thumb_cover_skin
    carried = swept | (near & on_cover)
    keep = points[~carried]
    print(f"  thumb padding: {len(points)} voxels, {len(keep)} stay on the palm, "
          f"{carried.sum()} ride on {p}{THUMB_COVER_BODY}")
    to_link = np.linalg.inv(X_WT)
    thumb_points = points[carried] @ to_link[:3, :3].T + to_link[:3, 3]
    # Its visual is grown by a voxel so the seam with the palm's stays closed.
    thumb_visual = smooth_mesh(points[carried], args.pad_smoothing)
    thumb_visual.vertices += PITCH * thumb_visual.vertex_normals
    thumb_visual.apply_transform(to_link)
    palm_visual = smooth_mesh(keep, args.pad_smoothing)
    gone = points[carried]
    gone_tree = cKDTree(gone)
    pieces, stack = [], [keep]
    while stack:
        cluster = stack.pop()
        if len(cluster) < 30:
            continue  # Crumbs.
        hull = grown(trimesh.Trimesh(cluster).convex_hull, PITCH / 2)
        reach = hull_contains(hull, gone[gone_tree.query_ball_point(
            hull.vertices.mean(axis=0), np.linalg.norm(hull.extents))], 0).sum()
        if reach <= args.sweep_tolerance * len(cluster) or len(cluster) < 200:
            if reach <= args.sweep_tolerance * len(cluster):
                pieces.append(coarse_hull(np.asarray(hull.vertices), args.piece_tolerance)[0]
                              if args.piece_tolerance > 0 else hull)
            continue
        _, labels = kmeans2(cluster, 2, seed=0, minit="++")
        stack += [cluster[labels == 0], cluster[labels == 1]]
    print(f"  thumb padding: {len(pieces)} palm pieces")
    return pieces, palm_visual, thumb_visual, thumb_points, (carried & on_cover).sum() / on_cover.sum()


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("source", type=Path, help="wuji-description checkout")
    parser.add_argument("--palm_hulls", type=int, default=16,
                        help="Contact pieces for the wrist with its non-thumb pads")
    parser.add_argument("--cover_hulls", type=int, default=2,
                        help="Contact pieces per covered finger link (with its covers)")
    parser.add_argument("--piece_tolerance", type=float, default=1e-3,
                        help="Each piece is simplified to the fewest of its hull's vertices "
                             "within this (m): fewer contact faces, for real time")
    parser.add_argument("--thumb_samples", type=int, default=4000,
                        help="Thumb postures sampled over its joint range")
    parser.add_argument("--sweep_tolerance", type=float, default=.01,
                        help="A thumb pad piece may cover at most this fraction of its own "
                             "voxels' count of the thumb's swept voxels")
    parser.add_argument("--thumb_cover_skin", type=float, default=.004,
                        help="The thumb's proximal link also carries its palm cover within "
                             "this (m) of itself")
    parser.add_argument("--thumb_cut_links", nargs="+", default=["proximal"],
                        help="Thumb links (r_thumb_<link>) whose path the palm's padding leaves "
                             "free: their padding rides on the proximal link")
    parser.add_argument("--pad_smoothing", type=float, default=1.,
                        help="The thumb padding's visuals: voxel blur (voxels) before marching cubes")
    args = parser.parse_args()
    body = args.source / "hand2" / "hand2_1" / "body"
    ET.register_namespace("drake", "http://drake.mit.edu")
    for hand in ("right", "left"):
        p = hand[0] + "_"
        glove = ET.parse(body / "urdf" / f"{hand}_with_glove.urdf").getroot()
        robot = ET.parse(ROOT / "urdf" / f"{hand}.urdf").getroot()
        # The robot keeps its name: controllers look the model instance up by
        # it (wujihand2_1-<hand>).
        meshes = ROOT / "meshes" / hand
        if (meshes / "cover").exists():
            shutil.rmtree(meshes / "cover")
        (meshes / "cover" / "compliant").mkdir(parents=True)
        joints = [j for j in glove.findall("joint") if j.find("child").get("link").endswith("_cover")]
        thumb_pads = {p + name for name in THUMB_PADS}
        # Cover links: Wuji's inertia and visuals (the thumb pads' visuals are
        # their pieces, below); no collision geometry (the contact pieces
        # carry it). After the hand's own joints: consumers such as dairlib's
        # RobotOutputSender take the model's first joint as its first position.
        first_joint = max(i for i, e in enumerate(robot) if e.tag == "joint") + 1
        for link in (l for l in glove.findall("link") if l.get("name").endswith("_cover")):
            link = copy.deepcopy(link)
            for element in link.findall("collision"):
                link.remove(element)
            for visual in link.findall("visual"):
                mesh = visual.find("geometry/mesh")
                if mesh is None or link.get("name") in thumb_pads:
                    link.remove(visual)
                    continue
                name = Path(mesh.get("filename")).stem + ".obj"
                if link.get("name") != p + THUMB_COVER:  # The thumb's part: write_pieces.
                    trimesh.load(body / "urdf" / mesh.get("filename"), force="mesh").export(
                        meshes / "cover" / name)
                mesh.set("filename", f"../meshes/{hand}/cover/{name}")
                visual.find("material").set("name", "glove_black")
                visual.find("material/color").set("rgba", GLOVE_RGBA)
            robot.insert(first_joint, link)
            first_joint += 1
        for joint in joints:
            robot.insert(first_joint, copy.deepcopy(joint))
            first_joint += 1
        thumb_points, scale = write_pieces(hand, joints, thumb_pads, args)
        # The thumb's cover link: its part's mass (Wuji's density) and inertia.
        inertial = next(l for l in robot.findall("link") if l.get("name") == p + THUMB_COVER).find("inertial")
        mass = float(inertial.find("mass").get("value")) * scale
        com, I = mass_properties(thumb_points, mass)
        inertial.find("origin").set("xyz", " ".join(repr(float(x)) for x in com))
        inertial.find("origin").set("rpy", "0 0 0")
        inertial.find("mass").set("value", repr(float(mass)))
        for key, (i, j) in {"ixx": (0, 0), "ixy": (0, 1), "ixz": (0, 2),
                            "iyy": (1, 1), "iyz": (1, 2), "izz": (2, 2)}.items():
            inertial.find("inertia").set(key, repr(float(I[i, j])))
        # The palm's share of the thumb padding, smooth, as the wrist's glove visual.
        wrist = next(l for l in robot.findall("link") if l.get("name") == p + "wrist")
        visual = ET.SubElement(wrist, "visual", name="glove_thumb_pads")
        ET.SubElement(visual, "origin", xyz="0 0 0", rpy="0 0 0")
        ET.SubElement(ET.SubElement(visual, "geometry"), "mesh",
                      filename=f"../meshes/{hand}/cover/{p}thumb_pads.obj")
        ET.SubElement(ET.SubElement(visual, "material", name="glove_black"), "color", rgba=GLOVE_RGBA)
        ET.indent(robot, "  ")
        header = ("<!-- Generated by examples/wuji/helpers/make_glove_urdf.py: urdf/"
                  f"{hand}.urdf with the Wuji Hand 2.1 glove's cover links (wuji-description, MIT), "
                  "the thumb's padding split between the palm and the thumb's proximal link. -->\n")
        (ROOT / "urdf" / f"{hand}_glove.urdf").write_text(
            header + ET.tostring(robot, encoding="unicode") + "\n")
        print(f"{hand}: {len(joints)} cover links -> urdf/{hand}_glove.urdf")


def write_pieces(hand, cover_joints, thumb_pads, args):
    """The contact pieces per body (see the module docstring); returns the
    thumb's part of its palm cover (voxels, link frame) and that part's
    share of the cover."""
    p = hand[0] + "_"
    meshes = ROOT / "meshes" / hand
    out = meshes / "cover" / "compliant"
    source = args.source / "hand2/hand2_1/body/meshes" / hand
    thumb, palm_visual, thumb_visual, thumb_points, scale = thumb_pad_pieces(hand, args)
    thumb_visual.export(meshes / "cover" / f"{p}{THUMB_COVER}.obj")
    palm_visual.export(meshes / "cover" / f"{p}thumb_pads.obj")
    parts = {}  # body -> [its bare mesh, its covers' meshes]
    for joint in cover_joints:
        parent, cover = joint.find("parent").get("link"), joint.find("child").get("link")
        files = parts.setdefault(parent, [meshes / f"{parent}.obj"])
        if cover == p + THUMB_COVER:
            files.append(meshes / "cover" / f"{p}{THUMB_COVER}.obj")
        elif cover not in thumb_pads:
            files.append(source / f"{cover}.STL")
    manifest = {}

    def add(body, name, piece):
        centroid = piece.center_mass
        depth = float(np.min(np.abs(np.einsum("ij,ij->i", piece.face_normals,
                                              piece.triangles[:, 0] - centroid))))
        piece.export(out / name)
        manifest.setdefault(body, []).append(
            {"mesh": f"examples/wuji/urdf/wuji/meshes/{hand}/cover/compliant/{name}", "depth": round(depth, 6)})

    for body, files in sorted(parts.items()):
        mesh = trimesh.util.concatenate([trimesh.load(f, force="mesh") for f in files])
        hulls = args.palm_hulls if body.endswith("_wrist") else args.cover_hulls
        for k, piece in enumerate(pieces_of(mesh, hulls, args.piece_tolerance)):
            add(body, f"{body}_{k}.obj", piece)
        print(f"  {body}: {len(manifest[body])} pieces")
    for k, piece in enumerate(thumb):
        add(p + "wrist", f"{p}thumb_pad_{k}.obj", piece)
    (out / "compliant.json").write_text(json.dumps(
        {"palm_hulls": args.palm_hulls, "cover_hulls": args.cover_hulls,
         "covers": sorted(j.find("child").get("link") for j in cover_joints),
         "bodies": manifest}, indent=1) + "\n")
    return thumb_points, scale


if __name__ == "__main__":
    main()
