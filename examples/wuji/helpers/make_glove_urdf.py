#!/usr/bin/env python3
"""Wuji Hand 2.1 glove URDFs (urdf/<hand>_glove.urdf) and contact pieces.

Wuji's glove model (https://github.com/wuji-technology/wuji-description, MIT;
hand2/hand2_1/body/urdf/<hand>_with_glove.urdf): 21 rigid cover pieces welded
to the palm (thenar, adductor pollicis, midpalm, hypothenar, palm
index/middle/ring), the knuckles (proximal links), the MCP abduction housings
and the middle phalanges; the distal links are uncovered. Used directly
(visuals, mass and contact), except the thumb's padding on the palm (thenar,
adductor pollicis): the thumb's links are swept through its
full range of motion (--thumb_samples postures) and those pads lose the part
it passes through (1 mm voxels), so the glove allows the hardware's full
thumb motion. Their remainder is split into convex pieces (recursive
bisection until no piece's hull reaches into the thumb's path, --sweep_tolerance)
and drawn as such.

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


def thumb_sweep(hand, points, args):
    """Which of `points` (wrist frame) the thumb's links pass through over
    the thumb's full joint range."""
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
    for segment in ("proximal_abd", "proximal", "middle", "distal"):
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


def thumb_pad_pieces(hand, args):
    """The thumb pads less the thumb's sweep, as convex pieces (wrist frame)."""
    p = hand[0] + "_"
    meshes = ROOT / "meshes" / hand
    source = args.source / "hand2/hand2_1/body/meshes" / hand
    wrist = trimesh.load(meshes / f"{p}wrist.obj", force="mesh")
    pads = [trimesh.load(source / f"{p}{name}.STL", force="mesh") for name in THUMB_PADS]
    solid = trimesh.util.concatenate([wrist] + pads).voxelized(PITCH).fill()
    points = solid.points[~wrist.voxelized(PITCH).fill().is_filled(solid.points)]
    # Only the thumb pads' voxels (nearest pad surface within 3 mm).
    distance = cKDTree(np.vstack([pad.sample(40000) for pad in pads])).query(points)[0]
    points = points[distance < .003]
    swept = thumb_sweep(hand, points, args)
    keep, gone = points[~swept], points[swept]
    print(f"  thumb pads: {len(points)} voxels, {swept.mean():.0%} in the thumb's range")
    gone_tree = cKDTree(gone) if len(gone) else None
    pieces, stack = [], [keep]
    while stack:
        cluster = stack.pop()
        if len(cluster) < 30:
            continue  # Crumbs.
        hull = grown(trimesh.Trimesh(cluster).convex_hull, PITCH / 2)
        reach = 0 if gone_tree is None else hull_contains(
            hull, gone[gone_tree.query_ball_point(hull.vertices.mean(axis=0),
                                                  np.linalg.norm(hull.extents))], 0).sum()
        if reach <= args.sweep_tolerance * len(cluster) or len(cluster) < 200:
            if reach <= args.sweep_tolerance * len(cluster):
                pieces.append(coarse_hull(np.asarray(hull.vertices), args.piece_tolerance)[0]
                              if args.piece_tolerance > 0 else hull)
            continue
        _, labels = kmeans2(cluster, 2, seed=0, minit="++")
        stack += [cluster[labels == 0], cluster[labels == 1]]
    print(f"  thumb pads: {len(pieces)} pieces")
    return pieces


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
                trimesh.load(body / "urdf" / mesh.get("filename"), force="mesh").export(meshes / "cover" / name)
                mesh.set("filename", f"../meshes/{hand}/cover/{name}")
                visual.find("material").set("name", "glove_black")
                visual.find("material/color").set("rgba", GLOVE_RGBA)
            robot.insert(first_joint, link)
            first_joint += 1
        for joint in joints:
            robot.insert(first_joint, copy.deepcopy(joint))
            first_joint += 1
        pieces = write_pieces(hand, joints, thumb_pads, args)
        # The thumb pads' pieces as the wrist's glove visuals.
        wrist = next(l for l in robot.findall("link") if l.get("name") == p + "wrist")
        for k in range(pieces):
            visual = ET.SubElement(wrist, "visual", name=f"glove_thumb_pad_{k}")
            ET.SubElement(visual, "origin", xyz="0 0 0", rpy="0 0 0")
            ET.SubElement(ET.SubElement(visual, "geometry"), "mesh",
                          filename=f"../meshes/{hand}/cover/compliant/{p}thumb_pad_{k}.obj")
            ET.SubElement(ET.SubElement(visual, "material", name="glove_black"), "color", rgba=GLOVE_RGBA)
        ET.indent(robot, "  ")
        header = ("<!-- Generated by examples/wuji/helpers/make_glove_urdf.py: urdf/"
                  f"{hand}.urdf with the Wuji Hand 2.1 glove's cover links (wuji-description, MIT), "
                  "the thumb pads trimmed to the thumb's range of motion. -->\n")
        (ROOT / "urdf" / f"{hand}_glove.urdf").write_text(
            header + ET.tostring(robot, encoding="unicode") + "\n")
        print(f"{hand}: {len(joints)} cover links -> urdf/{hand}_glove.urdf")


def write_pieces(hand, cover_joints, thumb_pads, args):
    """The contact pieces per body (see the module docstring); returns the
    number of thumb pad pieces."""
    p = hand[0] + "_"
    meshes = ROOT / "meshes" / hand
    out = meshes / "cover" / "compliant"
    source = args.source / "hand2/hand2_1/body/meshes" / hand
    parts = {}  # body -> [its bare mesh, its covers' meshes]
    for joint in cover_joints:
        parent, cover = joint.find("parent").get("link"), joint.find("child").get("link")
        files = parts.setdefault(parent, [meshes / f"{parent}.obj"])
        if cover not in thumb_pads:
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
    thumb = thumb_pad_pieces(hand, args)
    for k, piece in enumerate(thumb):
        add(p + "wrist", f"{p}thumb_pad_{k}.obj", piece)
    (out / "compliant.json").write_text(json.dumps(
        {"palm_hulls": args.palm_hulls, "cover_hulls": args.cover_hulls,
         "covers": sorted(j.find("child").get("link") for j in cover_joints),
         "bodies": manifest}, indent=1) + "\n")
    return len(thumb)


if __name__ == "__main__":
    main()
