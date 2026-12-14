#!/usr/bin/env python3
"""Maximize planner-only sphere radii inside the URDF CAD triangle meshes.

--glove: the gloved hand's spheres instead (fit_glove), for C3 with
--glove_covers.
"""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares, minimize
from scipy.spatial import ConvexHull

ROOT = Path(__file__).resolve().parents[1]  # examples/wuji
FINGERS = ("thumb", "index_finger", "middle_finger", "ring_finger", "pinky")


def fit_hand(side):
    """Maximize inscribed ball radii at stations of the actual triangle mesh.

    The exact nearest-triangle distance bounds every ball, including near CAD
    concavities and holes. Winding number independently certifies each center.
    The convex hull is only an outer bound during center optimization.
    """
    import igl
    import trimesh
    source = ROOT / "urdf/wuji/urdf" / f"{side}.urdf"
    robot = ET.parse(source).getroot()
    spheres, meshes = [], {}
    inset = .00005
    for f, finger in enumerate(FINGERS):
        for segment in ("proximal_abd", "proximal", "middle", "distal"):
            body = f"{side[0]}_{finger}_{segment}"
            collision = robot.find(f"link[@name='{body}']/collision")
            origin = collision.find("origin")
            assert origin is None or all(float(x) == 0 for field in ("xyz", "rpy")
                                         for x in origin.get(field, "0 0 0").split())
            mesh_xml = collision.find("geometry/mesh")
            path = (source.parent / mesh_xml.get("filename")).resolve()
            mesh = trimesh.load(path, force="mesh", process=True)
            vertices = np.asarray(mesh.vertices) * np.array(
                [float(x) for x in mesh_xml.get("scale", "1 1 1").split()])
            mesh.vertices = vertices
            faces = np.asarray(mesh.faces, dtype=np.int64)
            closed_components = [(np.asarray(c.vertices), np.asarray(c.faces))
                for c in mesh.split(only_watertight=True) if abs(c.volume) > 1e-12]
            assert closed_components, body
            tree = igl.AABB()
            tree.init(vertices, faces)
            equations = ConvexHull(vertices).equations
            meshes[body] = {"path": str(path.relative_to(ROOT)),
                            "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
            lower, upper = vertices.min(axis=0), vertices.max(axis=0)
            stations = np.arange(lower[2]+.001, upper[2]-.0005, .003)
            xy = np.array(np.meshgrid(np.linspace(lower[0], upper[0], 17),
                                     np.linspace(lower[1], upper[1], 17))).reshape(2, -1).T
            points = np.vstack([np.c_[xy, np.full(len(xy), z)] for z in stations])
            winding = np.abs(igl.fast_winding_number(vertices, faces, points))
            distances = np.sqrt(tree.squared_distance(vertices, faces, points)[0])
            station_fits = []
            for station, z in enumerate(stations):
                at = slice(station*len(xy), (station+1)*len(xy))
                inside = (winding[at] > .5) & (distances[at] > inset+.0002)
                seeds = np.flatnonzero(inside)
                if not len(seeds):
                    continue
                seeds = seeds[np.argsort(distances[at][seeds])[-6:]]
                candidates = []
                def distance(center):
                    return float(np.sqrt(tree.squared_distance(
                        vertices, faces, np.array([[center[0], center[1], z]]))[0][0]))
                for seed in seeds:
                    initial = np.r_[xy[seed], distances[at][seed]-inset]
                    result = minimize(lambda x: -x[2], initial, method="SLSQP",
                        bounds=[(lower[0], upper[0]), (lower[1], upper[1]),
                                (.0002, float(np.min(upper-lower)/2))],
                        constraints=[{"type": "ineq", "fun": lambda x:
                            -equations[:, :2] @ x[:2] - equations[:, 2]*z
                            - equations[:, 3] - x[2] - inset},
                            {"type": "ineq", "fun": lambda x: distance(x)-x[2]-inset}],
                        options={"maxiter": 100, "ftol": 1e-11})
                    center = np.r_[result.x[:2], z]
                    if abs(float(igl.fast_winding_number(vertices, faces, center[None])[0])) <= .5:
                        continue
                    if not any(abs(float(igl.winding_number(v, f, center[None])[0])) > .5
                               for v, f in closed_components):
                        continue
                    radius = distance(center)-inset
                    if radius > .0002:
                        candidates.append((radius, center))
                if not candidates:
                    continue
                radius, center = max(candidates, key=lambda x: x[0])
                station_fits.append({"finger": f, "body": body,
                    "center": center.tolist(), "radius": radius, "fingertip": False})
            assert station_fits, body
            if segment == "distal":
                # Select an existing, contained distal ball as the tip marker;
                # the URDF's historical tip frame is not a ball center.
                min(station_fits, key=lambda x: x["center"][2])["fingertip"] = True
            spheres.extend(station_fits)
            print(side, body, len(station_fits), "balls", flush=True)
    assert sum(s["fingertip"] for s in spheres) == 5
    return {"description": "Planner-only spheres strictly inside the CAD triangle meshes",
            "inset_m": inset, "containment": "triangle_distance_and_winding_number",
            "meshes": meshes, "spheres": spheres}


def fit_grasp(side, fitted, seed=None):
    """Yaw-independent starting grasp, checked against actual URDF meshes."""
    from pydrake.all import (AddMultibodyPlantSceneGraph, DiagramBuilder,
                            Parser, RigidTransform, RollPitchYaw)
    from model import CUBE_SIZE
    from parameters import read_yaml
    config = json.loads((ROOT / "calibration" / f"{side}_kinematics.json").read_text())
    # Continue the existing grasp when the cube size or center changes.
    grasp_path = ROOT / "calibration" / f"{side}_contact_spheres.json"
    if seed is None:
        seed = json.loads(grasp_path.read_text())["joint_positions"]
    seed = np.asarray(seed)
    builder = DiagramBuilder()
    plant, scene_graph = AddMultibodyPlantSceneGraph(builder, .001)
    hand = Parser(plant).AddModels(str(ROOT / "urdf/wuji/urdf" / f"{side}.urdf"))[0]
    plant.WeldFrames(plant.world_frame(), plant.GetFrameByName(f"{side[0]}_mount"),
                     RigidTransform(RollPitchYaw(config["mount_rpy"]), [0, 0, 0]))
    cube = Parser(plant).AddModels(str(ROOT / "urdf/cube/cube.sdf"))[0]
    plant.Finalize()
    diagram = builder.Build()
    context = diagram.CreateDefaultContext()
    pc = plant.GetMyMutableContextFromRoot(context)
    center = np.array(read_yaml(ROOT / "optuna_scenario.yaml")[f"cube_center_{side}"])
    plant.SetPositions(pc, cube, [1, 0, 0, 0, *center])
    tips = [s for s in fitted["spheres"] if s["fingertip"]]
    bodies = [plant.GetBodyByName(s["body"]) for s in tips]
    cube_id = plant.GetCollisionGeometriesForBody(plant.GetBodyByName("cube"))[0]
    mesh_pairs = [(g, cube_id) for bi in plant.GetBodyIndices(hand)
                  for g in plant.GetCollisionGeometriesForBody(plant.get_body(bi))
                  if any(plant.get_body(bi).name().startswith(f"{side[0]}_{f}_") for f in FINGERS)]
    distal_pairs = [(plant.GetCollisionGeometriesForBody(plant.GetBodyByName(
        f"{side[0]}_{finger}_distal"))[0], cube_id) for finger in FINGERS]
    inspector = scene_graph.model_inspector()
    self_pairs = [(a, b) for a, b in inspector.GetCollisionCandidates()
                  if all(plant.GetBodyFromFrameId(inspector.GetFrameId(g)).model_instance() == hand
                         for g in (a, b))]

    def points(q):
        plant.SetPositions(pc, hand, q)
        return np.array([body.EvalPoseInWorld(pc).multiply(fit["center"])
                         for body, fit in zip(bodies, tips)])

    # The filleted cube (urdf/cube/make_filleted_cube.py): a box of half-size
    # inner, grown by the fillet radius.
    fillet = 0.005  # = kCubeFilletRadius, make_filleted_cube.FILLET_RADIUS
    inner = CUBE_SIZE / 2 - fillet
    initial = points(seed)
    closest = np.clip(initial-center, -inner, inner)
    outward = initial-center-closest
    outward /= np.linalg.norm(outward, axis=1)[:, None]
    target = center+closest+(fillet+np.array([s["radius"] for s in tips])+.00015)[:, None]*outward

    def residual(q):
        xyz = points(q)
        error = (xyz-target).ravel()
        box = np.abs(xyz-center)-inner
        tip_gaps = (np.linalg.norm(np.maximum(box, 0), axis=1)
                    + np.minimum(np.max(box, axis=1), 0) - fillet
                    - np.array([s["radius"] for s in tips]))
        query = scene_graph.get_query_output_port().Eval(scene_graph.GetMyContextFromRoot(context))
        gaps = np.array([query.ComputeSignedDistancePairClosestPoints(a,b).distance for a,b in mesh_pairs])
        self_gaps = np.array([query.ComputeSignedDistancePairClosestPoints(a,b).distance for a,b in self_pairs])
        distal_gaps = np.array([query.ComputeSignedDistancePairClosestPoints(a,b).distance
                                for a,b in distal_pairs])
        return np.r_[distal_gaps-.00015, .05*(tip_gaps-.00015), .001*error,
                     20*np.minimum(gaps-.0001, 0),
                     20*np.minimum(self_gaps-.00005, 0), .00005*(q-seed)]

    result = least_squares(residual, seed,
        bounds=(plant.GetPositionLowerLimits()[:20]+1e-5,
                plant.GetPositionUpperLimits()[:20]-1e-5),
        max_nfev=300, ftol=1e-9, xtol=1e-9, gtol=1e-9)
    def clearance_constraints(q):
        points(q)
        query = scene_graph.get_query_output_port().Eval(scene_graph.GetMyContextFromRoot(context))
        gaps = np.array([query.ComputeSignedDistancePairClosestPoints(a,b).distance
                         for a,b in mesh_pairs+self_pairs])
        distal_gaps = np.array([query.ComputeSignedDistancePairClosestPoints(a,b).distance
                                for a,b in distal_pairs])
        return np.r_[gaps-.00005, .0003-distal_gaps]

    # Contact can slide over the cube's faces. Enforce clearance and
    # distal contact proximity while keeping the fitted sphere targets soft.
    refined = minimize(lambda q: np.sum(residual(q)**2), result.x,
        method="SLSQP", bounds=list(zip(plant.GetPositionLowerLimits()[:20]+1e-5,
                                        plant.GetPositionUpperLimits()[:20]-1e-5)),
        constraints=[{"type": "ineq", "fun": lambda q: 1e3 * clearance_constraints(q)}],
        options={"maxiter": 300, "ftol": 1e-12})
    assert np.min(clearance_constraints(refined.x)) >= -1e-7, (side, np.min(clearance_constraints(refined.x)), refined.message)
    return refined.x.tolist()


def fit_glove(side, bare):
    """The gloved hand's planner spheres (calibration/<side>_glove_contact_spheres.json).

    A finger link with glove covers is the union of its compliant pieces
    (make_glove_urdf.py, meshes/<side>/cover/compliant/compliant.json): the
    surface wuji_sim --glove_covers puts against the object. Each station's
    ball is inscribed in one piece (its center's depth inside that piece, the
    distance to its nearest face plane, bounds the radius), so it lies inside
    the union. Uncovered links keep their CAD-inscribed balls (`bare`).
    """
    import trimesh
    glove = json.loads((ROOT / "urdf/wuji/meshes" / side / "cover/compliant/compliant.json")
                       .read_text())["bodies"]
    inset = bare["inset_m"]
    spheres = []
    for f, finger in enumerate(FINGERS):
        for segment in ("proximal_abd", "proximal", "middle", "distal"):
            body = f"{side[0]}_{finger}_{segment}"
            if body not in glove:
                spheres.extend(s for s in bare["spheres"] if s["body"] == body)
                continue
            pieces = [trimesh.load(ROOT.parents[1] / piece["mesh"], force="mesh") for piece in glove[body]]
            planes = [ConvexHull(np.asarray(piece.vertices)).equations for piece in pieces]
            vertices = np.vstack([piece.vertices for piece in pieces])

            def depth(points):
                points = np.atleast_2d(points)
                return np.max([np.min(-(points @ E[:, :3].T + E[:, 3]), axis=1) for E in planes], axis=0)

            lower, upper = vertices.min(axis=0), vertices.max(axis=0)
            stations = np.arange(lower[2] + .001, upper[2] - .0005, .003)
            xy = np.array(np.meshgrid(np.linspace(lower[0], upper[0], 25),
                                      np.linspace(lower[1], upper[1], 25))).reshape(2, -1).T
            station_fits = []
            for z in stations:
                points = np.c_[xy, np.full(len(xy), z)]
                d = depth(points)
                seeds = np.flatnonzero(d > inset + .0002)
                if not len(seeds):
                    continue
                best = None
                for seed in seeds[np.argsort(d[seeds])[-4:]]:
                    result = minimize(lambda c: -depth(np.r_[c, z])[0], xy[seed], method="Nelder-Mead",
                                      options={"xatol": 1e-6, "fatol": 1e-8, "maxiter": 200})
                    radius = depth(np.r_[result.x, z])[0] - inset
                    if radius > .0002 and (best is None or radius > best[0]):
                        best = (radius, np.r_[result.x, z])
                if best is not None:
                    station_fits.append({"finger": f, "body": body, "center": best[1].tolist(),
                                         "radius": float(best[0]), "fingertip": False})
            assert station_fits, body
            spheres.extend(station_fits)
            print(side, body, len(station_fits), "glove balls", flush=True)
    assert sum(s["fingertip"] for s in spheres) == 5
    return {"description": "Planner-only spheres inside the glove's compliant pieces "
                           "(covered links) or the CAD triangle meshes (uncovered links)",
            "inset_m": inset, "containment": "inscribed_in_a_convex_piece_or_cad",
            "meshes": bare["meshes"], "spheres": spheres,
            "joint_positions": bare["joint_positions"]}


if __name__ == "__main__":
    import sys
    if "--glove" in sys.argv:
        for side in ("right", "left"):
            bare = json.loads((ROOT / "calibration" / f"{side}_contact_spheres.json").read_text())
            fitted = fit_glove(side, bare)
            target = ROOT / "calibration" / f"{side}_glove_contact_spheres.json"
            target.write_text(json.dumps(fitted, indent=2) + "\n")
            print(side, len(fitted["spheres"]), "glove planner spheres ->", target.name, flush=True)
        sys.exit()
    for side in ("right", "left"):
        target = ROOT / "calibration" / f"{side}_contact_spheres.json"
        original = json.loads(target.read_text())
        fitted = fit_hand(side)
        # Geometry changes do not retune the initial posture.
        fitted["joint_positions"] = original["joint_positions"]
        target.write_text(json.dumps(fitted, indent=2)+"\n")
        print(side, len(fitted["spheres"]), "certified CAD-inscribed spheres", flush=True)
