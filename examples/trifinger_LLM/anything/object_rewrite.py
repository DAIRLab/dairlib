#!/usr/bin/env python3
"""Generate models for, and select, the single object of the trifinger `anything` task.

The trifinger analogue of sampling_c3's multiyaml_rewrite.py. The selected
object is `base_names[0]` in parameters/sampling_c3_controller_params.yaml (or
--object). Run from the repository root:

    python3 examples/trifinger_LLM/anything/object_rewrite.py            # select
    python3 examples/trifinger_LLM/anything/object_rewrite.py --all --force

For an object NAME whose models are missing (or with --force), this reads
urdf/NAME.obj (or urdf/NAME/NAME.obj), then writes to urdf/NAME/:

  NAME.obj               the mesh, centered at its center of mass and coarsened
                         to at most 5000 faces (also the LLM's object geometry)
  NAME_convex_K.obj      10 VHACD convex pieces at full volume (no shrinkage)
  NAME.sdf               simulation/visualizer model (sampling_c3's
                         obj_to_drake_sdf: 0.05 kg, mesh inertia)
  NAME_controller.sdf    C3 model: the convex pieces (fingertip contacts) plus
                         up to 15 small ground-contact spheres, with the jack C3
                         model's mass and inertia hard-coded
  NAME_stable_poses.yaml resting orientations that stay put in simulation

Selecting the object then rewrites sim/vis/controller/goal parameters and
parameters/stable_poses.yaml, from which each controller launch draws a random
stable final goal.
"""
import argparse
import glob
import importlib.util
import shutil
from pathlib import Path

import numpy as np
import trimesh
from ruamel.yaml import YAML
from ruamel.yaml.comments import CommentedSeq

TASK = Path(__file__).resolve().parent
REPO = TASK.parents[2]
URDF = TASK / "urdf"
PARAMS = TASK / "parameters"
GROUND = REPO / "examples/trifinger_LLM/urdf/ground.urdf"
# Load sampling_c3's simulation-SDF generator by path: an installed package
# named `examples` can shadow the repository's namespace package.
_spec = importlib.util.spec_from_file_location(
    "obj_to_drake_sdf", REPO / "examples/sampling_c3/sampling_generation/obj_to_drake_sdf.py")
_module = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_module)
obj_to_drake_sdf = _module.main

MAX_FACES = 5000
NUM_HULLS = 10
VOLUME_FILL = 1.0
# The jack C3 model's (urdf/jack_for_lcs.sdf) total mass and composite inertia
# about its center: three 0.05 kg capsules, giving 6.24e-5 kg m^2 on each axis.
JACK_MASS = 0.15
JACK_INERTIA = 6.24e-5
MAX_GROUND_SPHERES = 15
SPHERE_RADIUS = 0.001
# Points on the hull within this height of the lowest point count as support.
SUPPORT_TOLERANCE = 0.0015
# Two ground spheres closer than this are merged.
MIN_SPHERE_SEPARATION = 0.008
# Every stable pose gets at least SUPPORT_SPHERES_PER_POSE spheres on the
# ground, so at most MAX_GROUND_SPHERES / SUPPORT_SPHERES_PER_POSE poses.
SUPPORT_SPHERES_PER_POSE = 3
MAX_STABLE_POSES = MAX_GROUND_SPHERES // SUPPORT_SPHERES_PER_POSE
MIN_POSE_PROBABILITY = 0.01
# Drop test: simulated seconds, and the resting/agreement tolerances.
SETTLE_TIME = 3.0
REST_ANGULAR_SPEED = 0.05
REST_LINEAR_SPEED = 0.005
MAX_SETTLE_TILT = 0.1
MU = 0.3  # object friction, as the jack (sim) and sampling_c3's generated SDFs

yaml_io = YAML()
yaml_io.preserve_quotes = True
yaml_io.width = 1000


def flow(values):
    seq = CommentedSeq(values)
    seq.fa.set_flow_style()
    return seq


def load_yaml(path):
    with open(path) as f:
        return yaml_io.load(f)


def save_yaml(path, data):
    with open(path, "w") as f:
        yaml_io.dump(data, f)


def rel(path):
    return str(Path(path).resolve().relative_to(REPO))


def quaternion_wxyz(rotation):
    from pydrake.math import RotationMatrix
    q = RotationMatrix(np.asarray(rotation)).ToQuaternion()
    return np.array([q.w(), q.x(), q.y(), q.z()])


def rotation_from_wxyz(q):
    from pydrake.common.eigen_geometry import Quaternion
    from pydrake.math import RotationMatrix
    q = np.asarray(q, dtype=float)
    return RotationMatrix(Quaternion(q / np.linalg.norm(q))).matrix()


def prepare_mesh(name, out_dir):
    """Write out_dir/NAME.obj: COM-centered and coarsened."""
    source = URDF / f"{name}.obj"
    if not source.is_file():
        source = out_dir / f"{name}.obj"
    if not source.is_file():
        raise FileNotFoundError(f"No mesh for {name}: expected {URDF / (name + '.obj')}")
    mesh = trimesh.load(source, force="mesh", skip_materials=True)
    trimesh.repair.fill_holes(mesh)
    trimesh.repair.fix_normals(mesh)
    if len(mesh.faces) > MAX_FACES:
        mesh = mesh.simplify_quadric_decimation(1 - MAX_FACES / len(mesh.faces))
    if not mesh.is_watertight:
        print(f"[warn] {name}: mesh is not watertight; mass properties are approximate")
    if mesh.volume <= 0:
        raise ValueError(f"{name}: mesh has nonpositive volume")
    mesh.apply_translation(-mesh.center_mass)
    target = out_dir / f"{name}.obj"
    mesh.export(target)
    return target


def convex_pieces(out_dir, name):
    paths = glob.glob(str(out_dir / f"{name}_convex_*.obj"))
    return sorted(paths, key=lambda p: int(Path(p).stem.rsplit("_", 1)[1]))


def build_drop_test(sim_sdf):
    from pydrake.multibody.parsing import Parser
    from pydrake.multibody.plant import AddMultibodyPlantSceneGraph
    from pydrake.systems.framework import DiagramBuilder
    builder = DiagramBuilder()
    plant, _ = AddMultibodyPlantSceneGraph(builder, 1e-3)
    parser = Parser(plant)
    instance = parser.AddModels(str(sim_sdf))[0]
    parser.AddModels(str(GROUND))
    plant.WeldFrames(plant.world_frame(), plant.GetFrameByName("ground"))
    plant.Finalize()
    body = plant.get_body(plant.GetBodyIndices(instance)[0])
    return builder.Build(), plant, body


def body_up(rotation):
    """World up expressed in the body frame: identifies a resting support up to yaw."""
    return np.asarray(rotation).T @ [0, 0, 1]


def settle(diagram, plant, body, rotation, height, duration=None):
    """Drop the object 1 mm above a predicted rest and simulate it to rest.

    Returns (at_rest_near_prediction, tilt, settled rotation, settled height).
    """
    from pydrake.math import RigidTransform, RotationMatrix
    from pydrake.systems.analysis import Simulator
    simulator = Simulator(diagram)
    context = plant.GetMyMutableContextFromRoot(simulator.get_mutable_context())
    plant.SetFreeBodyPose(context, body, RigidTransform(RotationMatrix(rotation), [0, 0, height + 1e-3]))
    simulator.AdvanceTo(SETTLE_TIME if duration is None else duration)
    final = plant.EvalBodyPoseInWorld(context, body)
    velocity = plant.EvalBodySpatialVelocityInWorld(context, body)
    tilt = np.arccos(np.clip(body_up(rotation) @ body_up(final.rotation().matrix()), -1, 1))
    at_rest = (np.linalg.norm(velocity.rotational()) < REST_ANGULAR_SPEED
               and np.linalg.norm(velocity.translational()) < REST_LINEAR_SPEED)
    return (at_rest and tilt < MAX_SETTLE_TILT, tilt, final.rotation().matrix(),
            float(final.translation()[2]))


def solid_angle(triangles):
    """Solid angle subtended at the origin by each triangle (Van Oosterom)."""
    a, b, c = (triangles[:, k] for k in range(3))
    la, lb, lc = (np.linalg.norm(x, axis=1) for x in (a, b, c))
    numerator = np.abs(np.einsum("ij,ij->i", a, np.cross(b, c)))
    denominator = (la * lb * lc + np.einsum("ij,ij->i", a, b) * lc
                   + np.einsum("ij,ij->i", a, c) * lb + np.einsum("ij,ij->i", b, c) * la)
    return 2 * np.arctan2(numerator, denominator)


def candidate_rests(mesh):
    """Convex-hull facets that the center of mass (the origin) projects into.

    Each such facet is a static resting face. Its probability is its solid
    angle from the center of mass, normalized over the candidates: the share of
    random orientations that face the ground with it.
    """
    hull = mesh.convex_hull
    grouped = set(np.concatenate(hull.facets)) if len(hull.facets) else set()
    groups = [(faces, normal) for faces, normal in zip(hull.facets, hull.facets_normal)]
    groups += [([f], hull.face_normals[f]) for f in range(len(hull.faces)) if f not in grouped]
    candidates = []
    for faces, normal in groups:
        triangles = hull.vertices[hull.faces[faces]]
        offset = float(np.mean(triangles @ normal))
        point = offset * normal  # projection of the center of mass onto the face
        barycentric = trimesh.triangles.points_to_barycentric(
            triangles, np.repeat(point[None], len(triangles), axis=0))
        if not np.any(np.all(barycentric > 1e-3, axis=1)):
            continue
        weight = float(np.sum(solid_angle(triangles)))
        # Rotate the face's outward normal to world -z; the resting yaw is free.
        axis = np.cross(normal, [0, 0, -1])
        angle = np.arctan2(np.linalg.norm(axis), normal @ [0, 0, -1])
        if np.linalg.norm(axis) < 1e-12:
            axis = np.array([1.0, 0, 0])
        rotation = trimesh.transformations.rotation_matrix(angle, axis / np.linalg.norm(axis))[:3, :3]
        candidates.append((rotation, offset, weight))
    total = sum(weight for _, _, weight in candidates)
    return [(rotation, offset, weight / total) for rotation, offset, weight in candidates]


def stable_poses(mesh, sim_sdf):
    """Hull resting facets that come to rest nearby in a Drake drop test.

    The stored pose is where the simulation model settled, so goals rest
    exactly on the simulated geometry. Candidates that settle onto the same
    support are merged, adding their probabilities.
    """
    diagram, plant, body = build_drop_test(sim_sdf)
    hull = mesh.convex_hull.vertices
    poses = []
    for rotation, _, probability in sorted(candidate_rests(mesh), key=lambda x: -x[2]):
        if probability < MIN_POSE_PROBABILITY:
            break
        height = -np.min((hull @ rotation.T)[:, 2])
        ok, tilt, settled, settled_z = settle(diagram, plant, body, rotation, height)
        duplicate = next((p for p in poses if np.arccos(np.clip(
            body_up(p["rotation"]) @ body_up(settled), -1, 1)) < 0.05), None)
        verdict = "rejected" if not ok else ("merged" if duplicate else "stable")
        print(f"  pose p={probability:.3f} height={height:.4f}: {verdict} "
              f"(tilt {tilt:.3f} rad, rest z {settled_z:.4f})")
        if ok and duplicate:
            duplicate["probability"] += float(probability)
        elif ok:
            poses.append({"rotation": settled, "height": settled_z,
                          "probability": float(probability)})
    if not poses:
        raise RuntimeError("No stable resting pose survived the drop test")
    poses = sorted(poses, key=lambda p: -p["probability"])[:MAX_STABLE_POSES]
    total = sum(p["probability"] for p in poses)
    for p in poses:
        p["probability"] /= total
    return poses


def farthest_point_order(points, seeds, count):
    """Greedy farthest-point picks from points, given already chosen seeds."""
    chosen = list(seeds)
    distance = np.full(len(points), np.inf)
    for seed in chosen:
        distance = np.minimum(distance, np.linalg.norm(points - seed, axis=1))
    picks = []
    while len(chosen) < count and len(points):
        index = int(np.argmax(distance))
        if distance[index] < MIN_SPHERE_SEPARATION:
            break
        picks.append(points[index])
        chosen.append(points[index])
        distance = np.minimum(distance, np.linalg.norm(points - points[index], axis=1))
    return picks


def ground_spheres(mesh, poses):
    """Body-frame ground-contact sphere centers covering many resting poses.

    First, each stable pose's support polygon (its lowest hull vertices)
    contributes its spread-out corners, most probable poses first, so every
    stable pose rests on several spheres. Remaining slots are filled by
    farthest-point sampling of the hull, covering the tilted, transient poses
    of manipulation. Each center is inset by the radius along the hull's vertex
    normal, so the sphere surface reaches the hull vertex.
    """
    hull = mesh.convex_hull
    vertices, normals = hull.vertices, hull.vertex_normals
    chosen = []
    # Round-robin, most probable pose first: every pose's support polygon gets
    # SUPPORT_SPHERES_PER_POSE spread-out corners (spheres already on that
    # polygon count) before any pose gets more.
    for target in range(1, SUPPORT_SPHERES_PER_POSE + 2):
        for pose in poses:
            z = (vertices @ pose["rotation"].T)[:, 2]
            support = vertices[z < z.min() + SUPPORT_TOLERANCE]
            on_support = [c for c in chosen if (pose["rotation"] @ c)[2] < z.min() + SUPPORT_TOLERANCE]
            room = MAX_GROUND_SPHERES - len(chosen)
            need = min(target - len(on_support), room)
            if need > 0:
                chosen.extend(farthest_point_order(support, on_support, len(on_support) + need))
    chosen.extend(farthest_point_order(vertices, chosen, MAX_GROUND_SPHERES))
    lookup = {tuple(v): n for v, n in zip(vertices, normals)}
    return [np.asarray(v) - SPHERE_RADIUS * lookup[tuple(v)] for v in chosen]


def report_coverage(name, poses, spheres):
    spheres = np.asarray(spheres)
    for k, pose in enumerate(poses):
        z = (spheres @ pose["rotation"].T)[:, 2] - SPHERE_RADIUS
        touching = int(np.sum(z < -pose["height"] + 0.002))
        print(f"  {name} stable pose {k}: {touching} of {len(spheres)} ground spheres within 2 mm of the ground")


def write_controller_sdf(name, out_dir, pieces, spheres):
    parts = []
    for i, piece in enumerate(pieces):
        uri = Path(piece).name
        parts.append(f"""      <visual name="convex_{i}">
        <geometry><mesh><uri>{uri}</uri></mesh></geometry>
        <material><diffuse>0.3 0.3 0.3 1</diffuse></material>
      </visual>
      <collision name="convex_{i}_volume">
        <geometry>
          <mesh>
            <uri>{uri}</uri>
            <drake:declare_convex/>
          </mesh>
        </geometry>
        <drake:proximity_properties>
          <drake:mu_dynamic>{MU}</drake:mu_dynamic>
        </drake:proximity_properties>
      </collision>""")
    for k, center in enumerate(spheres):
        parts.append(f"""      <collision name="ground_contact_{k}">
        <pose>{center[0]:.6f} {center[1]:.6f} {center[2]:.6f} 0 0 0</pose>
        <geometry><sphere><radius>{SPHERE_RADIUS}</radius></sphere></geometry>
        <drake:proximity_properties>
          <drake:mu_dynamic>{MU}</drake:mu_dynamic>
        </drake:proximity_properties>
      </collision>""")
    body = "\n".join(parts)
    text = f"""<?xml version="1.0"?>
<!-- Autogenerated by examples/trifinger_LLM/anything/object_rewrite.py.
     C3 model of {name}: {len(pieces)} convex pieces (fingertip contacts) followed by
     {len(spheres)} ground-contact spheres. Mass and inertia are the jack C3 model's
     (urdf/jack_for_lcs.sdf), hard-coded for every object. -->
<sdf version="1.7" xmlns:drake="http://drake.mit.edu">
  <model name="{name}">
    <link name="{name}">
      <inertial>
        <pose>0 0 0 0 0 0</pose>
        <mass>{JACK_MASS}</mass>
        <inertia>
          <ixx>{JACK_INERTIA}</ixx>
          <iyy>{JACK_INERTIA}</iyy>
          <izz>{JACK_INERTIA}</izz>
          <ixy>0</ixy>
          <ixz>0</ixz>
          <iyz>0</iyz>
        </inertia>
      </inertial>
{body}
    </link>
  </model>
</sdf>
"""
    (out_dir / f"{name}_controller.sdf").write_text(text)


def side_goals(mesh, sim_sdf, poses, name):
    """Keep the physical rest catalogue, but permit only +/-body-Y side goals.

    An opposite-side rest can be missed by the default short drop tests. Check
    missing sides with an eight-second drop, using actual settled transforms.
    """
    # Bunny side rests lean about 28 degrees; exclude its diagonal/back rests.
    threshold = .9 if name == "elephant" else .8
    added = False
    for sign in (1, -1):
        if any(sign * body_up(p["rotation"])[1] > threshold for p in poses):
            continue
        candidates = sorted((c for c in candidate_rests(mesh)
                             if sign * body_up(c[0])[1] > threshold), key=lambda c: -c[2])
        diagram, plant, body = build_drop_test(sim_sdf)
        for rotation, _, probability in candidates:
            height = -np.min((mesh.convex_hull.vertices @ rotation.T)[:, 2])
            ok, _, settled, height = settle(diagram, plant, body, rotation, height, duration=8.)
            if ok and sign * body_up(settled)[1] > threshold:
                poses.append({"rotation": settled, "height": height,
                              "probability": float(probability)})
                added = True
                break
        else:
            raise RuntimeError(f"{name} side {sign:+d} did not settle into a verified side pose")
    # Preserve the original starting rest and both side poses if a future
    # regeneration finds more supports than the ground-sphere budget permits.
    while len(poses) > MAX_STABLE_POSES:
        removable = [i for i, p in enumerate(poses)
                     if i != 0 and abs(body_up(p["rotation"])[1]) <= threshold]
        if not removable:
            raise RuntimeError(f"Too many {name} supports for the ground-sphere budget")
        del poses[min(removable, key=lambda i: poses[i]["probability"])]
    if added:
        total = sum(p["probability"] for p in poses)
        for pose in poses:
            pose["probability"] /= total
    indices = [max(range(len(poses)), key=lambda i: sign * body_up(poses[i]["rotation"])[1])
               for sign in (1, -1)]
    return poses, indices, added


SIDE_GOAL_OBJECTS = {"rubber_duck", "bunny", "elephant"}
NON_YAW_GOAL_OBJECTS = {"rubber_duck", "bunny", "binoculars"}


def non_yaw_goal_indices(poses):
    """World yaw preserves body-frame up; exclude the initial support tilt."""
    initial_up = body_up(poses[0]["rotation"])
    indices = [i for i, pose in enumerate(poses)
               if np.linalg.norm(body_up(pose["rotation"]) - initial_up) >= 2 * np.sin(.1 / 2)]
    if not indices:
        raise RuntimeError("No stable goal requires changing the initial support tilt")
    return indices


def ensure_non_yaw_goal_policy(name):
    """Keep cached catalogues and the query client's fallback goal consistent."""
    path = URDF / name / f"{name}_stable_poses.yaml"
    data = load_yaml(path)
    poses = [{"rotation": rotation_from_wxyz(q)} for q in data["orientations"]]
    indices = non_yaw_goal_indices(poses)
    if list(data.get("goal_pose_indices", [])) != indices:
        data["goal_pose_indices"] = flow(indices)
        save_yaml(path, data)


def ensure_side_goal_policy(name):
    """Apply the goal restriction even when reusing already generated models."""
    out_dir = URDF / name
    path = out_dir / f"{name}_stable_poses.yaml"
    data = load_yaml(path)
    poses = [{"rotation": rotation_from_wxyz(q), "height": float(h), "probability": float(p)}
             for q, h, p in zip(data["orientations"], data["heights"], data["probabilities"])]
    mesh = trimesh.load(out_dir / f"{name}.obj", force="mesh")
    poses, indices, added = side_goals(mesh, out_dir / f"{name}.sdf", poses, name)
    if added or list(data.get("goal_pose_indices", [])) != indices:
        write_stable_poses(path, name, poses, indices)
    if added:
        spheres = ground_spheres(mesh, poses)
        report_coverage(name, poses, spheres)
        write_controller_sdf(name, out_dir, convex_pieces(out_dir, name), spheres)


def write_stable_poses(path, name, poses, goal_pose_indices=None):
    lines = [
        f"# Autogenerated by examples/trifinger_LLM/anything/object_rewrite.py for {name}.",
        "# Stable resting orientations [w,x,y,z] (any world yaw is also stable), the",
        "# object-origin height above the ground when resting in each, and each pose's",
        "# normalized catalogue weight. Poses are verified by Drake drop tests.",
        "orientations: [" + ", ".join(
            "[" + ", ".join(f"{v:.12g}" for v in quaternion_wxyz(p["rotation"])) + "]" for p in poses) + "]",
        "heights: [" + ", ".join(f"{p['height']:.12g}" for p in poses) + "]",
        "probabilities: [" + ", ".join(f"{p['probability']:.6g}" for p in poses) + "]",
    ]
    if goal_pose_indices is not None:
        lines += ["# Only these catalogue entries are final goals, with arbitrary world yaw.",
                  "goal_pose_indices: [" + ", ".join(str(i) for i in goal_pose_indices) + "]"]
    Path(path).write_text("\n".join(lines) + "\n")


def artifacts(name):
    out_dir = URDF / name
    return [out_dir / f"{name}.obj", out_dir / f"{name}.sdf", out_dir / f"{name}_controller.sdf",
            out_dir / f"{name}_stable_poses.yaml"]


def process_object(name, force=False):
    out_dir = URDF / name
    if not force and all(p.is_file() for p in artifacts(name)):
        print(f"{name}: models exist (use --force to regenerate)")
        return
    print(f"Generating {name}")
    out_dir.mkdir(parents=True, exist_ok=True)
    obj = prepare_mesh(name, out_dir)
    obj_to_drake_sdf(str(obj), str(out_dir), max_hulls=NUM_HULLS, volume_shrinkage=VOLUME_FILL)
    pieces = convex_pieces(out_dir, name)
    if len(pieces) != NUM_HULLS:
        print(f"[warn] {name}: VHACD returned {len(pieces)} convex pieces")
    mesh = trimesh.load(obj, force="mesh")
    poses = stable_poses(mesh, out_dir / f"{name}.sdf")
    goal_indices = None
    if name in SIDE_GOAL_OBJECTS:
        poses, goal_indices, _ = side_goals(mesh, out_dir / f"{name}.sdf", poses, name)
    elif name in NON_YAW_GOAL_OBJECTS:
        goal_indices = non_yaw_goal_indices(poses)
    spheres = ground_spheres(mesh, poses)
    report_coverage(name, poses, spheres)
    write_controller_sdf(name, out_dir, pieces, spheres)
    write_stable_poses(out_dir / f"{name}_stable_poses.yaml", name, poses, goal_indices)
    print(f"{name}: {len(pieces)} convex pieces, {len(spheres)} ground spheres, {len(poses)} stable poses")


def select_object(name):
    """Point every task parameter file at NAME."""
    if name in SIDE_GOAL_OBJECTS:
        ensure_side_goal_policy(name)
    elif name in NON_YAW_GOAL_OBJECTS:
        ensure_non_yaw_goal_policy(name)
    out_dir = URDF / name
    sim_sdf, controller_sdf = rel(out_dir / f"{name}.sdf"), rel(out_dir / f"{name}_controller.sdf")
    stable = load_yaml(out_dir / f"{name}_stable_poses.yaml")
    q0 = [float(v) for v in stable["orientations"][0]]
    h0 = float(stable["heights"][0])
    # Start in the most probable resting pose, centered between the fingers.
    controller_path = PARAMS / "sampling_c3_controller_params.yaml"
    controller = load_yaml(controller_path)
    controller["object_models"] = flow([controller_sdf])
    controller["base_names"] = flow([name])
    save_yaml(controller_path, controller)
    sim = load_yaml(PARAMS / "sim_params.yaml")
    sim["object_models"] = flow([sim_sdf])
    sim["q_init_objects"] = flow([flow(q0 + [0.0, 0.0, h0])])
    save_yaml(PARAMS / "sim_params.yaml", sim)
    vis = load_yaml(PARAMS / "vis_params.yaml")
    vis["object_vis_models"] = flow([sim_sdf])
    save_yaml(PARAMS / "vis_params.yaml", vis)
    # The fixed target is only the query client's fallback before the
    # controller publishes its random final goal: an allowed rest yawed 180 degrees.
    fallback_index = stable.get("goal_pose_indices", [0])[0]
    fallback_height = float(stable["heights"][fallback_index])
    yawed = rotation_from_wxyz([0, 0, 0, 1]) @ rotation_from_wxyz(stable["orientations"][fallback_index])
    goal = load_yaml(PARAMS / "goal_params.yaml")
    goal["resting_object_heights"] = flow([fallback_height])
    goal["fixed_target_positions"] = flow([flow([0.0, 0.0, fallback_height])])
    goal["fixed_target_orientations"] = flow([flow([float(v) for v in quaternion_wxyz(yawed)])])
    save_yaml(PARAMS / "goal_params.yaml", goal)
    shutil.copyfile(out_dir / f"{name}_stable_poses.yaml", PARAMS / "stable_poses.yaml")
    print(f"Selected {name}: start WXYZ {np.round(q0, 4).tolist()} at height {h0:.4f} m")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--object", help="object to select (default: base_names[0] in the controller parameters)")
    parser.add_argument("--all", action="store_true", help="generate models for every urdf/*.obj")
    parser.add_argument("--force", action="store_true", help="regenerate existing models")
    args = parser.parse_args()
    names = load_yaml(PARAMS / "sampling_c3_controller_params.yaml")["base_names"]
    if args.object is None and len(names) != 1:
        raise ValueError("The trifinger anything task manipulates exactly one object")
    name = args.object or names[0]
    generate = sorted(path.stem for path in URDF.glob("*.obj")) if args.all else []
    for each in generate + ([] if name in generate else [name]):
        process_object(each, args.force)
    select_object(name)


if __name__ == "__main__":
    main()
