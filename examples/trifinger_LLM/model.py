"""Reference URDF kinematics and per-finger workspace/proposal validation."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent
REPO = ROOT.parents[1]
TIPS = ("fingertip_1", "fingertip_2", "fingertip_3")
TASKS = ("yaw_180", "pivot", "jack", "anything")
# urdf/jack.sdf: three capsules along the body axes (sampling_c3's jack at 2/3 size).
JACK_HALF_LENGTH, JACK_RADIUS = .0625 * 2 / 3, .025 * 2 / 3


def task_root(task="yaw_180"):
    if task not in TASKS:
        raise ValueError(f"Unknown Trifinger task: {task}")
    return ROOT / task


def parameters(name, task="yaw_180"):
    return yaml.safe_load((task_root(task) / "parameters" / name).read_text())


def support_height(quaternion):
    """Ground-supported center height, including the SDF's 1 mm corner pads."""
    from pydrake.common.eigen_geometry import Quaternion
    from pydrake.math import RotationMatrix
    q = np.asarray(quaternion, dtype=float)
    rotation = RotationMatrix(Quaternion(q / np.linalg.norm(q))).matrix()
    return .05 * np.abs(rotation[2]).sum() + .002


def jack_support_height(quaternion):
    """Ground-supported jack center height: the lowest capsule end touches z=0."""
    from pydrake.common.eigen_geometry import Quaternion
    from pydrake.math import RotationMatrix
    q = np.asarray(quaternion, dtype=float)
    rotation = RotationMatrix(Quaternion(q / np.linalg.norm(q))).matrix()
    return JACK_HALF_LENGTH * np.abs(rotation[2]).max() + JACK_RADIUS


def rotation_matrix(quaternion, name="Object"):
    from pydrake.common.eigen_geometry import Quaternion
    from pydrake.math import RotationMatrix
    q = np.asarray(quaternion, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all():
        raise ValueError(f"{name} quaternion must contain four finite WXYZ values")
    norm = np.linalg.norm(q)
    if norm <= 1e-12:
        raise ValueError(f"{name} quaternion must have nonzero norm")
    return RotationMatrix(Quaternion(q / norm)).matrix()


def closest_points_on_triangles(p, a, b, c):
    """Closest points to p (..., 3) on triangles a, b, c (T, 3); returns (..., T, 3)."""
    p = p[..., None, :]
    ab, ac, ap = b - a, c - a, p - a
    d1, d2 = np.sum(ab * ap, -1), np.sum(ac * ap, -1)
    bp = p - b
    d3, d4 = np.sum(ab * bp, -1), np.sum(ac * bp, -1)
    cp = p - c
    d5, d6 = np.sum(ab * cp, -1), np.sum(ac * cp, -1)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    denominator = va + vb + vc
    denominator = np.where(np.abs(denominator) < 1e-30, 1e-30, denominator)
    v, w = vb / denominator, vc / denominator
    result = a + ab * v[..., None] + ac * w[..., None]  # interior
    # Edge and vertex regions (Ericson, Real-Time Collision Detection 5.1.5).
    def where(mask, value):
        nonlocal result
        result = np.where(mask[..., None], value, result)
    t = d1 / np.where(np.abs(d1 - d3) < 1e-30, 1e-30, d1 - d3)
    where((vc <= 0) & (d1 >= 0) & (d3 <= 0), a + ab * t[..., None])
    t = d2 / np.where(np.abs(d2 - d6) < 1e-30, 1e-30, d2 - d6)
    where((vb <= 0) & (d2 >= 0) & (d6 <= 0), a + ac * t[..., None])
    t = (d4 - d3) / np.where(np.abs((d4 - d3) + (d5 - d6)) < 1e-30, 1e-30, (d4 - d3) + (d5 - d6))
    where((va <= 0) & (d4 - d3 >= 0) & (d5 - d6 >= 0), b + (c - b) * t[..., None])
    where((d6 >= 0) & (d5 <= d6), np.broadcast_to(c, result.shape))
    where((d3 >= 0) & (d4 <= d3), np.broadcast_to(b, result.shape))
    where((d1 <= 0) & (d2 <= 0), np.broadcast_to(a, result.shape))
    return result


class ObjectGeometry:
    """The anything task's object: the union of the convex collision pieces in its SDF."""

    def __init__(self, sdf_path):
        sdf_path = Path(sdf_path)
        self.pieces = []
        for collision in ET.parse(sdf_path).getroot().iter("collision"):
            uri = collision.find("geometry/mesh/uri")
            if uri is None:
                continue
            vertices, faces = [], []
            for line in (sdf_path.parent / uri.text.strip()).read_text().splitlines():
                parts = line.split()
                if parts[:1] == ["v"]:
                    vertices.append([float(x) for x in parts[1:4]])
                elif parts[:1] == ["f"]:
                    faces.append([int(x.split("/")[0]) - 1 for x in parts[1:4]])
            vertices, triangles = np.asarray(vertices), np.asarray(vertices)[np.asarray(faces)]
            normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
            normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-30)
            # Orient each face plane outward from the convex piece's centroid.
            offsets = np.sum(normals * triangles[:, 0], axis=1)
            flip = normals @ vertices.mean(axis=0) > offsets
            normals[flip] *= -1
            offsets[flip] *= -1
            self.pieces.append((vertices, triangles, normals, offsets))
        if not self.pieces:
            raise ValueError(f"No convex collision meshes in {sdf_path}")
        self.vertices = np.vstack([piece[0] for piece in self.pieces])

    def distance(self, points, quaternion, center):
        """Signed distance from points to the oriented object (exact outside, negative inside)."""
        rotation = rotation_matrix(quaternion)
        local = (np.asarray(points, dtype=float) - center) @ rotation
        distances = []
        for _, triangles, normals, offsets in self.pieces:
            closest = closest_points_on_triangles(local, triangles[:, 0], triangles[:, 1], triangles[:, 2])
            outside = np.min(np.linalg.norm(closest - local[..., None, :], axis=-1), axis=-1)
            inside = np.max(local @ normals.T - offsets, axis=-1)
            distances.append(np.where(inside > 0, outside, inside))
        return np.min(distances, axis=0)

    def support_height(self, quaternion):
        """Ground-supported origin height: the lowest collision vertex touches z=0."""
        return -np.min((self.vertices @ rotation_matrix(quaternion).T)[:, 2])


class RobotModel:
    def __init__(self, task="yaw_180"):
        self.task = task
        from pydrake.multibody.plant import MultibodyPlant
        from pydrake.multibody.parsing import Parser
        from pydrake.math import RigidTransform
        self.plant = MultibodyPlant(0.)
        parser = Parser(self.plant)
        parser.package_map().Add("robot_properties_fingers",
                                str(REPO / "examples/trifinger/robot_properties_fingers"))
        parser.AddModels(str(ROOT / "urdf/trifinger.urdf"))
        parser.AddModels(str(ROOT / "urdf/fingertips.sdf"))
        self.plant.WeldFrames(self.plant.world_frame(), self.plant.GetFrameByName("base_link"))
        for link, tip in zip(("finger_tip_link_0", "finger_tip_link_120", "finger_tip_link_240"), TIPS):
            self.plant.WeldFrames(self.plant.GetFrameByName(link), self.plant.GetFrameByName(tip), RigidTransform())
        self.plant.Finalize()
        self.context = self.plant.CreateDefaultContext()
        self.initial_q = np.asarray(parameters("sim_params.yaml", task)["q_init_franka"])
        self.initial = self.positions(self.initial_q)
        config = parameters("task_params.yaml", task)
        self.lower = self.initial + np.asarray(config["lower_offsets"]).reshape(3, 3)
        self.upper = self.initial + np.asarray(config["upper_offsets"]).reshape(3, 3)
        self.sample_lower = self.lower + .003
        self.sample_upper = self.upper - .003
        self.object = (ObjectGeometry(REPO / parameters("sim_params.yaml", task)["object_models"][0])
                       if task == "anything" else None)

    def positions(self, q):
        self.plant.SetPositions(self.context, q)
        return np.asarray([self.plant.EvalBodyPoseInWorld(
            self.context, self.plant.GetBodyByName(tip)).translation() for tip in TIPS])

    def check_workspace(self, positions):
        p = np.asarray(positions, dtype=float).reshape(-1, 3, 3)
        if not np.isfinite(p).all():
            raise ValueError("Every fingertip coordinate must be finite")
        invalid = np.argwhere((p < self.sample_lower) | (p > self.sample_upper))
        if len(invalid):
            knot, finger, axis = invalid[0]
            raise ValueError(
                f"Workspace violation: {TIPS[finger]} {'xyz'[axis]}={p[knot, finger, axis]:.10g} "
                f"must be in [{self.sample_lower[finger, axis]:.10g}, "
                f"{self.sample_upper[finger, axis]:.10g}] m, including the 0.003 m sample margin")

    def solve_ik(self, positions, seed=None):
        from pydrake.multibody.inverse_kinematics import InverseKinematics
        from pydrake.solvers import Solve
        target = np.asarray(positions).reshape(3, 3)
        self.check_workspace(target)
        ik = InverseKinematics(self.plant)
        q = ik.q()
        for tip, p in zip(TIPS, target):
            ik.AddPositionConstraint(self.plant.GetFrameByName(tip), np.zeros(3),
                                     self.plant.world_frame(), p - .0002, p + .0002)
        seed = self.initial_q if seed is None else np.asarray(seed)
        ik.prog().AddQuadraticErrorCost(np.eye(9), seed, q)
        ik.prog().SetInitialGuess(q, seed)
        result = Solve(ik.prog())
        if not result.is_success():
            raise ValueError("Simultaneous fingertip targets violate articulated joint reachability")
        return result.GetSolution(q)


def cube_distance(points, quaternion, center):
    """Signed distance to the oriented 0.1 m cube's solid surface."""
    from pydrake.common.eigen_geometry import Quaternion
    from pydrake.math import RotationMatrix
    quaternion = np.asarray(quaternion, dtype=float)
    if quaternion.shape != (4,) or not np.isfinite(quaternion).all():
        raise ValueError("Cube quaternion must contain four finite WXYZ values")
    norm = np.linalg.norm(quaternion)
    if norm <= 1e-12:
        raise ValueError("Cube quaternion must have nonzero norm")
    rotation = RotationMatrix(Quaternion(quaternion / norm)).matrix()
    local = (np.asarray(points) - center) @ rotation
    delta = np.abs(local) - .05
    return np.linalg.norm(np.maximum(delta, 0), axis=-1) + np.minimum(np.max(delta, axis=-1), 0)


def jack_distance(points, quaternion, center):
    """Signed distance to the oriented jack: the union of its three capsules."""
    from pydrake.common.eigen_geometry import Quaternion
    from pydrake.math import RotationMatrix
    quaternion = np.asarray(quaternion, dtype=float)
    if quaternion.shape != (4,) or not np.isfinite(quaternion).all():
        raise ValueError("Jack quaternion must contain four finite WXYZ values")
    norm = np.linalg.norm(quaternion)
    if norm <= 1e-12:
        raise ValueError("Jack quaternion must have nonzero norm")
    rotation = RotationMatrix(Quaternion(quaternion / norm)).matrix()
    local = (np.asarray(points) - center) @ rotation
    axes = []
    for axis in range(3):
        closest = np.zeros_like(local)
        closest[..., axis] = np.clip(local[..., axis], -JACK_HALF_LENGTH, JACK_HALF_LENGTH)
        axes.append(np.linalg.norm(local - closest, axis=-1))
    return np.min(axes, axis=0) - JACK_RADIUS


def sample_clearance(task):
    """Minimum sample center-to-object-surface distance (m), as in the task's prompts.

    The fingertip radius is 0.01 m, so the jack's and generated objects' 0.013 m
    leaves a 3 mm surface gap and the cubes' 0.015 m leaves 5 mm.
    """
    return .013 if task in ("jack", "anything") else .015


def validate_proposal(parsed, model, actual=None):
    samples = np.asarray(parsed["samples_xyz"], dtype=float).reshape(3, 3)
    model.check_workspace(samples)
    q = np.asarray(parsed["objects_quat"], dtype=float)
    p = np.asarray(parsed["objects_pos"], dtype=float)
    if q.shape != (1, 4) or p.shape != (1, 3) or not np.isfinite(q).all() or not np.isfinite(p).all():
        raise ValueError("Exactly one finite object pose is required")
    q_norm = np.linalg.norm(q[0])
    if q_norm <= 1e-12:
        raise ValueError("Cube quaternion must have nonzero norm")
    # Normalize every returned goal before it reaches LCM or later geometry
    # checks. LCM state quaternions can also drift slightly during simulation.
    q[0] /= q_norm
    parsed["objects_quat"] = q.tolist()
    objects = (actual or {}).get("objects", [])
    initial = parameters("sim_params.yaml", model.task)["q_init_objects"][0]
    pose = objects[0] if objects else {"quaternion_wxyz": initial[:4], "position_xyz": initial[4:]}
    if model.task == "jack":
        name, distance_to_object = "jack", jack_distance
    elif model.task == "anything":
        name, distance_to_object = "object", model.object.distance
    else:
        name, distance_to_object = "cube", cube_distance
    clearance = sample_clearance(model.task)
    if np.any(distance_to_object(samples, pose["quaternion_wxyz"], pose["position_xyz"]) < clearance - 1e-6):
        raise ValueError(f"Every sample center must be at least {clearance:.3f} m from the {name} surface (measured from the fingertip center)")
    for a in range(3):
        for b in range(a):
            if np.linalg.norm(samples[a] - samples[b]) < .022:
                raise ValueError("Fingertip samples overlap")
    model.solve_ik(samples)
    # Match TrifingerLlmController::Reposition's frozen bisector waypoints.
    current = np.asarray((actual or {}).get("ee_positions", model.initial)).reshape(3, 3)
    outward = .5 * (current + samples)
    center = np.asarray(pose["position_xyz"])
    distance = parameters("radial_reposition_params.yaml", model.task)["outward_distance"]
    for finger in range(3):
        segment = samples[finger, :2] - current[finger, :2]
        if np.linalg.norm(segment) > 1e-9:
            direction = np.array([-segment[1], segment[0]]) / np.linalg.norm(segment)
            if direction @ (center[:2] - outward[finger, :2]) > 0:
                direction = -direction
        else:
            direction = current[finger, :2] - center[:2]
            if np.linalg.norm(direction) < 1e-9:
                direction = model.initial[finger, :2].copy()
            direction = direction / np.linalg.norm(direction)
        outward[finger, :2] += distance * direction
    # The planner clamps every OSC reference, waypoints included, to the workspace.
    outward = np.clip(outward, model.lower, model.upper)
    for phase, start, end in (("current-to-bisector", current, outward),
                              ("bisector-to-sample", outward, samples)):
        for t in np.linspace(0, 1, 51):
            points = (1-t)*start+t*end
            # Permit contact during repositioning; reject only when the
            # fingertip center is less than 3 mm from the object surface.
            clearances = distance_to_object(points, pose["quaternion_wxyz"], pose["position_xyz"])
            if np.any(clearances < .003):
                finger = int(np.argmin(clearances))
                raise ValueError(
                    f"Repositioning path intersects the {name}: {TIPS[finger]}, "
                    f"{phase}, fraction={t:.2f}, center-to-surface distance="
                    f"{clearances[finger]:.6f} m < 0.003 m; "
                    f"fingertip={points[finger].tolist()}, "
                    f"{name} position={center.tolist()}, "
                    f"{name} WXYZ={pose['quaternion_wxyz']}")
            if any(np.linalg.norm(points[a]-points[b]) < .02 for a in range(3) for b in range(a)):
                raise ValueError("Repositioning paths collide with another fingertip")
    if model.task == "yaw_180":
        if np.linalg.norm(q[0, 1:3]) > .001 or abs(p[0, 2]-.052) > .003:
            raise ValueError("Yaw subgoals must leave the cube resting flat on the ground")
    elif model.task == "jack":
        if abs(p[0, 2] - jack_support_height(q[0])) > .003:
            raise ValueError("Jack subgoal height must rest its lowest capsule end on the ground")
    elif model.task == "anything":
        height = model.object.support_height(q[0])
        if abs(p[0, 2] - height) > .003:
            raise ValueError(f"Object subgoal height must rest its lowest collision point on the ground: "
                             f"center z={height:.4f} m for this orientation")
    elif abs(p[0, 2] - support_height(q[0])) > .003:
        raise ValueError("Pivot subgoal height must support the oriented cube above the ground")
    return parsed
