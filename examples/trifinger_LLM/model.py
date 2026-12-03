"""Reference URDF kinematics and per-finger workspace/proposal validation."""
from collections import deque
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent
REPO = ROOT.parents[1]
TIPS = ("fingertip_1", "fingertip_2", "fingertip_3")
# Elbow-out kinematics (trifinger_utils.h): |tip - shoulder| = 0.32 cos(knee / 2)
# for the middle-to-lower joint (closest to the tip). A negative knee points
# that joint away from the workspace center, and it can only change sign by
# straightening the finger, so IK keeps knee <= KNEE_LIMIT and reposition
# corners stay within ELBOW_OUT_REACH of the shoulder.
KNEE_LIMIT = -0.2
ELBOW_OUT_REACH = .32 * np.cos(KNEE_LIMIT / 2)
KNEE_JOINTS = tuple(f"finger_middle_to_lower_joint_{s}" for s in (0, 120, 240))


def finger_shoulder(finger):
    """World shoulder of a finger (urdf/trifinger.urdf), as FingerShoulder."""
    angle = np.pi / 2 - finger * 2 * np.pi / 3
    return np.array([.04 * np.cos(angle), .04 * np.sin(angle), .29])


def _offset_within_reach(point, direction, shoulder, reach=ELBOW_OUT_REACH):
    """Largest s >= 0 keeping point + s*direction (XY) within reach; 0 if out."""
    r = np.asarray(point, dtype=float) - shoulder
    b = direction @ r[:2]
    c = r @ r - reach * reach
    if c > 0:
        return 0.
    return -b + np.sqrt(b * b - c)


def elbow_out_knee(finger, tips):
    """Knee centers (n x 3) for fingertips `tips` (n x 3), as ElbowOutKnee."""
    tips = np.atleast_2d(np.asarray(tips, dtype=float))
    shoulder = finger_shoulder(finger)
    angle = np.pi / 2 - finger * 2 * np.pi / 3
    radial = np.array([np.cos(angle), np.sin(angle), 0.])
    reach = tips - shoulder
    length = np.linalg.norm(reach, axis=1, keepdims=True)
    along = reach / length
    outward = radial - (along @ radial)[:, None] * along
    norm = np.linalg.norm(outward, axis=1, keepdims=True)
    outward = np.where(norm < 1e-9, np.array([0., 0., 1.]), outward / np.maximum(norm, 1e-300))
    height = np.sqrt(np.maximum(0., .16 ** 2 - length ** 2 / 4))
    return shoulder + reach / 2 + height * outward


# Lower link ("stalk") convex hull about the knee-to-tip axis, as
# trifinger_utils.cc: capsule i spans [STALK_BREAKS[i], STALK_BREAKS[i+1]]
# (0 at the knee, 1 at the tip) with radius STALK_RADII[i].
STALK_BREAKS = np.array([-.013 / .16, .4, .7, .88, 1.])
STALK_RADII = np.array([.0184, .015, .0123, .0107])
STALK_STEP = .002


def _stalks(finger, tips):
    """Stalk breakpoints (n x 5 x 3) for fingertips (n x 3)."""
    tips = np.atleast_2d(np.asarray(tips, dtype=float))
    knees = elbow_out_knee(finger, tips)
    return knees[:, None] + STALK_BREAKS[None, :, None] * (tips - knees)[:, None]


def _segment_distance(p1, q1, p2, q2):
    """Closest distance between broadcast segment arrays (..., 3)."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a = np.einsum("...i,...i", d1, d1)
    e = np.einsum("...i,...i", d2, d2)
    f = np.einsum("...i,...i", d2, r)
    c = np.einsum("...i,...i", d1, r)
    b = np.einsum("...i,...i", d1, d2)
    a, e, f, c, b = np.broadcast_arrays(a, e, f, c, b)
    eps = 1e-14
    safe_a, safe_e = np.where(a > eps, a, 1.), np.where(e > eps, e, 1.)
    denominator = a * e - b * b
    s = np.where(denominator > 0,
                 np.clip((b * f - c * e) / np.where(denominator > 0, denominator, 1.), 0, 1), 0.)
    t = (b * s + f) / safe_e
    s = np.where(t < 0, np.clip(-c / safe_a, 0, 1), np.where(t > 1, np.clip((b - c) / safe_a, 0, 1), s))
    t = np.clip(t, 0, 1)
    # Degenerate segments.
    s = np.where(a <= eps, 0., np.where(e <= eps, np.clip(-c / safe_a, 0, 1), s))
    t = np.where(e <= eps, 0., np.where(a <= eps, np.clip(f / safe_e, 0, 1), t))
    residual = p1 + s[..., None] * d1 - p2 - t[..., None] * d2
    return np.linalg.norm(residual, axis=-1)


def _stalk_clearance(a, b):
    """All-pairs capsule-model clearance (na x nb) between stalk arrays."""
    a, b = a[:, None, :, None], b[None, :, None, :]
    distance = _segment_distance(a[..., :-1, :, :], a[..., 1:, :, :],
                                 b[..., :-1, :], b[..., 1:, :])
    return (distance - STALK_RADII[:, None] - STALK_RADII[None, :]).min(axis=(-2, -1))


def stalk_clearance(finger_a, tip_a, finger_b, tip_b):
    """Lower-link surface clearance (m) of two fingers, as StalkClearance."""
    return float(_stalk_clearance(_stalks(finger_a, tip_a), _stalks(finger_b, tip_b))[0, 0])


def _stalk_sweep(finger, start, end):
    start, end = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
    steps = int(np.ceil(np.linalg.norm(end - start) / STALK_STEP))
    fractions = np.linspace(0, 1, steps + 1) if steps else np.zeros(1)
    return _stalks(finger, start + fractions[:, None] * (end - start))


def _stalk_sweeps_clear(a, b, floor):
    """Whether every stalk pair across two sweeps keeps at least `floor`."""
    axis = _segment_distance(a[:, None, 0], a[:, None, -1], b[None, :, 0], b[None, :, -1])
    close = np.argwhere(axis - 2 * STALK_RADII[0] < floor)
    if not len(close):
        return True
    rows, columns = np.unique(close[:, 0]), np.unique(close[:, 1])
    clearance = _stalk_clearance(a[rows], b[columns])
    mask = np.zeros((len(a), len(b)), dtype=bool)
    mask[close[:, 0], close[:, 1]] = True
    return bool(np.all(clearance[mask[np.ix_(rows, columns)]] >= floor))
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
        # Elbow out: the knee (joint closest to the tip) stays bent outward.
        for name in KNEE_JOINTS:
            index = self.plant.GetJointByName(name).position_start()
            ik.prog().AddBoundingBoxConstraint(
                self.plant.GetPositionLowerLimits()[index], KNEE_LIMIT, q[index])
        ik.prog().AddQuadraticErrorCost(np.eye(9), seed, q)
        ik.prog().SetInitialGuess(q, seed)
        result = Solve(ik.prog())
        if not result.is_success():
            raise ValueError(
                "Simultaneous fingertip targets violate articulated joint reachability "
                f"with each finger's elbow (the joint closest to the tip) bent away "
                f"from the workspace center: each fingertip must stay within "
                f"{ELBOW_OUT_REACH:.4f} m of its shoulder (" + ", ".join(
                    f"{tip} {np.round(finger_shoulder(i), 4).tolist()}"
                    for i, tip in enumerate(TIPS)) + ")")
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


def reposition_knots(current, samples, object_position, task, initial):
    """The two knots (3x3 each) of TrifingerLlmController's rectangular path.

    Each finger's current-to-sample segment is translated in XY by
    outward_distance along its perpendicular, on the side of the segment's
    line away from the object center (the left side if the center is on the
    line); the knots are its translated endpoints. The finger moves out to
    knot 0, along the translated segment to knot 1, then in to the sample.
    The offset is shortened (to zero at the least) where the full offset would
    take a knot beyond ELBOW_OUT_REACH of the finger's shoulder.
    """
    current = np.asarray(current, dtype=float).reshape(3, 3)
    samples = np.asarray(samples, dtype=float).reshape(3, 3)
    center = np.asarray(object_position, dtype=float)[:2]
    distance = parameters("radial_reposition_params.yaml", task)["outward_distance"]
    first, second = current.copy(), samples.copy()
    for finger in range(3):
        segment = samples[finger, :2] - current[finger, :2]
        if np.linalg.norm(segment) > 1e-9:
            direction = np.array([-segment[1], segment[0]]) / np.linalg.norm(segment)
            if direction @ (center - current[finger, :2]) > 0:
                direction = -direction
        else:
            direction = current[finger, :2] - center
            if np.linalg.norm(direction) < 1e-9:
                direction = np.asarray(initial, dtype=float).reshape(3, 3)[finger, :2].copy()
            direction = direction / np.linalg.norm(direction)
        shoulder = finger_shoulder(finger)
        offset = min(distance,
                     _offset_within_reach(current[finger], direction, shoulder),
                     _offset_within_reach(samples[finger], direction, shoulder))
        first[finger, :2] += offset * direction
        second[finger, :2] += offset * direction
    return first, second


def _sweeps_clear(a, b, c, d):
    """Check minimum separation over independently timed segments in 3D."""
    def point_segment_sq(point, start, end):
        delta = end - start
        length_sq = delta @ delta
        t = np.clip((point - start) @ delta / length_sq, 0, 1) if length_sq else 0
        residual = point - start - t * delta
        return residual @ residual

    limit_sq = .02 ** 2
    if min(point_segment_sq(a, c, d), point_segment_sq(b, c, d),
           point_segment_sq(c, a, b), point_segment_sq(d, a, b)) < limit_sq:
        return False
    u, v = b - a, d - c
    normal = np.cross(u, v)
    denominator = normal @ normal
    if not denominator:
        return True
    t = np.cross(c - a, v) @ normal / denominator
    w = np.cross(c - a, u) @ normal / denominator
    if not (0 <= t <= 1 and 0 <= w <= 1):
        return True
    residual = a + t * u - c - w * v
    return residual @ residual >= limit_sq


def has_reposition_schedule(path):
    """Match the controller's search over each finger's four path corners.

    Like ScheduleReposition, every finger pair keeps 0.02 m fingertip-center
    separation and nonnegative stalk (lower link) clearance throughout each
    batch; a pair whose stalks overlap at the start may not overlap further.
    """
    path = [np.asarray(corner, dtype=float).reshape(3, 3) for corner in path]
    sweeps = {}

    def sweep(finger, start, end):
        key = (finger, start, end)
        if key not in sweeps:
            sweeps[key] = _stalk_sweep(finger, path[start][finger], path[end][finger])
        return sweeps[key]

    floor = {(i, j): min(0., float(_stalk_clearance(sweep(i, 0, 0), sweep(j, 0, 0))[0, 0]) - 1e-9)
             for i in range(3) for j in range(i)}
    stalks_clear = {}

    def pair_clear(i, j, current, target):
        if not _sweeps_clear(path[current[i]][i], path[target[i]][i],
                             path[current[j]][j], path[target[j]][j]):
            return False
        key = (i, j, current[i], target[i], current[j], target[j])
        if key not in stalks_clear:
            stalks_clear[key] = _stalk_sweeps_clear(
                sweep(i, current[i], target[i]), sweep(j, current[j], target[j]), floor[(i, j)])
        return stalks_clear[key]

    start, finish = (0, 0, 0), (3, 3, 3)
    pending = deque([start])
    seen = {start}
    while pending:
        current = pending.popleft()
        for mask in (7, 3, 5, 6, 1, 2, 4):
            target = tuple(step + ((mask >> i) & 1) for i, step in enumerate(current))
            if max(target) > 3 or target in seen:
                continue
            if all(pair_clear(i, j, current, target) for i in range(3) for j in range(i)):
                if target == finish:
                    return True
                seen.add(target)
                pending.append(target)
    return False


def validate_proposal(parsed, model, actual=None, allow_airborne=False):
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
    # Match TrifingerLlmController::Reposition's frozen rectangular path.
    current = np.asarray((actual or {}).get("ee_positions", model.initial)).reshape(3, 3)
    knots = reposition_knots(current, samples, pose["position_xyz"], model.task, model.initial)
    center = np.asarray(pose["position_xyz"])
    # Object clearance depends on each finger's geometric path, regardless of timing.
    # Reposition knots bypass the manipulation box, matching execution.
    for phase, start, end in (("current-to-offset", current, knots[0]),
                              ("offset-segment", knots[0], knots[1]),
                              ("offset-to-sample", knots[1], samples)):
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
    if not has_reposition_schedule((current, *knots, samples)):
        raise ValueError("No collision-free timing for the repositioning paths, even with staggered fingers: "
                         "every pair of fingers must keep 0.020 m fingertip-center separation and keep "
                         "their lower links (the stalks from the elbow, the joint closest to the tip, "
                         "down to the fingertip) from touching")
    if model.task == "yaw_180":
        if np.linalg.norm(q[0, 1:3]) > .001 or abs(p[0, 2]-.052) > .003:
            raise ValueError("Yaw subgoals must leave the cube resting flat on the ground")
    elif model.task == "jack":
        support = jack_support_height(q[0])
        if allow_airborne:
            if p[0, 2] < support - .003:
                raise ValueError("Airborne jack subgoal must not put its lowest capsule end below the ground")
        elif abs(p[0, 2] - support) > .003:
            raise ValueError("Jack subgoal height must rest its lowest capsule end on the ground")
    elif model.task == "anything":
        height = model.object.support_height(q[0])
        if abs(p[0, 2] - height) > .003:
            raise ValueError(f"Object subgoal height must rest its lowest collision point on the ground: "
                             f"center z={height:.4f} m for this orientation")
    elif abs(p[0, 2] - support_height(q[0])) > .003:
        raise ValueError("Pivot subgoal height must support the oriented cube above the ground")
    return parsed
