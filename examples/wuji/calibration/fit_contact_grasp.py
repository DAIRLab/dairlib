"""Shelf yaw grasps in contact: every finger's two closest C3 contact spheres
on distinct links (calibration/<hand>_contact_spheres.json, the geometry
joint-space C3 resolves: per finger, the closest sphere on each of 2 links)
touch the cube, GAP off it, on whatever face each finger reaches.

The cube sits as in fit_shelf_grasp.py's mcp variant (center (2, 100, 47) mm,
half on the palm, half on the middle/ring first links at MCP +0.1/-0.1),
turned by --cube_yaw. Constraints: the URDF link meshes (what the sim
collides) no closer than --clear to the cube (the shelf links may touch it),
fingers --self_clear apart and off the palm, every joint --limit_margin inside
its limits (a finger against a joint stop chatters under the joint PD).
  python3 examples/wuji/calibration/fit_contact_grasp.py right --cube_yaw=<deg>
      [--seed_file=json ...,] [--gap=m] [--clear=m] [--limit_margin=rad]
      [--starts=n] [--tag=name] [--out=path] [--follow_deg=20] [--min_sides=3]
      [--turn_sign=1]
--follow_deg: every finger on a lateral cube face can follow the cube this
many degrees of yaw (turn_sign: + = CCW, the substep goal) before a joint
limit (linearized); --min_sides: lateral faces touched (start rejected below);
--min_lever (mm, default 5): every finger on a lateral face pushes with at
least this yaw lever toward the goal (a pinwheel: no finger on the half of a
face where pushing turns the cube back).
Writes <hand>_shelf_grasp_<tag>_yaw<deg>.json and the same for <deg> + 90
(identical geometry), for --grasp=shelf_<tag>_yaw<deg>; default tag contact.
--cube=palm: the cube on the palm alone at the designed grasp's center
(kinematics cube_position), every joint free (no middle/ring shelf); seeds
from the designed grasp (<hand>_contact_spheres.json).
--cube_y (m): the cube center's y (forward on the palm).
--second_gap (m): the second resolved link only needs to be within this of
the cube (default: both GAP off it).
--min_lateral_fingers: starts with fewer fingers on lateral faces rejected.
--seed_file: comma-separated grasp files to start from (default: this
yaw's mcp and lm fits); each also seeds --starts - 1 perturbed starts."""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import minimize

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from model import HandModel, load_config  # noqa: E402
from fit_shelf_grasp import HALF, SHELF_SLACK, VARIANTS, report_self_collisions  # noqa: E402

HERE = Path(__file__).resolve().parent
FINGERS = ("thumb", "index", "middle", "ring", "pinky")


def main(hand, yaw_degrees, flags):
    gap = float(flags.get("gap", .0005))
    clear = float(flags.get("clear", .0003))
    self_clear = float(flags.get("self_clear", .001))
    margin = float(flags.get("limit_margin", .1))
    starts = int(flags.get("starts", 4))
    tag = flags.get("tag", "contact")
    follow_deg = float(flags.get("follow_deg", 20))
    min_sides = int(flags.get("min_sides", 3))
    turn_sign = float(flags.get("turn_sign", 1))
    min_lever = float(flags.get("min_lever", 5))
    min_lateral = int(flags.get("min_lateral_fingers", 0))
    on_palm = flags.get("cube", "shelf") == "palm"
    spec = VARIANTS["mcp"]
    c = np.array(load_config(hand)["cube_position"] if on_palm else spec["cube"], float)
    if "cube_y" in flags:
        c[1] = float(flags["cube_y"])
    second_gap = float(flags["second_gap"]) if "second_gap" in flags else None
    yaw = np.radians(yaw_degrees)
    rot = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    model = HandModel(hand, with_cube=True)
    model.set_cube([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2), *c])
    plant, pc = model.plant, model.pc

    spheres = json.load(open(HERE / f"{hand}_contact_spheres.json"))["spheres"]
    bodies = sorted({s["body"] for s in spheres})
    body_of = {b: plant.GetBodyByName(b) for b in bodies}
    by_finger = [[(s["body"], np.array(s["center"]), s["radius"]) for s in spheres
                  if s["finger"] == f] for f in range(5)]

    def sphere_gaps(q):
        """Per finger: every contact sphere's signed distance to the cube."""
        model.set_state(q)
        poses = {b: plant.EvalBodyPoseInWorld(pc, body_of[b]) for b in bodies}
        out = []
        for finger in by_finger:
            p = np.array([poses[b].multiply(center) for b, center, _ in finger])
            local = np.abs((p - c) @ rot) - HALF
            d = (np.linalg.norm(np.maximum(local, 0), axis=1)
                 + np.minimum(local.max(axis=1), 0))
            out.append(d - np.array([r for _, _, r in finger]))
        return out

    lower, upper = model.lower.copy(), model.upper.copy()
    mid = (lower + upper) / 2
    lower, upper = np.minimum(lower + margin, mid), np.maximum(upper - margin, mid)
    shelf = {"r_mount"}
    if not on_palm:
        for f, angle in spec["shelf_mcp"].items():
            lower[4 * f] = upper[4 * f] = angle
        shelf |= {"r_%s_finger_%s" % (n, link) for n in ("middle", "ring")
                  for link in ("proximal_abd", "proximal")}

    def clearances(q):
        model.set_state(q)
        return np.array([pair.distance + (SHELF_SLACK if body.name() in shelf else -clear)
                         for pair, body in model.non_tip_distances()])

    pairs = [(a, b) for i, a in enumerate(FINGERS) for b in FINGERS[i + 1:]]
    pairs += [("palm", f) for f in FINGERS]

    def finger_of(name):
        if name in ("r_wrist", "r_mount"):
            return "palm"
        return next((f for f in FINGERS if name.startswith("r_" + f)), None)

    def separations(q):
        model.set_state(q)
        query = model.scene_graph.get_query_output_port().Eval(
            model.scene_graph.GetMyContextFromRoot(model.context))
        inspector = query.inspector()
        closest = {p: .02 for p in pairs}
        for d in query.ComputeSignedDistancePairwiseClosestPoints(.02):
            names = [finger_of(plant.GetBodyFromFrameId(inspector.GetFrameId(g)).name())
                     for g in (d.id_A, d.id_B)]
            if None in names:
                continue
            for key in (tuple(names), tuple(names[::-1])):
                if key in closest:
                    closest[key] = min(closest[key], d.distance)
        return np.array([closest[p] for p in pairs]) - self_clear

    def constraints(q):
        parts = [clearances(q), separations(q)]
        if follow_deg > 0 or min_lever > -1e3:
            parts.append(follow(q) * 1e-3)  # 1 mm per 10 deg, as the clearances
        return np.concatenate(parts)

    link_of = [np.array([b for b, _, _ in finger]) for finger in by_finger]

    def resolved(f, g):
        """C3's pick: the closest sphere, then the closest on another link."""
        order = np.argsort(g)
        first = order[0]
        second = next(i for i in order[1:] if link_of[f][i] != link_of[f][first])
        return [first, second]

    def two_closest(q):
        return [g[resolved(f, g)] for f, g in enumerate(sphere_gaps(q))]

    from pydrake.multibody.tree import JacobianWrtVariable

    def sides(q):
        """Per finger: the cube face (axis, sign) of its closest sphere and the
        degrees of cube yaw (turn_sign) it can follow before a joint limit,
        its contact point carried around the cube's vertical axis."""
        model.set_state(q)
        out = []
        for f, finger in enumerate(by_finger):
            p = np.array([plant.EvalBodyPoseInWorld(pc, body_of[b]).multiply(center)
                          for b, center, _ in finger])
            local = (p - c) @ rot
            excess = np.abs(local) - HALF
            g = (np.linalg.norm(np.maximum(excess, 0), axis=1) + np.minimum(excess.max(1), 0)
                 - np.array([r for _, _, r in finger]))
            i = int(np.argmin(g))
            axis = int(np.argmax(excess[i]))
            J = plant.CalcJacobianTranslationalVelocity(
                pc, JacobianWrtVariable.kV, body_of[finger[i][0]].body_frame(), finger[i][1],
                plant.world_frame(), plant.world_frame())[:, model.v_indices[4 * f:4 * f + 4]]
            rate = turn_sign * np.linalg.pinv(J) @ np.cross([0, 0, 1], p[i] - c)
            qf = q[4 * f:4 * f + 4]
            room = np.where(rate > 0, model.upper[4 * f:4 * f + 4] - qf,
                            qf - model.lower[4 * f:4 * f + 4]) / np.maximum(np.abs(rate), 1e-9)
            # Yaw lever of a pure push into the face, ((p - c) x (-n))_z (mm);
            # + turns the cube toward the goal.
            n = rot[:, axis] * np.sign(local[i, axis])
            lever = turn_sign * 1e3 * np.cross(p[i] - c, -n)[2]
            out.append((axis, np.sign(local[i, axis]), np.degrees(room.min()), lever))
        return out

    def follow(q):
        """Lateral-face fingers: headroom past follow_deg (scaled)."""
        info = sides(q)
        room = [(r - follow_deg) / 10 if a < 2 else 1. for a, _, r, _ in info]
        push = [(lev - min_lever) / 10 if a < 2 else 1. for a, _, _, lev in info]
        return np.array(room + push)

    def lateral_faces(q):
        return {(axis, sign) for axis, sign, _, _ in sides(q) if axis < 2}

    def cost(q, seed):
        if second_gap is None:
            e = np.concatenate(two_closest(q)) - gap
        else:  # The second link only within second_gap of the cube.
            e = np.array([v for g in two_closest(q)
                          for v in (g[0] - gap, max(g[1] - second_gap, 0))])
        return 1e6 * e @ e + 1e-3 * np.sum((q - seed) ** 2)

    seeds = flags.get("seed_file")
    seeds = seeds.split(",") if seeds else [str(HERE / f"{hand}_contact_spheres.json")] \
        if on_palm else [
        str(HERE / f"{hand}_shelf_grasp{t}_yaw{int(yaw_degrees)}.json") for t in ("", "_lm")]
    rng = np.random.default_rng(0)
    best = None
    for path in seeds:
        if not Path(path).exists():
            continue
        seed = np.clip(np.array(json.load(open(path))["joint_positions"], float), lower, upper)
        for k in range(starts):
            q = np.clip(seed + (k > 0) * rng.normal(0, .15, 20), lower, upper)
            if k == 0 and flags.get("debug"):
                print("seed: clearances %.2f mm, separations %s mm, follow %s, gaps %s" % (
                    1e3 * clearances(q).min(), np.round(1e3 * separations(q), 1).tolist(),
                    np.round(follow(q), 2).tolist(), np.round(1e3 * np.array(two_closest(q)), 1).tolist()))
            for _ in range(3):
                q = minimize(cost, q, args=(seed,), method="SLSQP",
                             bounds=list(zip(lower, upper)),
                             constraints=[{"type": "ineq", "fun": constraints}],
                             options={"maxiter": 300, "ftol": 1e-12}).x
            slack = constraints(q).min()
            gaps = 1e3 * np.array(two_closest(q))
            info = sides(q)
            n_sides = len(lateral_faces(q))
            print("%s start %d: cost %.4g, min constraint %.2f mm, gaps (mm) %s, lateral faces %d,"
                  " headroom (deg) %s" % (
                      Path(path).name, k, cost(q, seed), 1e3 * slack, np.round(gaps, 1).tolist(),
                      n_sides, [(round(r), round(lev)) if a < 2 else None
                                for a, _, r, lev in info]), flush=True)
            n_lateral = sum(a < 2 for a, _, _, _ in info)
            if n_sides < min_sides or n_lateral < min_lateral:
                continue
            score = np.max(gaps) if second_gap is None else max(
                np.max(np.abs(gaps[:, 0] - 1e3 * gap)),
                np.max(gaps[:, 1] - 1e3 * second_gap, initial=0))
            if slack > -2e-4 and (best is None or score < best[1]):
                best = (q, score)
    if best is None:
        sys.exit("no feasible grasp")
    q = best[0]
    gaps = 1e3 * np.array(two_closest(q))
    model.set_state(q)
    report_self_collisions(model)
    description = ("Yaw grasp in contact (fit_contact_grasp.py): cube " + (
        "on the palm alone, all joints free" if on_palm else
        "on the middle/ring first links and the palm") + "; every finger's two closest C3 contact "
                   "spheres on distinct links %.1f mm off the cube; joints %.2f rad inside their limits" % (
                       1e3 * gap, margin))
    print("contact sphere gaps (mm), per finger:", np.round(gaps, 2).tolist())
    links = [[by_finger[f][i][0][2:] for i in resolved(f, g)]
             for f, g in enumerate(sphere_gaps(q))]
    print("contact links:", links)
    for deg in (yaw_degrees, yaw_degrees + 90):
        out = flags.get("out") if deg == yaw_degrees and flags.get("out") else \
            HERE / f"{hand}_shelf_grasp_{tag}_yaw{int(deg)}.json"
        json.dump(dict(description=description, joint_positions=q.tolist(),
                       cube_center=c.tolist(), cube_yaw_degrees=float(yaw_degrees),
                       contact_gaps_mm=gaps.tolist(), contact_links=links), open(out, "w"), indent=2)
        print("wrote", out)
        if flags.get("out"):
            break


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    flags = dict(a[2:].split("=", 1) for a in sys.argv[1:] if a.startswith("--"))
    yaw = float(flags.pop("cube_yaw", 0))
    assert set(flags) <= {"seed_file", "gap", "clear", "self_clear", "limit_margin",
                          "starts", "tag", "out", "follow_deg", "min_sides", "turn_sign",
                          "min_lever", "cube", "min_lateral_fingers", "cube_y",
                          "second_gap", "debug"}, flags
    main(args[0] if args else "right", yaw, flags)
