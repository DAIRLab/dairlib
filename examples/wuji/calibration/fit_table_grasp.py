"""The palm-down table grasp: the hand turned palm down (the palm-up hand
frame rotated by pi about world x) above a table, the 5 cm cube resting on
the table under the palm; every fingertip (thumb: its distal link) just off a
side face at about the cube's mid-height; the palm, the other finger links
and the whole hand clear of the cube and the table.
  python3 examples/wuji/calibration/fit_table_grasp.py right [--yaws=0,15,..]
      [--palm_gap=m] [--starts=n]
Fits yaw 0 first, solving for the cube's place under the hand too; then the
other yaws (default 15, 30, 45, 60, 75) with the cube there, each seeded by
the ones before. Writes <hand>_table_grasp_yaw<deg>.json (and
<hand>_table_grasp.json = yaw 0) for --grasp=table / table_yaw<deg>: the
joint positions, the hand's world pose (hand_xyz, hand_rpy: applied before
the calibrated mount) and the cube center, with the table top at z = 0 and
the cube centered at the world origin."""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from pydrake.all import (AddMultibodyPlantSceneGraph, Box, Convex, CoulombFriction, DiagramBuilder,
                         Parser, RigidTransform, RollPitchYaw, SpatialInertia, UnitInertia)

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from model import CUBE_SIZE, ROOT, add_hand, load_config  # noqa: E402

HERE = Path(__file__).resolve().parent
FINGERS = ("thumb", "index", "middle", "ring", "pinky")
LINKS = {0: ("thumb_proximal", "thumb_proximal_abd", "thumb_middle", "thumb_distal")}
LINKS.update({f: tuple("%s_%s" % ("pinky" if f == 4 else FINGERS[f] + "_finger", link)
                       for link in ("proximal", "proximal_abd", "middle", "distal"))
              for f in range(1, 5)})
HALF = CUBE_SIZE / 2
HAND_RPY = (np.pi, 0., 0.)  # Palm down; the fingers point toward world -y.
# Per finger (thumb: cmc_flex, cmc_abd, mcp, ip; others: mcp_flex, mcp_abd,
# pip, dip): the fingers curled down around the cube, the thumb opposite.
NOMINAL = np.array([.35, -.6, 1.2, .9,  .9, .25, 1.2, .8,  .9, .05, 1.2, .8,
                    .9, -.05, 1.2, .8,  .9, -.25, 1.2, .8])
# The world direction (deg about z) each fingertip pushes from: its tip
# goes on the cube face whose outward normal is nearest. The thumb on the
# +y (wrist-side) face, the index on +x, middle and ring on -y (toward the
# fingertips), the pinky on -x.
WRAP_DEG = (90, 0, -90, -90, 180)
TIP_GAP = .001      # Distal mesh to its face (the controller closes it).
PRE_GAP = .010      # The pre-grasp: each tip this far off its face (regrasp approach).
CLEAR = .003        # Other finger links off the cube.
PALM_GAP = .045     # Palm (palm tiles) off the cube's top: the hand sits high, fingers reaching down.
TABLE_CLEAR = .005  # Whole hand above the table.
SELF_CLEAR = .002   # Between fingers.
EDGE = .006         # Tip contacts this far inside the face's side edges.
Z_RANGE = (-.010, .010)  # Tip contact height about the cube center.
LIMIT_MARGIN = .1
REG = .03


def main(hand, flags):
    yaws = [float(y) for y in flags.get("yaws", "0,15,30,45,60,75").split(",")]
    palm_gap = float(flags.get("palm_gap", PALM_GAP))
    config = load_config(hand)
    p = hand[0] + "_"
    builder = DiagramBuilder()
    plant, sg = AddMultibodyPlantSceneGraph(builder, 0.0)
    hand_index = add_hand(plant, hand, sg, world_pose=RigidTransform(RollPitchYaw(*HAND_RPY), [0, 0, 0]))
    cube_index = Parser(plant).AddModels(str(ROOT / "urdf/cube/cube.sdf"))[0]
    table_model = plant.AddModelInstance("table")
    table = plant.AddRigidBody("table", table_model, SpatialInertia.SolidBoxWithMass(1, .4, .4, .05))
    table_geometry = plant.RegisterCollisionGeometry(
        table, RigidTransform([0, 0, -.025]), Box(.4, .4, .05), "table", CoulombFriction(.4, .4))
    # The palm surface as the fitted convex tiles (Drake measures a mesh by its
    # convex hull, which would fill the palm's cup), in the hand frame.
    X_WH = RigidTransform(RollPitchYaw(*HAND_RPY), [0, 0, 0])
    palm_tiles = [plant.RegisterCollisionGeometry(
        plant.world_body(), X_WH, Convex(str(ROOT.parents[1] / path)), "palm_tile_%d" % i,
        CoulombFriction(.4, .4))
        for i, path in enumerate(open(HERE / f"{hand}_palm_tiles.txt").read().split())]
    plant.Finalize()
    diagram = builder.Build()
    context = diagram.CreateDefaultContext()
    pc = plant.GetMyMutableContextFromRoot(context)
    cube_geometry = plant.GetCollisionGeometriesForBody(plant.GetBodyByName("cube", cube_index))[0]
    body_finger, body_role = {}, {}
    for f, names in LINKS.items():
        for k, n in enumerate(names):
            body_finger[p + n] = f
            body_role[p + n] = "tip" if k == 3 else "clear"
    hand_geometries = []
    for b in plant.GetBodyIndices(hand_index):
        body = plant.get_body(b)
        for g in plant.GetCollisionGeometriesForBody(body):
            hand_geometries.append((g, body.name()))
    lo = plant.GetPositionLowerLimits()[:20]
    hi = plant.GetPositionUpperLimits()[:20]
    lower = np.minimum(lo + LIMIT_MARGIN, (lo + hi) / 2)
    upper = np.maximum(hi - LIMIT_MARGIN, (lo + hi) / 2)
    # The cube under the palm center, palm_gap below the palm surface.
    palm = np.array(config["palm_center"]) * [1, -1, -1]
    c0 = np.array([palm[0], palm[1], -config["palm_top"] - palm_gap - HALF])

    def query():
        return sg.get_query_output_port().Eval(sg.GetMyContextFromRoot(context))

    def set_scene(q, c, yaw):
        plant.SetPositions(pc, hand_index, q)
        plant.SetPositions(pc, cube_index, [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2), *c])
        plant.SetPositions(pc, table_model, [1, 0, 0, 0, c[0], c[1], c[2] - HALF])

    def evaluate(q, c, yaw):
        set_scene(q, c, yaw)
        qo = query()
        inspector = qo.inspector()
        rot = RollPitchYaw(0, 0, yaw).ToRotationMatrix().matrix()
        tip, tip_point, clear = {}, {}, {f: np.inf for f in range(5)}
        palm_d, table_d = np.inf, np.inf
        for g, name in hand_geometries:
            d = qo.ComputeSignedDistancePairClosestPoints(g, cube_geometry)
            table_d = min(table_d, qo.ComputeSignedDistancePairClosestPoints(g, table_geometry).distance)
            f = body_finger.get(name)
            if f is None:
                continue  # The wrist: palm_tiles below.
            elif body_role[name] == "tip":
                tip[f] = d.distance
                X = plant.EvalBodyPoseInWorld(pc, plant.GetBodyByName(name))
                point = X.multiply(inspector.GetPoseInFrame(d.id_A).multiply(d.p_ACa))
                tip_point[f] = (point - c) @ rot
            else:
                clear[f] = min(clear[f], d.distance)
        for g in palm_tiles:
            palm_d = min(palm_d, qo.ComputeSignedDistancePairClosestPoints(g, cube_geometry).distance)
        # The wrist's underside and back (not the cup) stay clear of the table.
        for g in plant.GetCollisionGeometriesForBody(plant.GetBodyByName(p + "wrist")):
            table_d = min(table_d, qo.ComputeSignedDistancePairClosestPoints(g, table_geometry).distance)
        seps = {}
        for d in qo.ComputeSignedDistancePairwiseClosestPoints(.02):
            names = [plant.GetBodyFromFrameId(inspector.GetFrameId(g)).name() for g in (d.id_A, d.id_B)]
            fs = [body_finger.get(n, "palm" if n.startswith(p) else None) for n in names]
            if "palm" in fs:
                continue  # Finger/palm contact is the URDF's own (adjacent links).
            if None in fs or fs[0] == fs[1]:
                continue
            key = tuple(sorted(map(str, fs)))
            seps[key] = min(seps.get(key, .02), d.distance)
        return tip, tip_point, clear, palm_d, table_d, seps

    def residual(x, yaw, faces, c_fixed, tip_gap=TIP_GAP, nominal=NOMINAL):
        q = x[:20]
        c = c_fixed if c_fixed is not None else x[20:]
        tip, tip_point, clear, palm_d, table_d, seps = evaluate(q, c, yaw)
        r = []
        for f in range(5):
            r.append(1e3 * (tip[f] - tip_gap))
            r.append(3e3 * min(tip[f], 0))
            r.append(3e3 * min(clear[f] - CLEAR, 0))
            t = tip_point[f]
            axis, sign = faces[f]
            r.append(3e3 * max(HALF - .001 + tip_gap - TIP_GAP - sign * t[axis], 0))
            r.append(1e3 * max(abs(t[1 - axis]) - (HALF - EDGE), 0))
            r.append(3e3 * max(t[2] - Z_RANGE[1], 0))
            r.append(3e3 * max(Z_RANGE[0] - t[2], 0))
        r.append(3e3 * min(palm_d - palm_gap, 0))
        r.append(3e3 * min(table_d - TABLE_CLEAR, 0))
        r += [3e3 * min(v - SELF_CLEAR, 0) for v in seps.values()]
        r += [0] * (21 - len(seps))
        r += list(REG * 10 * (q - nominal))
        if c_fixed is None:
            r += [0, 0, 0]
        return np.array(r)

    solved, c = [], None
    seed_file = HERE / f"{hand}_table_grasp_yaw0.json"
    for yaw_deg in yaws:
        yaw = np.radians(yaw_deg)
        faces = []
        for wrap in WRAP_DEG:
            k = min(range(4), key=lambda k: (round(abs((yaw_deg + 90 * k - wrap + 180) % 360 - 180), 6), k))
            faces.append((k % 2, 1 if k < 2 else -1))
        rng = np.random.default_rng(int(yaw_deg))
        # Seeds: (posture, cube center). The palm-up yaw grasps are the same
        # hand frame: their cube, lifted palm_gap off the palm, then flipped.
        seeds = [(s, c) for s in solved[::-1]]
        if c is None:
            for tag in ("", "_user_yaw0", "_rest_yaw0", "_contact_yaw0"):
                path = HERE / f"{hand}_shelf_grasp{tag}.json"
                if path.exists():
                    g = json.load(open(path))
                    lifted = np.array(g["cube_center"]) + [0, 0, palm_gap]
                    seeds.append((np.array(g["joint_positions"]), lifted * [1, -1, -1]))
        seeds += [(NOMINAL, c if c is not None else c0)] + [
            (NOMINAL + rng.normal(0, .2, 20), c if c is not None else c0)
            for _ in range(int(flags.get("starts", 3)))]
        best = None
        for seed, cs in seeds:
            seed = np.clip(seed, lower, upper)
            if c is None:
                x0 = np.r_[seed, cs]
                bl = np.r_[lower, cs - [.04, .04, .04]]
                bu = np.r_[upper, cs + [.04, .04, .04]]
            else:
                x0, bl, bu = seed, lower, upper
            sol = least_squares(lambda x: residual(x, yaw, faces, c), x0, bounds=(bl, bu),
                                diff_step=1e-3, x_scale=.1, max_nfev=600)
            print("   seed cost %.3f" % sol.cost, flush=True)
            if best is None or sol.cost < best.cost:
                best = sol
        r = residual(best.x, yaw, faces, c)
        labels = [f"{FINGERS[f]}:{k}" for f in range(5) for k in
                  ("tip_gap", "tip_in", "links", "on_face", "in_edges", "z_top", "z_bottom")]
        labels += ["palm", "table"] + ["sep"] * 21 + ["reg"] * 20 + ["c"] * 3
        worst = np.argsort(-np.abs(r))[:6]
        print("  largest residuals:", ", ".join("%s %.1f" % (labels[i], r[i]) for i in worst))
        q = best.x[:20]
        if c is None:
            c = best.x[20:]
        solved.append(q)
        # The pre-grasp: the same contact spots, each tip PRE_GAP off its face.
        pre = least_squares(lambda x: residual(x, yaw, faces, c, PRE_GAP, q), q, bounds=(lower, upper),
                            diff_step=1e-3, x_scale=.1, max_nfev=400).x
        pre_tip = evaluate(pre, c, yaw)[0]
        tip, tip_point, clear, palm_d, table_d, seps = evaluate(q, c, yaw)
        print("  pre-grasp tips off the cube (mm):", np.round([1e3 * pre_tip[f] for f in range(5)], 1))
        print("== yaw %g: cost %.4f   cube under the hand at %s mm" % (yaw_deg, best.cost, np.round(c * 1e3, 1)))
        face_names = []
        for f in range(5):
            t = tip_point[f]
            axis = int(np.argmax(np.abs(t[:2]) - HALF))
            face_names.append(("+" if t[axis] > 0 else "-") + "xy"[axis])
            print("  %-6s tip %5.2f mm on %s (along %5.1f, z %+5.1f mm)  other links %5.2f mm" % (
                FINGERS[f], 1e3 * tip[f], face_names[-1], 1e3 * t[1 - axis], 1e3 * t[2], 1e3 * clear[f]))
        print("  palm %.2f mm off the cube; hand %.2f mm above the table; min finger separation %.2f mm" % (
            1e3 * palm_d, 1e3 * table_d, 1e3 * min(seps.values())))
        print("  q", np.round(q, 3).tolist())
        # Shift the scene: table top at z = 0, cube centered at the origin.
        shift = -np.array([c[0], c[1], c[2] - HALF])
        out = dict(
            description="Palm-down table grasp (fit_table_grasp.py): fingertips %.1f mm off "
                        "the cube's side faces (thumb +y, index +x, middle/ring -y, pinky -x "
                        "at yaw 0), palm %.1f mm above it, the hand clear of the table "
                        "(top at z = 0)" % (1e3 * TIP_GAP, 1e3 * palm_gap),
            joint_positions=q.tolist(), pre_joint_positions=pre.tolist(),
            cube_center=[0., 0., HALF], cube_yaw_degrees=yaw_deg,
            hand_xyz=shift.tolist(), hand_rpy=list(HAND_RPY), faces=face_names,
            tip_gaps_mm=[1e3 * tip[f] for f in range(5)],
            tip_spots_cube_frame=[tip_point[f].tolist() for f in range(5)])
        names = [f"{hand}_table_grasp_yaw{yaw_deg % 90:g}.json"]
        if yaw_deg % 90 == 0:
            names.append(f"{hand}_table_grasp.json")
        for name in names:
            (HERE / name).write_text(json.dumps(out, indent=2))
            print("  wrote", name)


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    flags = dict(a[2:].split("=", 1) for a in sys.argv[1:] if a.startswith("--") and "=" in a)
    main(args[0] if args else "right", flags)
