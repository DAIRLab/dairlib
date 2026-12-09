"""The "rest" yaw grasp: the cube half on the palm, half on the first links
of the index/middle/ring/pinky (their proximal knuckle + first phalanx
touching its bottom), every fingertip (distal link) just off a side face
and the thumb's distal link just off a side face. The middle links and the
rest of the thumb stay clear, so C3's two resolved contacts per finger are
first link (support) and fingertip (push).
  python3 examples/wuji/calibration/fit_rest_grasp.py right [--yaws=0,15,..]
      [--cube_x=m] [--cube_y=m] [--tag=rest] [--wrap=deg,..x5] [--free=1,..]
      [--seed_tag=tag] [--starts=n] [--spread=rad]
--wrap: per finger, the world direction whose nearest cube face its tip
takes (default WRAP_DEG); --free: fingers whose tip only hovers FREE_GAP off
the cube (where no face is reachable without jamming a corner);
--seed_tag: also start from that tag's grasp files.
Defaults reproduce the committed rest grasps:
  python3 examples/wuji/calibration/fit_rest_grasp.py right --seed_tag=rest
Fits the yaws in order (default 0, 15, -15, 30, -30, 45: -15 and -30 are
written as 75 and 60), each seeded by the ones before and pulled toward
the same nominal posture (NOMINAL), and writes
<hand>_shelf_grasp_<tag>_yaw<deg>.json and the same for <deg> + 90 (the
cube is 90-degree symmetric), for --grasp=shelf_<tag>_yaw<deg>."""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from model import CUBE_SIZE, HandModel, load_config  # noqa: E402

HERE = Path(__file__).resolve().parent
FINGERS = ("thumb", "index", "middle", "ring", "pinky")
LINK_NAMES = {0: ("thumb_proximal", "thumb_proximal_abd", "thumb_middle", "thumb_distal")}
LINK_NAMES.update({f: tuple("%s_%s" % ("pinky" if f == 4 else FINGERS[f] + "_finger", link)
                            for link in ("proximal", "proximal_abd", "middle", "distal"))
                   for f in range(1, 5)})
HALF = CUBE_SIZE / 2
# Per finger (thumb: cmc_flex, cmc_abd, mcp, ip; others: mcp_flex, mcp_abd,
# pip, dip): the thumb closed onto the cube's back, the fingers flat under
# it and curled up over its front face, index and pinky adducted inward.
NOMINAL = np.array([.35, -.6, 1.4, 1.2,  0, .35, 1.6, 1.2,  0, .05, 1.6, 1.2,
                    0, -.05, 1.6, 1.2,  0, -.35, 1.6, 1.2])
SUPPORT_GAP = .0002   # First link to the cube bottom (sim settles onto it).
TIP_GAP = .0005       # Distal (thumb: distal) mesh to its face.
CLEAR = .002          # Other links off the cube.
SELF_CLEAR = .0015    # Between fingers and finger/palm.
EDGE = .006           # Tip contacts this far inside the face's edges.
TIP_TOP = .015        # Tip contacts at most this high above the cube's center.
# The world direction (deg about z) each finger wraps: its tip goes on the
# cube face whose outward normal is closest to it (ties: the lower face
# angle). Index on the +x side, middle/ring in front, pinky on the -x side,
# the thumb behind (over the palm).
# The small offsets split the 45-deg tie: index/middle on the front-right
# face, ring/pinky on the front-left, the thumb on the back-right.
WRAP_DEG = (-80, 5, 85, 95, 175)
SUPPORT_WEIGHT = (0, 1, 3, 3, 1)  # Middle/ring under the cube; index/pinky at its sides.
# Per-yaw overrides (yaw as fitted): at -30 (written as 60) the index and
# middle take the front-right face, ring and pinky the left one, the thumb
# the right one; at -15 (75) three tips do not fit on the front face (28 mm
# usable) and the index cannot reach the right face (it faces back), so its
# tip hovers off the cube, with the cube 8 mm toward -x.
PER_YAW = {-30: dict(wrap="-35,55,65,145,150"),
           -15: dict(wrap="-20,0,90,90,175", free="1", cube_x="-.004")}
FREE_GAP = .003       # --free fingers' tips off the cube.
LIMIT_MARGIN = .1
REG = .03             # Pull toward NOMINAL (per rad), vs 1 per mm of error.


def main(hand, flags):
    # 60 and 75 are fitted as -30 and -15 (the same cube), next to yaw 0.
    yaws = [float(y) for y in flags.get("yaws", "0,15,-15,30,-30,45").split(",")]
    tag = flags.get("tag", "rest")
    config = load_config(hand)
    c = np.array(config["cube_position"], float)
    c[1] = float(flags.get("cube_y", .114))
    free = set()  # Per yaw (--free / PER_YAW): fingers whose tip only hovers.
    model = HandModel(hand, with_cube=True)
    plant, pc = model.plant, model.pc
    p = hand[0] + "_"
    body_finger, body_role = {}, {}
    for f, names in LINK_NAMES.items():
        for k, n in enumerate(names):
            body_finger[p + n] = f
            # Roles: support (first link, non-thumb), tip (distal), clear.
            body_role[p + n] = "tip" if k == 3 else ("support" if f and k < 2 else "clear")
    spheres = json.load(open(HERE / f"{hand}_contact_spheres.json"))["spheres"]
    bodies = sorted({s["body"] for s in spheres})
    lower = np.minimum(model.lower + LIMIT_MARGIN, (model.lower + model.upper) / 2)
    upper = np.maximum(model.upper - LIMIT_MARGIN, (model.lower + model.upper) / 2)

    def finger_of(name):
        if name in (p + "wrist", p + "mount"):
            return "palm"
        return body_finger.get(name)

    def query():
        return model.scene_graph.get_query_output_port().Eval(
            model.scene_graph.GetMyContextFromRoot(model.context))

    def cube_frame(rot):
        return lambda x: (np.asarray(x) - c) @ rot

    def evaluate(q, rot):
        """Per finger: min mesh distance to the cube by role, the tip's
        closest point in cube coordinates; finger/finger and finger/palm
        separations."""
        model.set_state(q)
        local = cube_frame(rot)
        dist = {f: {"support": np.inf, "tip": np.inf, "clear": np.inf} for f in range(5)}
        tip_point = {}
        for pair, body in model.non_tip_distances():
            f, role = body_finger.get(body.name()), body_role.get(body.name())
            if f is None:
                continue
            if pair.distance < dist[f][role]:
                dist[f][role] = pair.distance
                if role == "tip":
                    X = plant.EvalBodyPoseInWorld(pc, body)
                    geom_pose = model.scene_graph.model_inspector().GetPoseInFrame(
                        pair.id_A)
                    tip_point[f] = local(X.multiply(geom_pose.multiply(pair.p_ACa)))
        q_ = query()
        inspector = q_.inspector()
        seps = {}
        for d in q_.ComputeSignedDistancePairwiseClosestPoints(.02):
            names = [finger_of(plant.GetBodyFromFrameId(inspector.GetFrameId(g)).name())
                     for g in (d.id_A, d.id_B)]
            if None in names or names[0] == names[1]:
                continue
            key = tuple(sorted(map(str, names)))
            seps[key] = min(seps.get(key, .02), d.distance)
        return dist, tip_point, seps

    def residual(q, rot):
        dist, tip_point, seps = evaluate(q, rot)
        r = []
        for f in range(5):
            d = dist[f]
            if f:  # First link resting on the cube (bottom, or side).
                r.append(1e3 * SUPPORT_WEIGHT[f] * (d["support"] - SUPPORT_GAP))
            if f in free:  # Tip hovering FREE_GAP off the cube, any face.
                r.append(1e3 * (d["tip"] - FREE_GAP))
                r.append(3e3 * min(d["tip"] - CLEAR, 0))
            else:
                r.append(1e3 * (d["tip"] - TIP_GAP))
                r.append(3e3 * min(d["tip"], 0))  # No tip into the cube.
            r.append(1e3 * min(d["clear"] - CLEAR, 0) * 3)
            if f:
                r.append(1e3 * min(d["support"] + .0003, 0) * 3)  # No deep sink.
            t = tip_point.get(f)
            if t is None or f in free:
                r += [0, 0, 0, 0]
                continue
            # On its face (beyond the face plane), inside the face's edges.
            axis, sign = faces[f]
            r.append(3e3 * max(HALF - .001 - sign * t[axis], 0))
            r.append(1e3 * max(abs(t[1 - axis]) - (HALF - EDGE), 0))
            r.append(3e3 * max(t[2] - TIP_TOP, 0))
            r.append(3e3 * max(-HALF + EDGE - t[2], 0))
        r += [1e3 * min(v - SELF_CLEAR, 0) * 3 for v in seps.values()]
        r += [0] * (15 - len(seps))  # Fixed length for least_squares.
        r += list(REG * 1e1 * (q - NOMINAL))
        return np.array(r[:200])

    # --seed_tag: also start from every <hand>_shelf_grasp_<seed_tag>_yaw*.json.
    solved = [np.array(json.load(open(path))["joint_positions"]) for path in sorted(
        HERE.glob(f"{hand}_shelf_grasp_{flags['seed_tag']}_yaw*.json"))] \
        if "seed_tag" in flags else []
    base = dict(flags)
    for yaw_deg in yaws:
        flags = dict(PER_YAW.get(yaw_deg, {}), **base) if "wrap" not in base else base
        c[0] = float(flags.get("cube_x", .004))
        wrap_deg = [float(v) for v in flags["wrap"].split(",")] if "wrap" in flags else WRAP_DEG
        free = {int(f) for f in flags["free"].split(",")} if flags.get("free") else set()
        yaw = np.radians(yaw_deg)
        rot = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
        model.set_cube([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2), *c])
        # Face k (normal at yaw + 90 k deg) nearest each finger's direction.
        faces = []
        for wrap in wrap_deg:
            k = min(range(4), key=lambda k: (
                round(abs((yaw_deg + 90 * k - wrap + 180) % 360 - 180), 6), k))
            faces.append((k % 2, 1 if k < 2 else -1))
        best = None
        rng = np.random.default_rng(int(yaw_deg) % 360)
        seeds = solved + [NOMINAL] + [NOMINAL + rng.normal(0, float(flags.get("spread", .15)), 20)
                                          for _ in range(int(flags.get("starts", 4)))]
        for seed in seeds:
            sol = least_squares(lambda q: residual(q, rot), np.clip(seed, lower, upper),
                                bounds=(lower, upper), diff_step=1e-3, x_scale=.1,
                                max_nfev=800)
            if best is None or sol.cost < best.cost:
                best = sol
        q = best.x
        solved.append(q)
        dist, tip_point, seps = evaluate(q, rot)
        print("== yaw %g: cost %.3f" % (yaw_deg, best.cost))
        face_names = []
        for f in range(5):
            d = dist[f]
            t = tip_point[f]
            excess = np.abs(t) - HALF
            axis = int(np.argmax(excess))
            face = ("+" if t[axis] > 0 else "-") + "xyz"[axis]
            face_names.append(face)
            print("  %-6s support %6.2f mm  tip %5.2f mm on %s (along %5.1f, z %5.1f mm)"
                  "  clear %5.2f mm" % (
                      FINGERS[f], 1e3 * d["support"] if f else np.nan, 1e3 * d["tip"], face,
                      1e3 * t[1 - axis if axis < 2 else 0], 1e3 * t[2], 1e3 * d["clear"]))
        print("  min separation %.2f mm %s" % (1e3 * min(seps.values()),
                                                min(seps, key=seps.get)))
        print("  q", np.round(q, 3).tolist())
        out = dict(
            description="Rest yaw grasp (fit_rest_grasp.py): cube half on the palm, half on "
                        "the index/middle/ring/pinky first links; fingertips and the thumb's "
                        "distal link %.1f mm off side faces" % (1e3 * TIP_GAP),
            joint_positions=q.tolist(), cube_center=c.tolist(), cube_yaw_degrees=yaw_deg,
            faces=face_names,
            support_gaps_mm=[1e3 * dist[f]["support"] if f else None for f in range(5)],
            tip_gaps_mm=[1e3 * dist[f]["tip"] for f in range(5)])
        for deg in (yaw_deg % 90, yaw_deg % 90 + 90):
            path = HERE / f"{hand}_shelf_grasp_{tag}_yaw{deg:g}.json"
            path.write_text(json.dumps(dict(out, cube_yaw_degrees=deg), indent=2))
            print("  wrote", path.name)


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    flags = dict(a[2:].split("=", 1) for a in sys.argv[1:] if a.startswith("--") and "=" in a)
    main(args[0] if args else "right", flags)
