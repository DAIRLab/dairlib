"""The "shelf" yaw grasp: the cube carried on the middle and ring fingers'
first links, the other joints placing the fingertips TIP_GAP off the cube's
faces, its other links clear. Writes, for --grasp=shelf:
  <hand>_shelf_grasp.json: joint_positions, cube_center (world, m).
  python3 examples/wuji/calibration/fit_shelf_grasp.py right [--variant=edge]
      [--thumb=+x|-y] [--pinky=-x|-y] [--cube_x=m] [--cube_y=m]
Variants:
  fingers (default): the cube wholly on the first links (y 105-145 mm), their
    MCPs slightly extended so the links are level (solved with the cube's
    height); the thumb on the back (-y) face, so it holds the cube against
    the +y fingers' push; pinky -x; index/middle/ring +y.
  edge: the cube on the palm's distal edge, half on the palm, half on the
    first links (MCPs +0.1/-0.1); thumb +x, pinky -x, index/middle +y. In the
    sim the +y fingers' push slides the cube back onto the palm (-y); with
    --thumb=-y it slides +y and rolls off the finger shelf.
The pinky cannot reach x > -19 mm at the cube's height: --pinky=-y needs the
cube moved toward -x (e.g. --cube_x=-0.008).
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from model import HandModel  # noqa: E402
from scipy.optimize import least_squares, minimize  # noqa: E402

HALF = .02
VARIANTS = {
    # The cube's center over the palm's distal edge (y ~ 100 mm), resting on
    # the palm top (~25 mm) and the finger links, whose MCP flexions put
    # their tops at ~25 mm over y = 100-125 mm.
    "edge": dict(cube=[.002, .100, .047], shelf_mcp={2: .1, 3: -.1},
                 thumb="+x", pinky="-x", ring=None),
    # The cube wholly on the first links; its height and the MCPs (shelf_mcp
    # None) are solved so both links touch it along their length.
    "fingers": dict(cube=[.002, .125, None], shelf_mcp=None,
                    thumb="-y", pinky="-x", ring="+y",
                    # The cube settles ~1 mm on the soft finger shelf; a +y
                    # tip 1 mm off and 8 mm below the top edge is pushed and
                    # rolls up over the edge: more room.
                    tip_gap=.003, clear=.002, face_margin=.010),
}
SHELF_FINGERS = (2, 3)  # Middle, ring.
TIP_RADIUS = .008  # The fingertip patch spheres.
TIP_GAP = TIP_RADIUS + .001  # Fingertip frame to its face (variant tip_gap).
FACE_MARGIN = .006  # Tips at least this far below the cube's top (variant face_margin).
# A hand-picked seed (per finger: flex, abd, pip, dip; thumb: cmc_flex,
# cmc_abd, mcp, ip): the thumb and pinky closed onto the side faces, index
# and middle curled up behind the cube (PIP and DIP ~90 deg), the ring loosely.
SEED = [-.3, .55, .65, 1.5,  .3, 0, 1.3, 1.5,  .1, 0, 1.57, 1.57,
        -.1, 0, 1.0, 1.0,  0, .7, 2.0, .9]
# Along-face tip offsets from the face center (m): on a +-y face in x, on a
# +-x face in y. The thumb on the -y face sits toward +x (against the +y
# fingers' push; with the ring, a yaw couple), the pinky toward -x.
ALONG = {"thumb": {"+x": -.005, "-y": .010}, "index": .013, "middle": -.001,
         "ring": -.015, "pinky": {"-x": -.005, "-y": -.012}}
STARTS = 8
ALONG_FACE = .3  # Tip error weight along the face (1 normal to it).
CLEAR = .001  # Non-shelf links and tips off the cube (variant clear).
SELF_CLEAR = .001  # Between fingers (variant self_clear).
SHELF_SLACK = .0015  # Shelf links / palm into the cube (it is dropped onto them).


def report_self_collisions(model):
    query = model.scene_graph.get_query_output_port().Eval(
        model.scene_graph.GetMyContextFromRoot(model.context))
    inspector = query.inspector()
    for pair in query.ComputePointPairPenetration():
        names = [model.plant.GetBodyFromFrameId(inspector.GetFrameId(g)).name()
                 for g in (pair.id_A, pair.id_B)]
        if pair.depth > 1e-5:
            print("  penetration %.2f mm: %s" % (1e3 * pair.depth, " / ".join(names)))


def level_shelf(model, cube_xy, seed):
    """MCP flexions of the shelf fingers and the cube height at which their
    first links (and knuckles) all just touch the cube's bottom."""
    shelf = {"r_%s_finger_%s" % (n, link) for n in ("middle", "ring")
             for link in ("proximal_abd", "proximal")}
    q = np.array(seed, dtype=float)

    def residual(p):
        q[[4 * f for f in SHELF_FINGERS]] = p[:2]
        model.set_cube([1, 0, 0, 0, *cube_xy, p[2]])
        model.set_state(q)
        return [1e3 * pair.distance for pair, body in model.non_tip_distances()
                if body.name() in shelf]

    p = least_squares(residual, [0, 0, .05]).x
    print("level shelf: MCPs %s, cube z %.1f mm, link gaps (mm) %s" % (
        np.round(p[:2], 3), 1e3 * p[2], np.round(residual(p), 2)))
    return dict(zip(SHELF_FINGERS, p[:2])), p[2]


def face_target(c, face, along, gap):
    sign = 1 if face[0] == "+" else -1
    axis = "xy".index(face[1])
    t = np.array(c, dtype=float)
    t[axis] += sign * (HALF + TIP_RADIUS + gap)
    t[1 - axis] += along
    return t


def main(hand, variant, overrides):
    spec = dict(VARIANTS[variant], **{k: v for k, v in overrides.items()
                                       if k in ("thumb", "pinky")})
    cube = list(spec["cube"])
    cube[0] = overrides.get("cube_x", cube[0])
    cube[1] = overrides.get("cube_y", cube[1])
    model = HandModel(hand, with_cube=True)
    seed = np.array(SEED, dtype=float)
    shelf_mcp = spec["shelf_mcp"]
    if shelf_mcp is None:
        shelf_mcp, cube[2] = level_shelf(model, cube[:2], seed)
    c = np.array(cube)
    model.set_cube([1, 0, 0, 0, *c])
    thumb, pinky = spec["thumb"], spec["pinky"]
    gap = spec.get("tip_gap", TIP_GAP - TIP_RADIUS)
    clear = spec.get("clear", CLEAR)
    face_margin = spec.get("face_margin", FACE_MARGIN)
    self_clear = spec.get("self_clear", SELF_CLEAR)
    # Tip targets on the faces; only the face-normal error counts in full:
    # along the face the tips settle wherever the joint limits and the other
    # fingers leave room.
    faces = [thumb, "+y", "+y", spec["ring"] or "+y", pinky]
    along = [ALONG["thumb"][thumb], ALONG["index"], ALONG["middle"], ALONG["ring"],
             ALONG["pinky"][pinky]]
    targets = np.array([face_target(c, f, a, gap) for f, a in zip(faces, along)])
    weights = np.full((5, 3), ALONG_FACE)
    for i, f in enumerate(faces):
        weights[i, "xy".index(f[1])] = 1
    if spec["ring"] is None:
        # Edge variant: the ring's curl cannot bring its tip back to the +y
        # face below the top (its PIP is 30 mm past it): it holds the cube on
        # its first link only, its tip just clear.
        weights[3] = 0
    lower, upper = model.lower.copy(), model.upper.copy()
    for f, angle in shelf_mcp.items():
        lower[4 * f] = upper[4 * f] = seed[4 * f] = angle
    # The shelf links (and the palm) carry the cube: they may touch it; every
    # other link keeps CLEAR off it. The tips go as near their targets as
    # the joint limits allow (tip error is a cost, not a constraint).
    shelf = {"r_mount"} | {"r_%s_finger_%s" % (n, link) for n in ("middle", "ring")
                           for link in ("proximal_abd", "proximal")}

    def clearances(x):
        model.set_state(x)
        links = [pair.distance + (SHELF_SLACK if body.name() in shelf else -clear)
                 for pair, body in model.non_tip_distances()]
        # The tip spheres (TIP_RADIUS about each tip frame) off the cube.
        tips = model.positions()
        outside = np.maximum(np.abs(tips - c) - HALF, 0)
        # ... and on their faces, not over the top.
        below_top = c[2] + HALF - face_margin - tips[:, 2]
        return np.concatenate([links, np.linalg.norm(outside, axis=1) - TIP_RADIUS - clear, below_top])

    fingers = ("thumb", "index", "middle", "ring", "pinky")
    finger_pairs = [(a, b) for i, a in enumerate(fingers) for b in fingers[i + 1:]]

    def finger_of(body):
        return next((f for f in fingers if body.startswith("r_" + f)), None)

    def separations(x):
        """Each pair of fingers' closest distance less self_clear (within 2 cm)."""
        model.set_state(x)
        query = model.scene_graph.get_query_output_port().Eval(
            model.scene_graph.GetMyContextFromRoot(model.context))
        inspector = query.inspector()
        closest = {pair: .02 for pair in finger_pairs}
        for d in query.ComputeSignedDistancePairwiseClosestPoints(.02):
            a, b = sorted((finger_of(model.plant.GetBodyFromFrameId(inspector.GetFrameId(g)).name())
                           for g in (d.id_A, d.id_B)), key=lambda f: fingers.index(f) if f else -1)
            if a and b and a != b:
                closest[(a, b)] = min(closest[(a, b)], d.distance)
        return np.array([closest[pair] for pair in finger_pairs]) - self_clear

    stage = {"below_top": False}

    def constraints(x):
        g = np.concatenate([separations(x), clearances(x)])
        return g if stage["below_top"] else g[:-5]

    def cost(x):
        error = (weights * (model.positions(x) - targets)).reshape(-1)
        return 1e4 * error @ error + 1e-3 * np.sum((x - seed) ** 2)

    def solve(start):
        q = np.clip(start, lower, upper)
        for i in range(4):
            # First settle the tips on their faces, then bring them below the top.
            stage["below_top"] = i >= 2
            q = minimize(cost, q, method="SLSQP", bounds=list(zip(lower, upper)),
                         constraints=[{"type": "ineq", "fun": constraints}],
                         options={"maxiter": 300, "ftol": 1e-10}).x
        return q, cost(q), np.min(constraints(q))

    # Seed each finger by its own bounded tip IK from SEED (from a seed for
    # another layout SLSQP lands in a self-colliding minimum).
    for i in range(5):
        rows = slice(4 * i, 4 * i + 4)

        def tip_error(x, i=i, rows=rows):
            q = seed.copy()
            q[rows] = x
            return np.concatenate([weights[i] * (model.positions(q)[i] - targets[i]),
                                   .01 * (x - seed[rows])])
        x = least_squares(tip_error, np.clip(seed[rows], lower[rows], upper[rows]),
                          bounds=(lower[rows], upper[rows] + 1e-9)).x
        seed[rows] = x
    print("IK seed", np.round(seed, 2).tolist())

    # SLSQP through the min-distance constraints is fragile: several starts
    # about the seed, the best feasible one kept.
    rng = np.random.default_rng(0)
    best = None
    for k in range(STARTS):
        start = seed + (k > 0) * rng.normal(0, .1, 20)
        q, value, slack = solve(start)
        print("start %d: cost %.4g, min constraint %.2f mm" % (k, value, 1e3 * slack))
        if slack > -2e-4 and (best is None or value < best[1]):
            best = (q, value)
    assert best is not None, "no feasible start"
    q = best[0]
    model.set_state(q)
    worst = min(((pair.distance, body.name()) for pair, body in model.non_tip_distances()))
    print("closest link to the cube: %s %.2f mm, min constraint %.2f mm" % (
        worst[1], 1e3 * worst[0], 1e3 * np.min(clearances(q))))
    print("finger separations (mm)", np.round(1e3 * (separations(q) + self_clear), 1))
    assert np.min(clearances(q)) > -2e-4, "links penetrate the cube"
    print("q", np.round(q, 2).tolist())
    print("tip offsets from target (mm)\n", np.round(1e3 * (model.positions(q) - targets), 1))
    report_self_collisions(model)
    assert model.self_collision_free(), "finger self collision"
    errors = np.linalg.norm(model.positions(q) - targets, axis=1)
    print(hand, "shelf grasp tip errors (mm):", np.round(1e3 * errors, 2))
    out = Path(__file__).with_name(f"{hand}_shelf_grasp.json")
    json.dump(dict(
        description=("Shelf yaw grasp (fit_shelf_grasp.py, variant %s): cube on the "
                     "middle/ring first links%s; fingertips %g mm off the faces "
                     "(thumb %s, pinky %s, others +y)" % (
                         variant, " and the palm" if variant == "edge" else "",
                         1e3 * (TIP_RADIUS + gap), thumb, pinky)),
        joint_positions=q.tolist(), cube_center=c.tolist()), open(out, "w"), indent=2)
    print("wrote", out)


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    flags = dict(a[2:].split("=", 1) for a in sys.argv[1:] if a.startswith("--"))
    variant = flags.pop("variant", "fingers")
    overrides = {k: (float(v) if k.startswith("cube_") else v) for k, v in flags.items()}
    assert set(overrides) <= {"thumb", "pinky", "cube_x", "cube_y"}, overrides
    assert overrides.get("thumb", "+x") in ("+x", "-y")
    assert overrides.get("pinky", "-x") in ("-x", "-y")
    main(args[0] if args else "right", variant, overrides)
