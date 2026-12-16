#!/usr/bin/env python3
"""Fit a palm-down task's in-hand start as a cradle: the object under the palm,
resting on the fingers curled beneath it (wuji_task.h, task_params in_hand).

  python3 examples/wuji/helpers/fit_cradle_start.py cube/palm_down [--write]

The weight rests on the fingers (the contacts lie under the object), so the
grasp needs no squeeze: wuji_sim's soft fingertip point contact (Drake's
default stiffness for a 22 g object) cannot hold a friction pinch.

Search: object centers on a grid under the palm (its attitude and yaw kept from
the current start). For each, every finger's four joints are solved alone
(scipy, several starts): its fingertip presses --press into the object at
a point under it (outward object normal at least --under down, default 0.8:
the bottom face, so the fingertip carries the weight by normal force, not
friction), no point of the finger deeper, all of it 3 mm above the table. The
thumb may instead stop the object on a vertical face (--thumb_stop requires it). A center qualifies with at least
--min_support fingers under it, its center of mass inside their contact points
(--com_margin), the palm --palm_clearance off and the object --table_clearance
above the table; then the posture must have no more hand self collision than
the current start. Fingers that cannot reach under the object are posed
--clearance off it, nearest the current start. The best center (most fingers,
then the widest margin) is printed; --write puts q_init_wuji and q_init_objects
in the task's sim_params.yaml. Check it with settle_suspended.py.

Hand surfaces as in fit_suspended_start.py (wuji_sim --glove_covers' pieces,
else the link hulls) against model.object_signed_distance.
"""
import argparse
import json
import itertools
import multiprocessing
from pathlib import Path
import sys

import numpy as np
from pydrake.all import Quaternion, RigidTransform, RotationMatrix
from scipy.optimize import minimize
from scipy.spatial import ConvexHull, Delaunay

WUJI = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WUJI))
sys.path.insert(0, str(WUJI / "helpers"))
import parameters  # noqa: E402
import model  # noqa: E402
import make_task_folders  # noqa: E402
from fit_task_start import Scene  # noqa: E402
from fit_suspended_start import body_points  # noqa: E402

FINGERS = ("thumb", "index_finger", "middle_finger", "ring_finger", "pinky")


class Cradle:
    def __init__(self, task, args, hand="right"):
        parameters.use_task(task)
        self.args = args
        self.params = parameters.task_params()
        self.kind = self.params["object"]
        sim = parameters.load_parameters("sim_params_file")
        self.q_ref = np.asarray(sim["q_init_wuji"], dtype=float)
        self.pose_ref = np.asarray(sim["q_init_objects"][0], dtype=float)
        wxyz = np.asarray(args.wxyz if args.wxyz else self.pose_ref[:4], dtype=float)
        self.R = RotationMatrix(Quaternion(wxyz / np.linalg.norm(wxyz)))
        glove = model.ROOT / "urdf/wuji/urdf" / f"{hand}_glove.urdf"
        self.hm = model.HandModel(hand, hand_model_path=glove, world_pose=model.table_world_pose(hand))
        self.points = body_points(self.hm)
        self.plant = self.hm.plant
        self.context = self.plant.GetMyContextFromRoot(self.hm.context)
        self.finger_bodies = [[n for n in self.points if n.startswith(f"{hand[0]}_{f}_")] for f in FINGERS]
        self.palm = [n for n in self.points if "wrist" in n]
        self.scene = Scene(task, hand)
        # --limit_margin: keep every joint this far inside its limits. A joint
        # resting just short of its stop (e.g. a DIP at 1.55 of 1.57) made the
        # OSC hold servo's braking envelope fight the sim's compliant stop: the
        # hand alone went unstable.
        m = getattr(args, "limit_margin", 0.)
        self.lower, self.upper = self.scene.lower + m, self.scene.upper - m
        # No finger may touch another: a finger-finger contact chatters with the
        # OSC hold servo (the hand alone went unstable at 13 um of self contact).
        self.allow = self.scene.self_penetration(self.q_ref) + 1e-4
        self.finger_gap = args.finger_gap

    def finger_clearance(self, q, fingers=None):
        """Smallest signed distance (m) between two different fingers' links
        (fingers: only pairs involving these finger indices), capped at 5 mm."""
        self.scene.set(q)
        query = self.scene.query()
        inspector = query.inspector()
        plant = self.scene.plant

        def finger_of(g):
            name = plant.GetBodyFromFrameId(inspector.GetFrameId(g)).name()
            return next((i for i, f in enumerate(FINGERS) if f"_{f}_" in name), None)

        best = .005
        for pair in query.ComputeSignedDistancePairwiseClosestPoints(.005):
            a, b = finger_of(pair.id_A), finger_of(pair.id_B)
            if a is None or b is None or a == b:
                continue
            if fingers is not None and a not in fingers and b not in fingers:
                continue
            best = min(best, pair.distance)
        return best

    def world_points(self, q, names):
        self.hm.set_state(q)
        return {n: self.plant.EvalBodyPoseInWorld(self.context, self.plant.get_body(self.points[n][0]))
                .multiply(self.points[n][1].T).T for n in names}

    def contact(self, X_OW, world):
        """Deepest point of these world points: (signed distance, world point,
        outward object normal in world)."""
        p = X_OW.multiply(world.T).T
        d = model.object_signed_distance(self.kind, p)
        i = int(np.argmin(d))
        e = 1e-5
        grad = np.array([(model.object_signed_distance(self.kind, p[i] + e * a) -
                          model.object_signed_distance(self.kind, p[i] - e * a))[0] / (2 * e)
                         for a in np.eye(3)])
        n = X_OW.inverse().rotation().multiply(grad / max(np.linalg.norm(grad), 1e-9))
        return d[i], world[i], n

    def solve_finger(self, f, X_WO, q_base, role):
        """Finger f's joints for its role (None if it cannot): "under", its
        fingertip (distal link) pressing --press into the object at a point
        under it (outward object normal at least --under down), carrying weight
        by normal force; "side", its fingertip on a vertical face (|normal z|
        <= 0.3), a stop. No point of the finger deeper, all of it 3 mm above
        the table."""
        X_OW = X_WO.inverse()
        names = self.finger_bodies[f]
        tip = [n for n in names if n.endswith("_distal")]
        idx = slice(4 * f, 4 * f + 4)
        press, under = self.args.press, self.args.under

        def unpack(x):
            q = q_base.copy()
            q[idx] = x
            return q

        def collision(x):
            self.scene.set(unpack(x))
            return self.scene.self_penetration(unpack(x))

        def terms(x):
            points = self.world_points(unpack(x), names)
            d, point, n = self.contact(X_OW, np.vstack([points[t] for t in tip]))
            whole = np.vstack(list(points.values()))
            return d, point, n, whole[:, 2].min(), self.contact(X_OW, whole)[0]

        R_OW = X_OW.rotation().matrix()
        face = self.args.face

        def direction(n):
            if role != "under":
                return max(0., abs(n[2]) - .3) ** 2
            # --face: on a flat face (object-frame normal along a face axis),
            # not the rounded edge between faces.
            flat = max(0., face - np.abs(R_OW @ n).max()) ** 2 if face else 0.
            return max(0., n[2] + under) ** 2 + flat

        def cost(x):
            d, _, n, _, _ = terms(x)
            return 1e6 * (d + press) ** 2 + 1e2 * direction(n) + 1e-6 * np.sum(
                (x - self.q_ref[idx]) ** 2)

        constraints = [{"type": "ineq", "fun": lambda x: terms(x)[4] + press + 3e-4},
                       {"type": "ineq", "fun": lambda x: terms(x)[3] - .003},
                       {"type": "ineq", "fun": lambda x: self.allow - collision(x)}]
        if self.finger_gap is not None:
            constraints.append({"type": "ineq", "fun": lambda x: self.finger_clearance(unpack(x), [f]) - self.finger_gap})
        lo, hi = self.lower[idx], self.upper[idx]
        bounds = list(zip(lo, hi))
        # The hook (user's posture): MCP straight down, the PIP lightly flexed,
        # the DIP flexed so the fingertip pad turns up under the object.
        starts = [np.array([1.55, 0., .4, 1.]), np.array([1.55, 0., .5, 1.3]),
                  np.array([1.5, 0., .25, 1.4]), np.array([1.45, 0., .6, .9]),
                  self.q_ref[idx], np.array([1.5, 0., 1.5, .2])]
        # Seed from a grid over the hook region (SLSQP alone slides out of it):
        # the postures whose fingertip is closest to the target contact.
        if role == "under":
            grid = []
            if FINGERS[f] == "thumb":
                axes = [np.linspace(l, h, 7) for l, h in zip(lo, hi)]
            else:
                axes = [np.linspace(self.args.mcp_low, 1.57, 8), (-.15, 0., .15),
                        np.linspace(0., self.args.pip_high, 10), np.linspace(.5, 1.57, 10)]
            for values in itertools.product(*axes):
                x = np.clip(values, lo, hi)
                td, _, n, low, whole = terms(x)
                score = (1e6 * (td + press) ** 2 + 1e2 * direction(n)
                         + 1e6 * max(0., -(whole + press + 3e-4)) ** 2 + 1e6 * max(0., .003 - low) ** 2)
                grid.append((score, x))
            grid.sort(key=lambda g: g[0])
            # Of the closest, those without hand self collision.
            grid = [g for g in grid[:40] if collision(g[1]) <= self.allow] or grid
            grid.sort(key=lambda g: g[0])
            starts = [g[1] for g in grid[:4]] + starts[:2]
        best = None
        for start in starts:
            r = minimize(cost, np.clip(start, lo, hi), method="SLSQP", bounds=bounds,
                         constraints=constraints, options={"maxiter": 150, "ftol": 1e-12})
            x = np.clip(r.x, lo, hi)
            d, point, n, low, whole = terms(x)
            ok = (abs(d + press) < 2e-4 and direction(n) < 1e-6 and low >= .0028
                  and whole >= -press - 5e-4 and collision(x) <= self.allow
                  and (self.finger_gap is None or
                       self.finger_clearance(unpack(x), [f]) >= self.finger_gap - 1e-4))
            if ok and (best is None or cost(x) < best[0]):
                best = (cost(x), x, point, n)
        return None if best is None else best[1:]

    def clear_finger(self, f, X_WO, q_base):
        """Finger f nearest the current start with every point --clearance off
        the object and 3 mm above the table."""
        X_OW = X_WO.inverse()
        names = self.finger_bodies[f]
        idx = slice(4 * f, 4 * f + 4)

        def margins(x):
            q = q_base.copy()
            q[idx] = x
            world = np.vstack(list(self.world_points(q, names).values()))
            return np.array([self.contact(X_OW, world)[0] - self.args.clearance, world[:, 2].min() - .003])

        r = minimize(lambda x: np.sum((x - self.q_ref[idx]) ** 2), self.q_ref[idx], method="SLSQP",
                     bounds=list(zip(self.lower[idx], self.upper[idx])),
                     constraints=[{"type": "ineq", "fun": margins}], options={"maxiter": 150})
        x = np.clip(r.x, self.lower[idx], self.upper[idx])
        return x if margins(x).min() >= -2e-4 else None

    def evaluate(self, center, tilt=(0., 0., 0.)):
        # tilt: degrees about world x, then world y, then world z (yaw about
        # the center), on top of the base attitude.
        Rt = (RotationMatrix.MakeZRotation(np.radians(tilt[2])) @
              RotationMatrix.MakeYRotation(np.radians(tilt[1])) @
              RotationMatrix.MakeXRotation(np.radians(tilt[0])) @ self.R)
        X_WO = RigidTransform(Rt, center)
        R = Rt.matrix()
        if center[2] - model.support_depth(self.kind, R) < self.args.table_clearance:
            return None
        world = self.world_points(self.q_ref, self.palm)
        if min(self.contact(X_WO.inverse(), w)[0] for w in world.values()) < self.args.palm_clearance:
            return None
        # Fingers not yet placed wait straight, out of the hook region.
        q = np.clip(np.zeros(20), self.lower, self.upper)
        support, stops = {}, {}
        for f in range(5):
            role = "under" if FINGERS[f] != "thumb" or self.args.thumb_under else "side"
            solved = self.solve_finger(f, X_WO, q, role)
            if solved is not None:
                q[4 * f:4 * f + 4] = solved[0]
                (support if role == "under" else stops)[FINGERS[f]] = solved[1:]
        if len(support) < self.args.min_support or (self.args.thumb_stop and not stops):
            return None
        for f in range(5):
            if FINGERS[f] not in support and FINGERS[f] not in stops:
                x = self.clear_finger(f, X_WO, q)
                if x is None:
                    return None
                q[4 * f:4 * f + 4] = x
        xy = np.array([p[:2] for p, _ in support.values()])
        try:
            hull = ConvexHull(xy)
        except Exception:
            return None
        com = center[:2]
        if not Delaunay(xy[hull.vertices]).find_simplex(com) >= 0:
            return None
        # Distance from the COM to the hull's edges (inside: positive).
        margin = min(-(eq[:2] @ com + eq[2]) for eq in hull.equations)
        if margin < self.args.com_margin:
            return None
        self.scene.set(q)
        if self.scene.self_penetration(q) > self.allow:
            return None
        if self.finger_gap is not None and self.finger_clearance(q) < self.finger_gap - 1e-4:
            return None
        worst = min(-n[2] for _, n in support.values())
        support.update({f"{k} (stop)": v for k, v in stops.items()})
        return q, support, margin, worst, Rt


_worker = None


def _init(task, args):
    global _worker
    import warnings
    warnings.filterwarnings("ignore")
    _worker = Cradle(task, args)


def _evaluate(job):
    return _worker.evaluate(*job)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("task")
    parser.add_argument("--press", type=float, default=5e-4)
    parser.add_argument("--under", type=float, default=.8,
                        help="each support's outward object normal points at least this far down "
                             "(1: the bottom face; the fingertip carries the weight by normal force)")
    parser.add_argument("--thumb_under", action="store_true",
                        help="the thumb's fingertip supports from below too (the rear support "
                             "behind the fingers' hook line), instead of stopping a side")
    parser.add_argument("--thumb_stop", action="store_true",
                        help="require the thumb's fingertip on a vertical face (a side stop)")
    parser.add_argument("--clearance", type=float, default=2e-3)
    parser.add_argument("--palm_clearance", type=float, default=4e-3)
    parser.add_argument("--table_clearance", type=float, default=.015)
    parser.add_argument("--min_support", type=int, default=3)
    parser.add_argument("--com_margin", type=float, default=.004)
    parser.add_argument("--x", type=float, nargs="+", default=[-.01, 0., .01, .02])
    parser.add_argument("--y", type=float, nargs="+", default=[-.02, -.01, 0., .01, .02, .03, .04])
    parser.add_argument("--z", type=float, nargs="+", default=[.07, .065, .06, .055, .05, .045])
    parser.add_argument("--tilt_x", type=float, nargs="+", default=[0.],
                        help="object tilts (degrees) about world x to try, on top of the start's attitude")
    parser.add_argument("--mcp_low", type=float, default=1.2,
                        help="seed grid: lowest MCP flexion (rad; the hook points the MCP down)")
    parser.add_argument("--pip_high", type=float, default=1.0,
                        help="seed grid: highest PIP flexion (rad; raise it for a tight curl "
                             "around a thin object close under the palm)")
    parser.add_argument("--limit_margin", type=float, default=0.,
                        help="every joint at least this far (rad) inside its limits (e.g. 0.05)")
    parser.add_argument("--finger_gap", type=float,
                        help="every two fingers at least this far apart (m; e.g. 0.001): a "
                             "finger-finger contact chatters with the OSC hold servo")
    parser.add_argument("--wxyz", type=float, nargs=4,
                        help="the object's base attitude (default: the current start's)")
    parser.add_argument("--tilt_y", type=float, nargs="+", default=[0.])
    parser.add_argument("--yaw", type=float, nargs="+", default=[0.],
                        help="object yaws (degrees) about world z to try, after the tilts")
    parser.add_argument("--face", type=float, default=0.,
                        help="each support on a flat face: its object-frame normal within "
                             "acos(face) of a face axis (e.g. 0.99; 0: off)")
    parser.add_argument("--jobs", type=int, default=max(1, multiprocessing.cpu_count() // 2))
    parser.add_argument("--write", action="store_true")
    parser.add_argument("--dump", help="write every cradle found (JSON) here")
    args = parser.parse_args()
    jobs = [(np.array(c[:3]), c[3:]) for c in
            itertools.product(args.x, args.y, args.z, args.tilt_x, args.tilt_y, args.yaw)]
    with multiprocessing.Pool(args.jobs, initializer=_init, initargs=(args.task, args)) as pool:
        results = pool.map(_evaluate, jobs)
    cradle = Cradle(args.task, args)
    best = None
    found = []
    for ((x, y, z), tilt), result in zip(jobs, results):
        if result is None:
            continue
        q, support, margin, worst, Rt = result
        print(f"center ({x:+.3f}, {y:+.3f}, {z:.3f}) tilt {tilt}: {len(support)} supports "
              f"({', '.join(support)}), COM margin {1e3*margin:.1f} mm, "
              f"worst normal {worst:.2f} down", flush=True)
        found.append({"center": [x, y, z], "tilt": list(tilt), "supports": list(support),
                      "margin": margin, "worst_normal": worst, "q_init_wuji": q.tolist(),
                      "q_init_objects": np.r_[Rt.ToQuaternion().wxyz(), [x, y, z]].tolist()})
        # Most supports, then the most vertical worst support, then the margin.
        score = (len(support), round(worst, 2), margin)
        if best is None or score > best[0]:
            best = (score, np.array([x, y, z]), q, support, Rt, tilt)
    if args.dump:
        Path(args.dump).write_text(json.dumps(found, indent=1))
    if best is None:
        raise SystemExit("no cradle found")
    _, center, q, support, Rt, tilt = best
    print(f"best: center {center.tolist()} tilt {tilt}")
    for name, (point, n) in support.items():
        print(f"  {name}: contact {np.round(point, 4).tolist()} normal {np.round(n, 2).tolist()}")
    print("  q_init_wuji:", np.round(q, 4).tolist())
    if args.write:
        pose = np.r_[Rt.ToQuaternion().wxyz(), center]
        folder = WUJI / args.task / "parameters"
        sim = (folder / "sim_params.yaml").read_text()
        sim = make_task_folders.set_key(sim, "q_init_wuji", make_task_folders.flow(q.tolist()))
        sim = make_task_folders.set_key(sim, "q_init_objects",
                                        f"[{make_task_folders.flow([round(v, 7) for v in pose])}]")
        (folder / "sim_params.yaml").write_text(sim)
        print(f"wrote {folder / 'sim_params.yaml'}")


if __name__ == "__main__":
    main()
