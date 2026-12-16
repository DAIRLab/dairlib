#!/usr/bin/env python3
"""Fit a palm-down task's in-hand start: the object held in the air by a
fingertip grasp (wuji_task.h, task_params in_hand).

  python3 examples/wuji/helpers/fit_suspended_start.py cube/palm_down \
      --touch=thumb,index,middle [--press=0.0007] [--write]

Unknowns: the hand posture and the object's position and yaw (its attitude is
kept from the current start). The --touch links press --press into the object.
Default, an opposed squeeze: at points whose surface normals cancel (
|sum| <= --max_normal_sum; friction then carries the weight); cube and rod contacts at mid-height of the
side faces. --support: a cradle instead, the contacts under the object
carrying its weight (normals' sum at least --support down, balanced sideways),
which needs no squeeze. Every other hand surface stays --clearance off the object, the
object stays --palm_clearance off the palm and --table_clearance above the
table, the fingers stay 3 mm above the table, and self collision is no worse
than at the reference posture (the current start). Hand surfaces are the ones
wuji_sim --glove_covers puts against the object (lift_glove_starts.hand_points:
glove pieces, else link hulls), against the object's exact shape
(model.object_signed_distance).

Prints the fit; --write puts q_init_wuji and q_init_objects in the task's
sim_params.yaml. Check it with helpers/lift_glove_starts.py's settle (the
pmd's OSC holding the posture): settle_suspended.py.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
import trimesh
from pydrake.all import Convex, Mesh, Quaternion, RigidTransform, RotationMatrix, RollPitchYaw
from scipy.optimize import minimize

WUJI = Path(__file__).resolve().parents[1]
REPO = WUJI.parents[1]
sys.path.insert(0, str(WUJI))
sys.path.insert(0, str(WUJI / "helpers"))
import parameters  # noqa: E402
import model  # noqa: E402
import make_task_folders  # noqa: E402
from fit_task_start import Scene  # noqa: E402


def body_points(hand_model, samples=1500):
    """Per hand body: its contact surface points in the body frame (the glove
    pieces wuji_sim --glove_covers uses, else its collision hulls). Seeded:
    the same points (and fit) every run."""
    np.random.seed(0)
    plant = hand_model.plant
    inspector = hand_model.scene_graph.model_inspector()
    side = "right" if plant.get_body(plant.GetBodyIndices(hand_model.hand_index)[0]).name()[0] == "r" \
        else "left"
    glove = json.loads((model.ROOT / "urdf/wuji/meshes" / side / "cover/compliant/compliant.json")
                       .read_text())["bodies"]
    out = {}
    for body in plant.GetBodyIndices(hand_model.hand_index):
        name = plant.get_body(body).name()
        if name.endswith("_cover"):
            continue
        local = []
        if name in glove:
            for piece in glove[name]:
                mesh = trimesh.load(REPO / piece["mesh"], force="mesh")
                local.append(np.vstack((mesh.vertices, mesh.sample(samples // 2))))
        else:
            for geometry in plant.GetCollisionGeometriesForBody(plant.get_body(body)):
                shape = inspector.GetShape(geometry)
                if not isinstance(shape, (Mesh, Convex)):
                    continue
                mesh = trimesh.load(str(shape.source().path()), force="mesh").convex_hull
                X_BG = inspector.GetPoseInFrame(geometry)
                local.append(X_BG.multiply(np.vstack((mesh.vertices, mesh.sample(samples))).T).T)
        if local:
            out[name] = (body, np.vstack(local))
    return out


class Fit:
    def __init__(self, task, touch, press, clearance, palm_clearance, table_clearance,
                 max_normal_sum, support=0., horizontal=None, hand="right"):
        parameters.use_task(task)
        self.params = parameters.task_params()
        self.kind = self.params["object"]
        sim = parameters.load_parameters("sim_params_file")
        self.q_ref = np.asarray(sim["q_init_wuji"], dtype=float)
        self.pose_ref = np.asarray(sim["q_init_objects"][0], dtype=float)
        self.R0 = RotationMatrix(Quaternion(self.pose_ref[:4] / np.linalg.norm(self.pose_ref[:4])))
        glove = model.ROOT / "urdf/wuji/urdf" / f"{hand}_glove.urdf"
        self.hm = model.HandModel(hand, hand_model_path=glove, world_pose=model.table_world_pose(hand))
        self.points = body_points(self.hm)
        self.names = list(self.points)
        # A finger means its distal link; finger/link another of its links
        # (e.g. index/middle: r_index_finger_middle).
        self.touch = []
        for spec in touch:
            finger, _, link = spec.partition("/")
            found = [n for n in self.names if n.startswith(f"{hand[0]}_{finger}")
                     and n.endswith("_" + (link or "distal"))]
            if len(found) != 1:
                raise SystemExit(f"touch {spec}: links {found}")
            self.touch += found
        self.palm = [n for n in self.names if "wrist" in n]
        self.free = [n for n in self.names if n not in self.touch and n not in self.palm]
        self.press, self.clearance = press, clearance
        self.max_normal_sum = max_normal_sum
        self.support = support
        self.horizontal = horizontal
        self.palm_clearance, self.table_clearance = palm_clearance, table_clearance
        self.scene = Scene(task, hand)  # bare hand: self collision, joint limits
        self.lower, self.upper = self.scene.lower, self.scene.upper
        self.allow = self.scene.self_penetration(self.q_ref) + 1e-4

    def object_pose(self, v):
        R = RotationMatrix(RollPitchYaw(0, 0, v[23])) @ self.R0
        return RigidTransform(R, v[20:23])

    def evaluate(self, v):
        """Per body: (min signed distance to the object, its point, the object
        normal there); and the lowest world z of the finger points."""
        self.hm.set_state(v[:20])
        plant, context = self.hm.plant, self.hm.plant.GetMyContextFromRoot(self.hm.context)
        X_WO = self.object_pose(v)
        X_OW = X_WO.inverse()
        out, lowest = {}, np.inf
        for name, (body, local) in self.points.items():
            world = plant.EvalBodyPoseInWorld(context, plant.get_body(body)).multiply(local.T).T
            if name not in self.palm:
                lowest = min(lowest, world[:, 2].min())
            p = X_OW.multiply(world.T).T
            d = model.object_signed_distance(self.kind, p)
            i = int(np.argmin(d))
            e = 1e-5
            grad = np.array([(model.object_signed_distance(self.kind, p[i] + e * a) -
                              model.object_signed_distance(self.kind, p[i] - e * a))[0] / (2 * e)
                             for a in np.eye(3)])
            n = X_WO.rotation().multiply(grad / max(np.linalg.norm(grad), 1e-9))
            out[name] = (d[i], world[i], n)
        return out, lowest

    def cost(self, v):
        r, _ = self.evaluate(v)
        center = v[20:23]
        c = sum((r[n][0] + self.press) ** 2 for n in self.touch) * 1e6
        c += np.sum(np.sum([r[n][2] for n in self.touch], axis=0) ** 2) * 1e-2
        if self.kind in ("cube", "rod") and not self.support:
            c += sum((r[n][1][2] - center[2]) ** 2 for n in self.touch) * 1e2
        c += np.sum((v[:20] - self.q_ref) ** 2) * 1e-4
        return c

    def constraints(self, v):
        r, lowest = self.evaluate(v)
        g = [r[n][0] - self.clearance for n in self.free]
        g += [r[n][0] - self.palm_clearance for n in self.palm]
        R = self.object_pose(v).rotation().matrix()
        g.append(v[22] - model.support_depth(self.kind, R) - self.table_clearance)
        g.append(lowest - .003)
        total = np.sum([r[n][2] for n in self.touch], axis=0)
        if self.horizontal is not None:
            g += [self.horizontal - abs(r[n][2][2]) for n in self.touch]
        if self.support:
            # A cradle: contacts under the object (outward normals down) carry
            # its weight; sideways they balance.
            g.append(self.max_normal_sum - np.linalg.norm(total[:2]))
            g.append(-total[2] - self.support)
        else:
            g.append(self.max_normal_sum - np.linalg.norm(total))
        self.scene.set(v[:20])
        g.append(self.allow - self.scene.self_penetration(v[:20]))
        return np.array(g)

    def report(self, v):
        r, lowest = self.evaluate(v)
        R = self.object_pose(v).rotation().matrix()
        lines = [f"object center {np.round(v[20:23], 4).tolist()} yaw {np.degrees(v[23]):.1f} deg, "
                 f"bottom {1e3*(v[22]-model.support_depth(self.kind, R)):.1f} mm above the table, "
                 f"lowest finger point z {1e3*lowest:.1f} mm"]
        for n in self.touch:
            lines.append(f"  touch {n}: depth {-1e3*r[n][0]:.2f} mm at {np.round(r[n][1], 4).tolist()} "
                         f"normal {np.round(r[n][2], 2).tolist()}")
        lines.append(f"  normal sum {np.round(np.sum([r[n][2] for n in self.touch], axis=0), 2).tolist()}")
        worst = min(self.free, key=lambda n: r[n][0])
        lines.append(f"  closest other link {worst} {1e3*r[worst][0]:.2f} mm; palm "
                     f"{1e3*min(r[n][0] for n in self.palm):.1f} mm; |q - q_ref| "
                     f"{np.linalg.norm(v[:20]-self.q_ref):.3f} rad")
        return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("task")
    parser.add_argument("--touch", required=True,
                        help="fingers (their distal links), e.g. thumb,index,middle; finger/link "
                             "for another link, e.g. index/middle")
    parser.add_argument("--press", type=float, default=7e-4, help="m into the object")
    parser.add_argument("--clearance", type=float, default=2e-3)
    parser.add_argument("--palm_clearance", type=float, default=4e-3)
    parser.add_argument("--table_clearance", type=float, default=.02)
    parser.add_argument("--max_normal_sum", type=float, default=.25,
                        help="|sum of the touch normals| at most this (0: perfectly opposed)")
    parser.add_argument("--support", type=float, default=0.,
                        help="A cradle: the touch normals' sum points at least this far down "
                             "(contacts under the object carry it); --max_normal_sum then bounds "
                             "only its horizontal part. 0: an opposed squeeze")
    parser.add_argument("--horizontal", type=float, default=None,
                        help="every touch normal within this of horizontal (|n_z| <= it): side "
                             "contacts only, no pressing on a top face")
    parser.add_argument("--center", type=float, nargs=3, help="initial object center (m)")
    parser.add_argument("--yaw", type=float, default=0., help="initial extra yaw (deg)")
    parser.add_argument("--write", action="store_true")
    args = parser.parse_args()
    fit = Fit(args.task, args.touch.split(","), args.press, args.clearance, args.palm_clearance,
              args.table_clearance, args.max_normal_sum, args.support, args.horizontal)
    center = np.asarray(args.center) if args.center else fit.pose_ref[4:7]
    v0 = np.r_[fit.q_ref, center, np.deg2rad(args.yaw)]
    bounds = list(zip(fit.lower, fit.upper)) + [(c - .04, c + .04) for c in center] + [(-np.pi, np.pi)]
    result = minimize(fit.cost, v0, method="SLSQP", bounds=bounds,
                      constraints=[{"type": "ineq", "fun": fit.constraints}],
                      options={"maxiter": 400, "ftol": 1e-12})
    v = result.x
    v[:20] = np.clip(v[:20], fit.lower, fit.upper)
    g = fit.constraints(v)
    print(f"{args.task}: {result.message}; cost {fit.cost(v):.4g}; worst constraint {1e3*g.min():.2f} mm")
    print(fit.report(v))
    if args.write:
        if g.min() < -2e-4:
            raise SystemExit("not written: constraints violated")
        q = fit.object_pose(v).rotation().ToQuaternion().wxyz()
        pose = np.r_[q / np.linalg.norm(q), v[20:23]]
        folder = WUJI / args.task / "parameters"
        sim = (folder / "sim_params.yaml").read_text()
        sim = make_task_folders.set_key(sim, "q_init_wuji", make_task_folders.flow(v[:20].tolist()))
        sim = make_task_folders.set_key(sim, "q_init_objects",
                                        f"[{make_task_folders.flow([round(x, 7) for x in pose])}]")
        (folder / "sim_params.yaml").write_text(sim)
        print(f"wrote {folder / 'sim_params.yaml'}")


if __name__ == "__main__":
    main()
