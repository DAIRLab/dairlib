"""Interactive grasp editor for the 15-deg substep test (wuji_grasp_edit.pmd).
Meshcat sliders set the 20 hand joints and the cube position at one substep
yaw; Save writes calibration/<hand>_shelf_grasp_<tag>_yaw<deg>.json, the file
wuji_substep.sh <role> <deg> <tag> (and substeps.sh LAYOUT=<tag>) load.
  python3 examples/wuji/calibration/grasp_editor.py --yaw=<deg>
      [--tag=user] [--from=rest] [--hand=right] [--port=7003]
Starts from <tag>'s file for this yaw if it exists, else <from>'s. The cube
yaw is the substep's (the sim spawns the cube at --cube_yaw_degrees=<deg>);
only its position is edited. The sim drops it from 2 mm above cube_center.
Meshcat (http://localhost:<port>):
  sliders  joints (rad) and cube x/y/z (mm)
  buttons  Save (this yaw), Save + mirror (also yaw +-90: the cube is
           90-deg symmetric, identical geometry), Reload, Cube onto palm
           (z = palm top + half the cube)
  spheres  per finger the two contacts joint-space C3 resolves (its closest
           contact sphere, then the closest on another link), enlarged:
           green < 1 mm off the cube, yellow < 5 mm, red farther
  "collision" (scene tree) toggles the sim's collision meshes
The terminal prints, on every change: per finger the C3 contacts' links and
gaps, the min mesh distance of each link to the cube (what the sim
collides; < 0 = penetration), finger/finger and finger/palm penetrations,
and joints within 0.1 rad of a limit (PD chatter against a joint stop)."""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
from pydrake.all import (AddMultibodyPlantSceneGraph, DiagramBuilder, Meshcat, MeshcatParams,
                         MeshcatVisualizer, MeshcatVisualizerParams, Parser, RigidTransform,
                         Rgba, Role, Sphere)

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from model import CUBE_SIZE, add_hand, load_config  # noqa: E402
from parameters import ROOT, load_parameters  # noqa: E402

HERE = Path(__file__).resolve().parent
FINGERS = ("thumb", "index", "middle", "ring", "pinky")
LINKS = ("proximal", "proximal_abd", "middle", "distal")
HALF = CUBE_SIZE / 2
LIMIT_WARN = .1


def short(body):
    """Link part of a body name (without the hand prefix)."""
    return next(l for l in ("proximal_abd", "proximal", "middle", "distal") if body.endswith(l))


def link_body(hand, finger, link):
    name = "thumb" if finger == "thumb" else ("pinky" if finger == "pinky" else finger + "_finger")
    return f"{hand[0]}_{name}_{link}"


class Editor:
    def __init__(self, args):
        self.args = args
        self.hand = args.hand
        self.yaw = float(args.yaw)
        builder = DiagramBuilder()
        self.plant, self.scene_graph = AddMultibodyPlantSceneGraph(builder, 0.0)
        self.hand_index = add_hand(self.plant, self.hand, self.scene_graph)
        cube_path = ROOT.parents[1] / load_parameters("sim_params_file")["object_models"][0]
        self.cube_index = Parser(self.plant).AddModels(str(cube_path))[0]
        self.plant.Finalize()
        self.meshcat = Meshcat(MeshcatParams(port=args.port))
        MeshcatVisualizer.AddToBuilder(builder, self.scene_graph, self.meshcat,
                                       MeshcatVisualizerParams(role=Role.kIllustration))
        MeshcatVisualizer.AddToBuilder(builder, self.scene_graph, self.meshcat,
                                       MeshcatVisualizerParams(role=Role.kProximity,
                                                               prefix="collision", visible_by_default=False))
        self.diagram = builder.Build()
        self.context = self.diagram.CreateDefaultContext()
        self.pc = self.plant.GetMyMutableContextFromRoot(self.context)
        plant = self.plant
        self.joints = [plant.get_joint(j) for j in plant.GetJointIndices(self.hand_index)
                       if plant.get_joint(j).num_positions()]
        self.lower = np.array([j.position_lower_limits()[0] for j in self.joints])
        self.upper = np.array([j.position_upper_limits()[0] for j in self.joints])
        self.config = load_config(self.hand)
        inspector = self.scene_graph.model_inspector()
        self.cube_geometry = plant.GetCollisionGeometriesForBody(
            plant.GetBodyByName("cube", self.cube_index))[0]
        # The sim's collision meshes (the legacy IK tip patches are not simulated).
        self.hand_geometries = [
            (g, plant.get_body(b).name()) for b in plant.GetBodyIndices(self.hand_index)
            for g in plant.GetCollisionGeometriesForBody(plant.get_body(b))
            if not inspector.GetName(g).endswith("_tip_patch")]
        spheres = json.load(open(HERE / f"{self.hand}_contact_spheres.json"))["spheres"]
        self.spheres = [[(s["body"], np.array(s["center"]), s["radius"]) for s in spheres
                         if s["finger"] == f] for f in range(5)]
        self.last = None
        self.clicks = {}

    # --- files -----------------------------------------------------------
    def path(self, tag, yaw):
        return HERE / f"{self.hand}_shelf_grasp_{tag}_yaw{yaw:g}.json"

    def load(self):
        for tag in (self.args.tag, self.args.__dict__["from"]):
            path = self.path(tag, self.yaw)
            if path.exists():
                g = json.load(open(path))
                print(f"loaded {path.name}")
                return np.array(g["joint_positions"], float), np.array(g["cube_center"], float)
        print("no grasp file; starting from the config's initial_q")
        return np.array(self.config["initial_q"], float), np.array(self.config["cube_position"], float)

    def save(self, mirror):
        q, c = self.read()
        yaws = [self.yaw] + ([self.yaw + 90 if self.yaw < 90 else self.yaw - 90] if mirror else [])
        for yaw in yaws:
            path = self.path(self.args.tag, yaw)
            path.write_text(json.dumps(dict(
                description="Hand-set grasp (grasp_editor.py)",
                joint_positions=q.tolist(), cube_center=c.tolist(), cube_yaw_degrees=yaw,
                c3_contacts=[[link, round(gap, 2)] for link, gap in self.c3_contacts()]),
                indent=2))
            print(f"saved {path.relative_to(ROOT.parents[1])}")

    # --- sliders ---------------------------------------------------------
    def slider_names(self):
        return [j.name()[2:] for j in self.joints] + ["cube x (mm)", "cube y (mm)", "cube z (mm)"]

    def set_sliders(self, q, c):
        for name, value in zip(self.slider_names(), list(q) + list(1e3 * c)):
            self.meshcat.SetSliderValue(name, value)

    def build_gui(self, q, c):
        for j, value, lo, hi in zip(self.joints, q, self.lower, self.upper):
            self.meshcat.AddSlider(j.name()[2:], lo, hi, .001, float(np.clip(value, lo, hi)))
        for axis, value, lo, hi in zip("xyz", 1e3 * c, (-40, 40, 20), (40, 180, 90)):
            self.meshcat.AddSlider(f"cube {axis} (mm)", lo, hi, .1, float(value))
        for name in ("Save", "Save + mirror (yaw +-90)", "Reload", "Cube onto palm"):
            self.meshcat.AddButton(name)
            self.clicks[name] = 0

    def read(self):
        values = np.array([self.meshcat.GetSliderValue(n) for n in self.slider_names()])
        return values[:20], values[20:] * 1e-3

    def clicked(self, name):
        n = self.meshcat.GetButtonClicks(name)
        hit = n > self.clicks[name]
        self.clicks[name] = n
        return hit

    # --- model -----------------------------------------------------------
    def apply(self, q, c):
        self.plant.SetPositions(self.pc, self.hand_index, q)
        yaw = np.radians(self.yaw)
        self.plant.SetPositions(self.pc, self.cube_index,
                                [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2), *c])
        self.c, self.rot = c, np.array([[np.cos(yaw), -np.sin(yaw), 0],
                                         [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
        self.diagram.ForcedPublish(self.context)

    def sphere_gaps(self, f):
        p = np.array([self.plant.EvalBodyPoseInWorld(
            self.pc, self.plant.GetBodyByName(b)).multiply(center) for b, center, _ in self.spheres[f]])
        local = np.abs((p - self.c) @ self.rot) - HALF
        d = np.linalg.norm(np.maximum(local, 0), axis=1) + np.minimum(local.max(axis=1), 0)
        return p, d - np.array([r for _, _, r in self.spheres[f]])

    def c3_contacts(self):
        """Per finger, C3's two resolved contacts: (link, gap mm)."""
        out = []
        for f in range(5):
            p, g = self.sphere_gaps(f)
            order = np.argsort(g)
            first = order[0]
            body = self.spheres[f][first][0]
            second = next(i for i in order[1:] if self.spheres[f][i][0] != body)
            for k, i in enumerate((first, second)):
                b, _, r = self.spheres[f][i]
                out.append((b[2:], 1e3 * g[i]))
                color = (Rgba(0, .8, 0, .8) if g[i] < .001 else
                         Rgba(1, .8, 0, .8) if g[i] < .005 else Rgba(1, 0, 0, .8))
                path = f"c3_contacts/{FINGERS[f]}/{k}"
                self.meshcat.SetObject(path, Sphere(max(r, .0015)), color)
                self.meshcat.SetTransform(path, RigidTransform(p[i]))
        return out

    def report(self, q):
        query = self.scene_graph.get_query_output_port().Eval(
            self.scene_graph.GetMyContextFromRoot(self.context))
        inspector = query.inspector()
        link_dist = {}
        for g, body in self.hand_geometries:
            d = query.ComputeSignedDistancePairClosestPoints(g, self.cube_geometry).distance
            link_dist[body] = min(link_dist.get(body, np.inf), d)
        contacts = self.c3_contacts()
        lines = [f"--- yaw {self.yaw:g}  cube ({1e3 * self.c[0]:.1f}, {1e3 * self.c[1]:.1f}, "
                 f"{1e3 * self.c[2]:.1f}) mm  palm-cube {1e3 * link_dist[self.hand[0] + '_wrist']:+.1f} mm"]
        lines.append("finger  C3 contacts (link, gap mm)     "
                     "mesh to cube (mm): knuckle first middle distal")
        for f, finger in enumerate(FINGERS):
            c3 = "  ".join(f"{short(link):>12} {gap:+5.1f}" for link, gap in contacts[2 * f:2 * f + 2])
            mesh = " ".join(f"{1e3 * link_dist[link_body(self.hand, finger, l)]:+6.1f}" for l in LINKS)
            lines.append(f"{finger:7s} {c3}    {mesh}")
        pens = set()
        for pair in query.ComputePointPairPenetration():
            names = [inspector.GetName(g) for g in (pair.id_A, pair.id_B)]
            if pair.depth < 2e-4 or any(n.endswith("_tip_patch") for n in names):
                continue
            bodies = sorted(self.plant.GetBodyFromFrameId(inspector.GetFrameId(g)).name()[2:]
                            for g in (pair.id_A, pair.id_B))
            if "cube" in bodies:
                continue
            pens.add(f"{bodies[0]}/{bodies[1]} {1e3 * pair.depth:.1f} mm")
        if pens:
            lines.append("self-penetration: " + ", ".join(sorted(pens)))
        near = [f"{j.name()[2:]} ({q[i]:+.2f} in [{self.lower[i]:+.2f}, {self.upper[i]:+.2f}])"
                for i, j in enumerate(self.joints)
                if min(q[i] - self.lower[i], self.upper[i] - q[i]) < LIMIT_WARN]
        if near:
            lines.append("near a joint limit: " + ", ".join(near))
        print("\n".join(lines), flush=True)

    # --- loop ------------------------------------------------------------
    def run(self):
        q, c = self.load()
        self.build_gui(q, c)
        print(f"grasp editor: open http://localhost:{self.args.port}  (saves to "
              f"{self.path(self.args.tag, self.yaw).name})", flush=True)
        changed_at = None
        while True:
            if self.clicked("Reload"):
                self.set_sliders(*self.load())
            if self.clicked("Cube onto palm"):
                self.meshcat.SetSliderValue("cube z (mm)", 1e3 * (self.config["palm_top"] + HALF))
            q, c = self.read()
            key = tuple(np.round(np.concatenate([q, c]), 6))
            if key != self.last:
                self.last = key
                self.apply(q, c)
                changed_at = time.time()
            if changed_at is not None and time.time() - changed_at > .3:
                self.report(q)  # Once the sliders rest.
                changed_at = None
            if self.clicked("Save"):
                self.save(mirror=False)
            if self.clicked("Save + mirror (yaw +-90)"):
                self.save(mirror=True)
            time.sleep(.03)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--yaw", type=float, required=True, help="substep start yaw (deg)")
    parser.add_argument("--tag", default="user", help="grasp tag to save (and load) as")
    parser.add_argument("--from", default="rest", help="grasp tag to start from")
    parser.add_argument("--hand", default="right")
    parser.add_argument("--port", type=int, default=7003)
    Editor(parser.parse_args()).run()
