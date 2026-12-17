#!/usr/bin/env python3
"""Create the Wuji object/scene task folders' parameters/ directories
(examples/wuji/<object>/<scene>/parameters, wuji_task.h):

  python3 examples/wuji/helpers/make_task_folders.py [task ...]

Each folder gets a full copy of examples/wuji/parameters/ (the files the LLM
C3/PD pipeline reads), with
- sampling_c3_controller_params.yaml naming the folder's own files and the
  task's object model;
- sampling_c3plus_options.yaml / progress_params_c3plus.yaml from the palm-up
  files (palm_up) or the table scene's table_* files (palm_down), with the
  per-contact cost lists resized to the task's resolve_contacts_to_lists
  (every finger contact keeps the source's finger value, every environment
  contact its environment value: uniform G/U per contact type);
- task_params.yaml (object, scene, LCS environment, hand pose, rod goal);
- sim_params.yaml's object model and start (q_init_wuji, q_init_objects) and
  goal_params.yaml's fallback goal from START below, unless the folder
  already has a fitted start (helpers/fit_task_start.py writes it): then that
  start is kept.
Rerunning overwrites every other parameter edit in the folder.
"""
from pathlib import Path
import json
import re
import sys

import yaml

WUJI = Path(__file__).resolve().parents[1]
SOURCE = WUJI / "parameters"
COMMON = ["goal_params.yaml", "lcm_channels_simulation.yaml", "osc_params.yaml",
          "osqp_options_joint_c3.yaml", "reposition_params.yaml", "sampling_params.yaml",
          "sim_params.yaml", "vis_params.yaml", "sampling_c3_controller_params.yaml"]
MODELS = {"cube": "examples/wuji/urdf/cube/cube.sdf", "jack": "examples/wuji/urdf/jack/jack.sdf",
          "rod": "examples/wuji/urdf/rod/rod.sdf"}
TABLE = json.loads((WUJI / "calibration/right_table_grasp.json").read_text())
SHELF = json.loads((WUJI / "calibration/right_shelf_grasp_user_yaw0.json").read_text())
# sampling_c3 kQuatAllUp: the jack on three capsule ends.
JACK_ALL_UP = [0.88047623921714, 0.279848142333121, -0.36470519963100, -0.115916895959295]
JACK_REST = 0.0178571428571429 / 3**.5 + 0.0071428571428571  # center height on a flat support
TASKS = {
    "cube/palm_up": dict(
        resolve=[1, 2, 2, 2, 2, 4], lcs_palm="tiles", lcs_object_palm="mesh",
        lcs_cube_edge_spheres=True, cube_max_dx=0.02, cube_max_dy=0.02, cube_min_y=0.073,
        start=dict(q=SHELF["joint_positions"], object=[1, 0, 0, 0, *SHELF["cube_center"]])),
    "cube/palm_down": dict(
        resolve=[1, 1, 1, 1, 1, 4], lcs_palm="table", lcs_object_palm="spheres", cube_max_dx=0.02,
        hand=(TABLE["hand_xyz"], TABLE["hand_rpy"]),
        start=dict(q=TABLE["joint_positions"], object=[1, 0, 0, 0, *TABLE["cube_center"]])),
    "jack/palm_up": dict(
        resolve=[1, 2, 2, 2, 2, 3], lcs_palm="tiles", lcs_object_palm="spheres", cube_max_dx=0.02,
        start=dict(q=SHELF["joint_positions"], object=[*JACK_ALL_UP, 0, 0.065, 0.06])),
    "jack/palm_down": dict(
        resolve=[2, 2, 2, 2, 2, 3], lcs_palm="table", lcs_object_palm="spheres", cube_max_dx=0.02,
        goal_xy=[0.0, 0.0],
        hand=([TABLE["hand_xyz"][0], TABLE["hand_xyz"][1], TABLE["hand_xyz"][2] + 2*JACK_REST - 0.05],
              TABLE["hand_rpy"]),
        start=dict(q=TABLE["joint_positions"], object=[*JACK_ALL_UP, 0, 0, JACK_REST])),
    "rod/palm_up": dict(
        resolve=[2, 2, 2, 2, 2, 4], lcs_palm="tiles", lcs_object_palm="spheres", cube_max_dx=-1,
        palm_contact_spread_distance=0.001,
        # Along-length slide: 21 cm rod, long axis 35.6 deg, 4 cm toward its wrist-side end (2026-12-10).
        rod_goal_dx=-0.032531, rod_goal_dy=-0.023275,
        start=dict(q=[0.196532795, -0.362431174, 1.259012225, 1.562398808, -0.366828701, -0.208418472, 1.717339684, 1.286428868, -0.186131373, -0.188315762, 1.29845313, 1.208228509, -0.280726968, -0.404650284, 0.741315558, 0.84032253, -0.256446897, -0.498545879, 0.718767556, 1.370300245],
                   object=[0.951759221, -0.025893449, -0.021094663, 0.305022834, 0.0096, 0.0856, 0.035])),
    "rod/palm_down": dict(
        resolve=[1, 1, 1, 1, 1, 4], lcs_palm="table", lcs_object_palm="spheres", cube_max_dx=-1,
        rod_goal_dx=-0.08,
        hand=([TABLE["hand_xyz"][0], TABLE["hand_xyz"][1], TABLE["hand_xyz"][2] - 0.03],
              TABLE["hand_rpy"]),
        start=dict(q=TABLE["joint_positions"], object=[1, 0, 0, 0, 0.04, 0, 0.01])),
}


def flow(values):
    return "[" + ", ".join(f"{v:.12g}" if isinstance(v, float) else str(v) for v in values) + "]"


def set_key(text, key, value):
    """Replace a top-level `key: [...]` (possibly multi-line) or scalar."""
    pattern = re.compile(rf"^{key}:\s*(\[[^\]]*\](\][^\n]*)?|[^\n#]*)", re.M | re.S)
    if not pattern.search(text):
        raise KeyError(key)
    return pattern.sub(lambda m: f"{key}: {value}", text, count=1)


def resize_options(text, resolve, scene):
    data = yaml.safe_load(text)
    old = data["resolve_contacts_to_lists"][0]
    n_old, n_new, finger_new = sum(old), sum(resolve), sum(resolve[:5])
    rays = 4 * n_new
    text = set_key(text, "resolve_contacts_to_lists", f"[{flow(resolve)}]")
    for key, value in data.items():
        if not (key.endswith("_list") and isinstance(value, list) and value and isinstance(value[0], list)):
            continue
        flat = value[0]
        if key in ("resolve_contacts_to_lists",) or len(flat) not in (n_old, 4 * n_old):
            continue
        per = len(flat) // n_old
        finger, env = flat[0], flat[-1]
        new = [finger] * (per * finger_new) + [env] * (per * (n_new - finger_new))
        text = set_key(text, key, f"[{flow(new)}]")
    text = set_key(text, "final_augmented_cost_contact_indices", flow(list(range(rays))))
    comment = (f"# Task copy (helpers/make_task_folders.py): resolve_contacts_to_lists "
               f"{resolve} ({n_new} contacts, {rays} rays: finger rays 0-{4*finger_new-1}, "
               f"{'table' if scene == 'palm_down' else 'palm'} rays {4*finger_new}-{rays-1}).\n")
    return comment + text


def existing_start(folder):
    path = folder / "parameters/sim_params.yaml"
    if not path.exists():
        return None
    sim = yaml.safe_load(path.read_text())
    params = yaml.safe_load((folder / "parameters/task_params.yaml").read_text())
    if not params.get("start_fitted"):
        return None
    return dict(q=sim["q_init_wuji"], object=sim["q_init_objects"][0],
                hand=(params["hand_xyz"], params["hand_rpy"]))


def make(task):
    spec = TASKS[task]
    kind, scene = task.split("/")
    folder = WUJI / task
    start = existing_start(folder)
    fitted = start is not None
    if start is None:
        start = dict(spec["start"], hand=spec.get("hand", ([0, 0, 0], [0, 0, 0])))
    out = folder / "parameters"
    out.mkdir(parents=True, exist_ok=True)
    # The query's reasoning traces (<demo_dir>/test/results; git-ignored).
    (folder / "test/results").mkdir(parents=True, exist_ok=True)
    root = f"examples/wuji/{task}/parameters/"
    for name in COMMON:
        text = (SOURCE / name).read_text()
        if name == "sampling_c3_controller_params.yaml":
            text = text.replace("examples/wuji/parameters/", root)
            text = set_key(text, "object_models", f"[{MODELS[kind]}]")
        elif name == "sim_params.yaml":
            text = set_key(text, "object_models", f"[{MODELS[kind]}]")
            text = set_key(text, "q_init_wuji", flow(start["q"]))
            text = set_key(text, "q_init_objects", f"[{flow(start['object'])}]")
        elif name == "vis_params.yaml":
            # The visualizer draws the object from this model.
            text = set_key(text, "object_vis_models", f"[{MODELS[kind]}]")
        elif name == "goal_params.yaml":
            text = set_key(text, "fixed_target_positions", f"[{flow(start['object'][4:])}]")
            text = set_key(text, "fixed_target_orientations", f"[{flow(start['object'][:4])}]")
            if task == "rod/palm_up":
                text = text.replace("# Fixed goal: a supported 180 degree world-yaw rotation of the cube.",
                                    "# Rod reference pose; the controller applies the task's XY displacement.")
                text = set_key(text, "resting_object_heights", flow([start["object"][6]]))
            if kind == "jack":
                text = set_key(text, "resting_object_heights", flow([start["object"][6]]))
                text = set_key(text, "random_goal_x_limits", flow([0.0, 0.0]) +
                               "  # unused by the jack task: goal XY is task_params' goal_xy (wuji_task.cc)")
                text = set_key(text, "random_goal_y_limits", flow([0.0, 0.0]))
        (out / name).write_text(text)
    options = "sampling_c3plus_options.yaml" if scene == "palm_up" else "table_c3plus_options.yaml"
    progress = "progress_params_c3plus.yaml" if scene == "palm_up" else "table_progress_params_c3plus.yaml"
    (out / "sampling_c3plus_options.yaml").write_text(
        resize_options((SOURCE / options).read_text(), spec["resolve"], scene))
    (out / "progress_params_c3plus.yaml").write_text((SOURCE / progress).read_text())
    params = {
        "object": kind, "scene": scene,
        "hand_xyz": list(start["hand"][0]), "hand_rpy": list(start["hand"][1]),
        "lcs_palm": spec["lcs_palm"], "lcs_object_palm": spec["lcs_object_palm"],
        "lcs_cube_edge_spheres": spec.get("lcs_cube_edge_spheres", False),
        "cube_max_dx": spec["cube_max_dx"],
        "palm_contact_spread_distance": spec.get("palm_contact_spread_distance", -1),
        "rod_goal_dx": spec.get("rod_goal_dx", 0.0),
        "start_fitted": fitted,
    }
    if "cube_max_dy" in spec:
        params["cube_max_dy"] = spec["cube_max_dy"]
    if "cube_min_y" in spec:
        params["cube_min_y"] = spec["cube_min_y"]
    if "goal_xy" in spec:
        params["goal_xy"] = spec["goal_xy"]
    if "rod_goal_dy" in spec:
        params["rod_goal_dy"] = spec["rod_goal_dy"]
    if kind == "cube":
        params["cube_goal_yaw_deg"] = spec.get("cube_goal_yaw_deg", 180.0)
    header = f"""# {task}: the Wuji task's scene (wuji_task.h TaskParams; Python: parameters.task_params).
# object: cube, jack or rod; scene: palm_up (the object on the palm) or palm_down (the
#   hand palm down above a table whose top is world z = 0).
# hand_xyz/hand_rpy: palm_down, the hand's world pose before its calibrated mount.
# lcs_palm / lcs_object_palm / lcs_cube_edge_spheres: C3's environment contacts
#   (tiles = the palm tiles, table = the table top; mesh = the cube mesh, spheres = the
#   object's contact spheres: cube corners, jack capsule ends, rod corners (palm down) or
#   rod 3 cm section corners (palm up)).
# cube_max_dx: C3 keeps the object center within this of world x = 0 (negative: off).
# cube_max_dy: C3 keeps the object center within this of the subgoal's center along
#   world y (absent or negative: off); with cube_max_dx, a box on the palm. Both
#   bounds hold at every C3 knot and in the final rollout's mode-fixed QP.
# cube_min_y: C3 keeps the object center at world y >= this (m), so it can't slide down
#   the palm toward the wrist (absent: off). cube/palm_up: 0.073 keeps at least a quarter
#   of the 40 mm cube (10 mm) over the palm pads over the MCP joints, whose tops start at
#   y 83 mm (middle pad; ring 80, index 78): 83 + 10 - 20 = 73 mm.
# palm_contact_spread_distance: >= 0, the environment group's contacts are spread out
#   when more spheres than it resolves lie within this signed distance (m).
# rod_goal_dx / rod_goal_dy: rod, goal displacement along world x and y (m).
# goal_xy: jack, the goal center's world XY (m); absent, the start center's XY.
# cube_goal_yaw_deg: cube, the goal is the start turned by this about world z (deg);
#   absent, a random axis-aligned orientation.
# start_fitted: helpers/fit_task_start.py wrote the start (sim_params q_init_*) and
#   hand pose; make_task_folders.py then keeps them.
# Python-only (query_wuji.py validate_task_subgoal): subgoal_height_tolerance (m)
#   about the resting height at the subgoal's attitude, subgoal_tilt_tolerance_degrees from a stable resting attitude.
"""
    params["subgoal_height_tolerance"] = 0.005
    # The palm's cup and first links tilt a resting object (the settled palm-up
    # starts: cube 12 deg, rod 15 deg, jack 9 deg); the table does not.
    params["subgoal_tilt_tolerance_degrees"] = 20 if scene == "palm_up" else 5
    (out / "task_params.yaml").write_text(header + yaml.safe_dump(params, sort_keys=False,
                                                                  default_flow_style=None))
    print(f"{task}: {sum(spec['resolve'])} contacts, start {'kept (fitted)' if fitted else 'reference'}")


if __name__ == "__main__":
    for task in sys.argv[1:] or TASKS:
        make(task)
