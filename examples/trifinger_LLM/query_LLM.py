#!/usr/bin/env python3
"""Three-finger adapter for the shared systems/llm provider/retry/context/LCM pipeline."""
import importlib.util
from pathlib import Path
import sys
import json

from model import ROOT, TASKS, RobotModel, parameters, sample_clearance, task_root, validate_proposal

# Load the shared client by filename: this adapter intentionally has the same
# conventional executable name as the shared systems/llm/query_LLM.py.
SHARED = ROOT.parents[1] / "systems" / "llm"
spec = importlib.util.spec_from_file_location("shared_query_LLM", SHARED / "query_LLM.py")
base = importlib.util.module_from_spec(spec)
spec.loader.exec_module(base)


class TrifingerMixin:
    reasoning_trace_filename = "test/results/query_LLM_reasoning_trace.txt"

    def __init__(self, args):
        self.task = getattr(args, "task", "yaw_180")
        self.robot = RobotModel(self.task)
        # A generated object's collision geometry is its convex pieces; send
        # those rather than its (up to 5000-face) visual mesh.
        self.include_collision_meshes = self.task == "anything"
        # Traces, token logs and PD trajectories go to the task's test/results.
        (Path(args.demo_dir) / self.reasoning_trace_filename).parent.mkdir(parents=True, exist_ok=True)
        for output in (getattr(args, "token_log_file", ""), getattr(args, "trajectory_json_file", "")):
            if output:
                Path(output).parent.mkdir(parents=True, exist_ok=True)
        super().__init__(args)
        if self.num_end_effectors != 3 or self.num_objects != 1:
            raise ValueError("Trifinger requires three end-effectors and one object")
        self.stable_poses = None
        if self.task == "anything":
            for context in self.object_contexts:
                context["obj_content"] = ""
            self.stable_poses = parameters("stable_poses.yaml", self.task)
        goal = parameters("goal_params.yaml", self.task)
        self.fallback_goals = {"positions": goal["fixed_target_positions"],
                               "orientations": goal["fixed_target_orientations"]}
        self.response_format = (
            "Return sample locations: [[x1,y1,z1],[x2,y2,z2],[x3,y3,z3]], "
            "object 0 goal orientation: [w,x,y,z], object 0 goal position: [x,y,z]. "
            "Order: fingertip_1, fingertip_2, fingertip_3."
        )

    def build_prompt(self, template_or_actual, actual_or_final=None, final_parsed=None):
        # The shared PD method injects Franka-specific environment constants;
        # fill this example's environment explicitly from its SDF/URDF instead.
        prompt = base.LLMQueryController.build_prompt(
            self, template_or_actual, actual_or_final, final_parsed)
        actual = actual_or_final if isinstance(template_or_actual, str) else template_or_actual
        actual = actual or {}
        limits = [{"finger": name, "initial": p.tolist(), "lower": lo.tolist(), "upper": hi.tolist()}
                  for name, p, lo, hi in zip(("fingertip_1", "fingertip_2", "fingertip_3"),
                      self.robot.initial, self.robot.sample_lower, self.robot.sample_upper)]
        replacements = {
            "{trifinger workspaces}": json.dumps(limits),
            "sample location: [x, y]": "sample locations: [[x1,y1,z1],[x2,y2,z2],[x3,y3,z3]]",
            "{position and velocity}": json.dumps(actual),
            "{state}": json.dumps(actual),
            "{sample or none}": json.dumps(getattr(self, "previous_sample", None)),
            "{reset to selected sample / start from current state}": "outward withdrawal of all fingers, then approach all samples before playback",
            "{table geometry and pose}": (
                "horizontal ground at world z=0; jack center z=0.0407 m when resting on three capsule ends; "
                "ground-supported center height is 0.0417*max(abs(world-Z row of rotation matrix))+0.0167 m"
                if self.task == "jack" else
                "horizontal ground at world z=0; the object rests on its lowest collision vertex: "
                "ground-supported origin height is -min over its convex-piece vertices v of (R v)_z"
                if self.task == "anything" else
                "horizontal ground at world z=0; flat cube center z=0.052 m; tilted support height is "
                "0.05*sum(abs(world-Z row of rotation matrix))+0.002 m"),
            "{geometry and poses, or none}": "no additional fixed obstacles",
            "{details, or none}": "mass, inertia and friction from supplied SDF. No dynamics rollout tool is available to the LLM",
            "{history, or none}": "prior stages are retained in the conversation; measured poses supersede predictions",
            "{history or none}": "prior stages are retained in the conversation; measured poses supersede predictions",
            "{changes or none}": "unchanged per-finger bounds, +/-0.12 m/s componentwise; OSC acceleration clamp 5 m/s^2",
        }
        for old, new in replacements.items():
            prompt = prompt.replace(old, new)
        prompt += ("\nHard sample workspace limits (world XYZ meters, inclusive): " + json.dumps(limits) +
                   "\nFor sample i, check lower[i][j] <= sample[i][j] <= upper[i][j] for "
                   "EVERY x, y, z coordinate of ALL three fingers, including unused fingers. "
                   "These bounds already include the 0.003 m inward sample margin. "
                   "Do not use another finger's bounds or the global workspace. "
                   "Reject and revise any candidate outside these limits before returning it. "
                   "All PD trajectory positions must obey these same per-finger bounds.")
        if self.stable_poses is not None:
            poses = [{"orientation_wxyz": [round(v, 5) for v in q], "origin_height": round(h, 5)}
                     for q, h in zip(self.stable_poses["orientations"], self.stable_poses["heights"])]
            prompt += ("\nThe object is the model in the supplied SDF; its collision geometry is the "
                       "convex pieces listed with it. Ground: horizontal plane at world z=0. Stable "
                       "resting poses of this object (any world yaw of each is also stable): " +
                       json.dumps(poses) + ". An object resting on the ground has origin "
                       "z = -min over its convex-piece vertices v of (R v)_z for rotation R; every "
                       "returned object position must satisfy this within 0.003 m.")
        if hasattr(self, "trajectory_json_file") and getattr(self, "spline", False):
            prompt += ("\nReturn one JSON code block: knot_dt=0.25 and exactly 20 spline knots "
                       "{t,position}; flat nine-value positions in fingertip order, no velocities. "
                       "t[k]=k*0.25; the final knot is held until 5 s. First position equals all "
                       "three flattened samples. The controller interpolates the knots with a cubic "
                       "spline at rest at the first and last knot; every point of it must obey the "
                       "bounds and the +/-0.12 m/s componentwise velocity limit.")
        elif hasattr(self, "trajectory_json_file"):
            prompt += ("\nReturn one JSON code block: dt=0.05 and exactly 100 trajectory records "
                       "{t,position,velocity}; flat nine-value arrays in fingertip order. "
                       "t[k]=k*0.05; nonfinal velocities are forward differences /0.05; "
                       "final velocity is nine zeros. First position equals all three flattened samples.")
        return prompt

    def build_system_context(self, include_obj=True):
        context = super().build_system_context(include_obj)
        if not include_obj:
            return context
        # The first prompt in a context also gets the robot: C3 plans with the
        # floating fingertips, but the articulated Trifinger executes the plan.
        robot = [
            ("Trifinger robot that executes the plan (URDF; base_link welded at "
             "the world origin; meshes are referenced by file)", "urdf/trifinger.urdf"),
            ("Fingertip pads welded to finger_tip_link_0/120/240 of the robot (SDF)",
             "urdf/fingertips.sdf"),
            ("C3's fingertip model: three translating spheres (SDF)", "urdf/fingertips_lcs.sdf"),
        ]
        return context + "\n\n" + "\n\n".join(
            f"[{title}: examples/trifinger_LLM/{path}]\n{(ROOT / path).read_text().strip()}"
            for title, path in robot)

    def parse_response(self, text, num_objects=None, prompt_type=None):
        result = super().parse_response(text, num_objects, prompt_type)
        if result is None:
            return None
        message = getattr(self, "latest_actual_msg", None)
        actual = self.parse_controller_state(message.state) if message is not None else None
        return validate_proposal(result, self.robot, actual)


class TrifingerC3Query(TrifingerMixin, base.LLMQueryController):
    pass


def configure_parser(parser):
    parser.add_argument("--task", choices=TASKS, default="yaw_180")
    selected, _ = parser.parse_known_args()
    root = task_root(selected.task)
    parser.set_defaults(demo_name="trifinger_LLM", demo_dir=str(root), prompt_type="anything",
                        num_end_effectors=3, workspace_buffer=0, min_sample_clearance=sample_clearance(selected.task),
                        prompt_base_file=str(root / "model_prompt_base.txt"),
                        prompt_update_file=str(root / "model_prompt_update.txt"),
                        c3plus_options_file=str(root / "parameters/sampling_c3plus_options.yaml"),
                        token_log_file=str(root / "test/results/llm_tokens.csv"))


if __name__ == "__main__":
    base.main(controller_cls=TrifingerC3Query, configure_parser=configure_parser)
