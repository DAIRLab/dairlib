#!/usr/bin/env python3
"""Three-finger adapter for the shared systems/llm provider/retry/context/LCM pipeline."""
import copy
import importlib.util
from pathlib import Path
import sys
import json

from model import ROOT, TASKS, RobotModel, parameters, sample_clearance, task_root, validate_proposal
from prompt_geometry import compact_object_contexts, compact_robot_urdf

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
        self.airborne_goals = getattr(args, "airborne_goals", False)
        if self.airborne_goals and self.task != "jack":
            raise ValueError("--airborne-goals is supported for the jack task only")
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

    def default_max_repositions(self):
        return 15 if self.task == "jack" else 20

    def default_stop_tolerance(self):
        # Tight tolerance: block_ramp's 2 cm scaled by the jack's 2/3 size
        # relative to sampling_c3's Franka jack; 0.1 rad unchanged.
        if self.task == "jack":
            return {"position": 0.02 * 2.0 / 3.0, "orientation": 0.1}
        return None

    def load_sample_clearance(self, prompt_text=None):
        # Match validate_proposal's per-task geometry threshold. Generic prompt
        # number extraction can mistake goal tolerances or finger separation
        # for sample-to-object clearance in free-form planning instructions.
        return sample_clearance(self.task)

    def trajectory_specification(self):
        if not hasattr(self, "trajectory_json_file"):
            return ("C3 mode: return only the three sample/subgoal lines; no trajectory JSON. "
                    "C3 generates and replans the fingertip trajectory toward the subgoal. "
                    "This runtime contract overrides template descriptions of fixed PD/spline playback.")
        duration = self.trajectory_duration
        if self.spline:
            count, dt = int(round(duration / .25)), .25
            return (f"Return one JSON code block with knot_dt=0.25 and exactly {count} spline knots "
                    "{t,position}; each position is nine flat XYZ values in fingertip order, no velocities. "
                    f"t[k]=k*0.25; the last knot at {(count-1)*dt:g} s is held until {duration:g} s. "
                    "The first position equals the three flattened samples. Endpoint tangents are zero; "
                    "interior tangents are (position[k+1]-position[k-1])/0.5. "
                    "The OSC tracks this cubic interpolation, including between-knot extrema.")
        count, dt = int(round(duration / .05)), .05
        return (f"Return one JSON code block with dt=0.05 and exactly {count} trajectory records "
                "{t,position,velocity}; positions and velocities are nine flat XYZ values in fingertip order. "
                f"t[k]=k*0.05; the last state at {(count-1)*dt:g} s is held until {duration:g} s. "
                "The first position equals the three flattened samples; nonfinal velocities are "
                "(position[k+1]-position[k])/0.05 and the final velocity is nine zeros. "
                "The OSC uses piecewise linear playback, not a cubic spline.")

    def publish_llm_messages(self, parsed_llm, sample_msg, subgoal_msg):
        super().publish_llm_messages(parsed_llm, sample_msg, subgoal_msg)
        self.previous_sample = list(sample_msg.state)
        record = {
            "observed_before_request": copy.deepcopy(getattr(self, "_prompt_actual_state", {})),
            "published_samples_xyz": copy.deepcopy(parsed_llm["samples_xyz"]),
            "predicted_object_positions": copy.deepcopy(parsed_llm["objects_pos"]),
            "predicted_object_quaternions_wxyz": copy.deepcopy(parsed_llm["objects_quat"]),
            "status": "published proposal; execution and success are not confirmed",
        }
        trajectory = parsed_llm.get("end_effector_trajectory")
        if trajectory:
            records = trajectory.get("knots", trajectory.get(
                "trajectory", trajectory.get("end_effector_states", [])))
            record["trajectory_summary"] = {
                "mode": "spline" if self.spline else "dense PD",
                "duration_s": self.trajectory_duration,
                "first": records[0], "last": records[-1],
            }
        self._execution_history = (getattr(self, "_execution_history", []) + [record])[-3:]

    def build_prompt(self, template_or_actual, actual_or_final=None, final_parsed=None):
        # The shared PD method injects Franka-specific environment constants;
        # fill this example's environment explicitly from its SDF/URDF instead.
        if isinstance(template_or_actual, str):
            template_or_actual = base.prepare_anything_prompt(template_or_actual, self.num_objects)
        prompt = base.LLMQueryController.build_prompt(
            self, template_or_actual, actual_or_final, final_parsed)
        actual = actual_or_final if isinstance(template_or_actual, str) else template_or_actual
        actual = actual or {}
        # LCM keeps receiving while the LLM answers. Freeze the same measured
        # (possibly noisy) pose and fingertips embedded in this request, so
        # response/retry clearance checks cannot switch to a newer measurement.
        self._prompt_actual_state = copy.deepcopy(actual)
        limits = [{"finger": name, "initial": p.tolist(), "lower": lo.tolist(), "upper": hi.tolist()}
                  for name, p, lo, hi in zip(("fingertip_1", "fingertip_2", "fingertip_3"),
                      self.robot.initial, self.robot.sample_lower, self.robot.sample_upper)]
        execution_limits = [{"finger": name, "lower": lo.tolist(), "upper": hi.tolist()}
                            for name, lo, hi in zip(("fingertip_1", "fingertip_2", "fingertip_3"),
                                self.robot.lower, self.robot.upper)]
        intervals = "\n".join(
            f"{sample['finger']} sample XYZ: {json.dumps(list(zip(sample['lower'], sample['upper'])))}; "
            f"execution XYZ: {json.dumps(list(zip(execution['lower'], execution['upper'])))}"
            for sample, execution in zip(limits, execution_limits))
        specification = self.trajectory_specification()
        history = getattr(self, "_execution_history", [])
        replacements = {
            "{trajectory specification}": specification,
            "{execution history}": json.dumps(history) if history else "No previous published proposals in this query process.",
            "{trifinger workspaces}": json.dumps(limits),
            "{trifinger workspace intervals}": intervals,
            "sample location: [x, y]": "sample locations: [[x1,y1,z1],[x2,y2,z2],[x3,y3,z3]]",
            "{position and velocity}": json.dumps(actual),
            "{state}": json.dumps(actual),
            "{sample or none}": json.dumps(getattr(self, "previous_sample", None)),
            "{reset to selected sample / start from current state}": "three-leg reset of all fingers (out from the object, along the offset current-to-sample segment, back in to the samples) before playback",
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
        prompt += ("\nExecution workspace limits (world XYZ meters, fingertip centers): " + json.dumps(execution_limits) +
                   "\nThe Z ceiling is 4 cm above the top of the resting jack. "
                   "Reposition waypoints and swept reposition paths bypass these boxes; "
                   "check their articulated reachability and collision clearance separately.")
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
        if self.stable_poses is not None and "goal_pose_indices" in self.stable_poses:
            allowed = [{"orientation_wxyz": self.stable_poses["orientations"][i],
                        "origin_height": self.stable_poses["heights"][i]}
                       for i in self.stable_poses["goal_pose_indices"]]
            prompt += ("\nFinal-goal sampling is restricted to these support poses with arbitrary "
                       "world yaw: " + json.dumps(allowed) +
                       ". Other stable poses may be intermediate stages; retain the live final target.")
        prompt += ("\nMeasured controller state for this request (possibly noisy; use these "
                   "fingertip centers and object poses for reset/clearance checks): " + json.dumps(actual))
        prompt += "\nRuntime trajectory/output contract: " + specification
        if self.airborne_goals:
            prompt += (
                "\nAirborne jack task: use the live final object pose above, whose model-origin "
                "world z is 0.08 m. This overrides any template requirement that intermediate "
                "or final goals rest on the ground. Intermediate jack poses may be airborne "
                "or ground-supported but must not penetrate the ground. Plan lifting and "
                "sustained finger support as needed; account for loss of support during reset "
                "and handoff. Do not replace the live goal orientation with a resting stance.")
        return prompt

    def build_system_context(self, include_obj=True):
        if not include_obj:
            return super().build_system_context(include_obj)
        context = base.format_object_files_context_str(
            compact_object_contexts(self.object_contexts), include_obj=True,
            env_contexts=getattr(self, "env_contexts", None))
        context += ("\nOBJ text is geometry-only: duplicate/unused vertices, normals, UVs, "
                    "colors and materials are omitted; face topology is preserved. "
                    "Coordinates use nine significant digits. URDF mesh references "
                    "retain their original scale and collision transforms.")
        # The first prompt in a context also gets the robot: C3 plans with the
        # floating fingertips, but the articulated Trifinger executes the plan.
        robot = [
            ("Trifinger robot that executes the plan (compact collision URDF; visuals "
             "omitted; base_link welded at the world origin; meshes referenced by file)",
             "urdf/trifinger.urdf"),
            ("Fingertip pads welded to finger_tip_link_0/120/240 of the robot (SDF)",
             "urdf/fingertips.sdf"),
            ("C3's fingertip model: three translating spheres (SDF)", "urdf/fingertips_lcs.sdf"),
        ]
        sections = []
        for title, path in robot:
            text = (ROOT / path).read_text().strip()
            if path.endswith(".urdf"):
                text = compact_robot_urdf(text)
            sections.append(f"[{title}: examples/trifinger_LLM/{path}]\n{text}")
        return context + "\n\n" + "\n\n".join(sections)

    def request_object_poses(self, actual_parsed):
        # The prompt carries the full-precision state as JSON; check samples
        # against exactly that, not the 4-decimal placeholders.
        return copy.deepcopy((actual_parsed or {}).get("objects", []))

    def response_parser_for_request(self, actual_state):
        # Bind the observation to this callback, independent of later messages
        # or even another prompt being built while a response is pending.
        snapshot = copy.deepcopy(actual_state)

        def parse(text, num_objects=None, prompt_type=None):
            return self.parse_response(text, num_objects, prompt_type,
                                       request_state=snapshot)
        return parse

    def parse_response(self, text, num_objects=None, prompt_type=None, *, request_state=None):
        result = super().parse_response(text, num_objects, prompt_type)
        if result is None:
            return None
        actual = (request_state if request_state is not None
                  else getattr(self, "_prompt_actual_state", None))
        return validate_proposal(result, self.robot, actual, allow_airborne=self.airborne_goals)


class TrifingerC3Query(TrifingerMixin, base.LLMQueryController):
    pass


def configure_parser(parser):
    parser.add_argument("--task", choices=TASKS, default="yaw_180")
    parser.add_argument("--airborne-goals", action="store_true",
                        help="Jack lifting example: allow airborne subgoals, using the live final target")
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
