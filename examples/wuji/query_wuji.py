#!/usr/bin/env python3
"""Wuji LLM samples/subgoals using the shared query_LLM retry/LCM pipeline."""
from pathlib import Path
import json
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sampling_c3"))
import query_LLM as base
from model import ROOT, CUBE_SIZE, TIP_RADIUS, HandModel


def validate_stable_subgoal(parsed, config):
    if len(parsed["objects_pos"]) != 1 or len(parsed["objects_quat"]) != 1:
        raise ValueError("Wuji requires exactly one cube subgoal")
    q = np.asarray(parsed["objects_quat"][0], dtype=float)
    xyz = np.asarray(parsed["objects_pos"][0], dtype=float)
    if q.shape != (4,) or xyz.shape != (3,) or not np.isfinite(np.r_[q, xyz]).all():
        raise ValueError("Cube subgoal must contain a finite WXYZ quaternion and XYZ center")
    if abs(np.linalg.norm(q)-1) > .02:
        raise ValueError("Cube subgoal quaternion must be normalized")
    q = q / np.linalg.norm(q)
    if np.linalg.norm(q[1:3]) > .01:
        raise ValueError("A stable yaw stage must have zero cube roll and pitch")
    support = np.asarray(config["palm_support_polygon"])
    edges = np.roll(support, -1, axis=0)-support
    offsets = xyz[:2]-support
    margins = (edges[:, 0]*offsets[:, 1]-edges[:, 1]*offsets[:, 0])/np.linalg.norm(edges, axis=1)
    if np.min(margins) < .005:
        raise ValueError("Cube center must lie inside the URDF palm support polygon with 5 mm margin")
    if abs(xyz[2]-(config["palm_top"]+CUBE_SIZE/2)) > .001:
        raise ValueError("Cube subgoal must rest on a full face on the palm when all fingers release")
    parsed["objects_quat"][0] = q.tolist()


class WujiQueryController(base.LLMQueryController):
    def __init__(self, args):
        self.hand_model = HandModel(args.hand, with_cube=True)
        super().__init__(args)
        self.fallback_goals = {"positions": [self.hand_model.config["cube_position"]],
                               "orientations": [[0, 0, 0, 1]]}
        if self.num_end_effectors != 5:
            raise ValueError("Wuji requires all five fingertips")

    def build_prompt(self, *args, **kwargs):
        prompt = super().build_prompt(*args, **kwargs)
        config = self.hand_model.config
        details = {
            "hand": self.hand_model.hand,
            "fingertip_order": config["fingertip_order"],
            "palm_center": config["palm_center"], "palm_size": config["palm_size"],
            "palm_top": config["palm_top"], "fingertip_radius": TIP_RADIUS,
            "palm_support_polygon": config["palm_support_polygon"],
            "mount_rpy": config["mount_rpy"],
            "joint_lower": config["joint_lower"], "joint_upper": config["joint_upper"],
            "workspace_lower": config["workspace_lower"], "workspace_upper": config["workspace_upper"],
            "workspace_note": config["workspace_note"],
            "flat_positions": config["flat_positions"],
            "joint_order": "four joints per finger: flexion, abduction, PIP/MCP, DIP/IP",
            "feasibility": "Every candidate is checked with bounded IK and a simultaneous full-link approach path.",
        }
        return prompt.replace("{wuji geometry and workspaces}", json.dumps(details, indent=2))

    def parse_response(self, text, num_objects=None, prompt_type=None):
        parsed = super().parse_response(text, num_objects, prompt_type)
        if parsed is None:
            return None
        validate_stable_subgoal(parsed, self.hand_model.config)
        sample = np.asarray(parsed["samples_xyz"])
        lower = np.array(self.hand_model.config["workspace_lower"])
        upper = np.array(self.hand_model.config["workspace_upper"])
        if np.any(sample < lower) or np.any(sample > upper):
            raise ValueError("A sample violates its fingertip's joint-limit workspace")
        actual_msg = getattr(self, "latest_actual_msg", None)
        if actual_msg is not None:
            actual = base.parse_state_vector(actual_msg.state, num_end_effectors=5)
            cube = actual["objects"][0]
            self.hand_model.set_cube([*cube["quaternion_wxyz"], *cube["position_xyz"]])
        self.hand_model.reposition_path(sample)
        return parsed


def configure_parser(parser):
    parser.add_argument("--hand", choices=("left", "right"), default="right")
    parser.set_defaults(demo_name="wuji", demo_dir=str(ROOT), num_end_effectors=5,
                        prompt_type="wuji", prompt_base_file=str(ROOT/"model_prompt_base.txt"),
                        prompt_update_file=str(ROOT/"model_prompt_update.txt"),
                        workspace_buffer=.001, min_sample_clearance=.0085)


if __name__ == "__main__":
    base.main(controller_cls=WujiQueryController, configure_parser=configure_parser)
