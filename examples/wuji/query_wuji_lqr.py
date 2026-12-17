#!/usr/bin/env python3
"""Query joint samples, cube subgoals and predicted joint/cube states for the
Wuji hybrid LQR controller (wuji_LLM_c3_controller --hybrid_lqr).

The C3 query (query_wuji.py) plus predicted states over the stage (see
systems/llm/query_LLM_lqr.py): 20 joint angles and the cube pose per knot.
Prompts: model_prompt_lqr_{base,update}.txt (in the --task folder).
"""
import numpy as np

from query_wuji import ROOT, WujiQueryController, configure_parser as configure_wuji_parser
import query_LLM_lqr as lqr


class WujiLQRQuery(lqr.LQRQueryMixin, WujiQueryController):
    actor_key = "joint_positions"
    reasoning_trace_filename = "test/results/query_LLM_lqr_reasoning_trace.txt"

    def __init__(self, args):
        super().__init__(args)
        self.configure_lqr(args)

    def actor_dim(self):
        return 20

    def actor_description(self):
        return ("the hand's 20 absolute joint angles in radians, in joint_names order "
                "(the same posture format as the joint sample)")

    def sample_vector(self, parsed):
        return np.asarray(parsed["joint_sample"], dtype=float)

    def sample_tolerance(self):
        return 1e-3

    def trajectory_specification(self):
        return self.lqr_format()

    def parse_response(self, text, num_objects=None, prompt_type=None, *, request_state=None):
        data, rest = self.split_lqr_response(text)
        parsed = WujiQueryController.parse_response(
            self, rest, num_objects, prompt_type, request_state=request_state)
        parsed = self.attach_reference(parsed, data)
        if parsed is None:
            return None
        times, positions = parsed["lqr_reference"]
        model = self.hand_model
        joints = positions[:, :20]
        if (joints < model.lower - .01).any() or (joints > model.upper + .01).any():
            raise ValueError("Every predicted joint angle must be within the joint limits")
        positions[:, :20] = np.clip(joints, model.lower, model.upper)
        parsed["lqr_reference"] = (times, positions)
        return parsed

    def publish_llm_messages(self, parsed_llm, sample_msg, subgoal_msg):
        # The joint sample and 53-state cube subgoal, as query_wuji, plus the
        # predicted states.
        sample, subgoal = self.joint_messages(parsed_llm, sample_msg.utime)
        self.previous_sample = parsed_llm["joint_sample"]
        self.record_execution(parsed_llm)
        self.publish_reference(parsed_llm, sample, subgoal)


def configure_parser(parser):
    lqr.configure_parser(parser)
    configure_wuji_parser(parser)
    parser.set_defaults(prompt_base_file=str(ROOT / "model_prompt_lqr_base.txt"),
                        prompt_update_file=str(ROOT / "model_prompt_lqr_update.txt"),
                        reference_json_file=str(ROOT / "test/results/predicted_states.json"))


if __name__ == "__main__":
    lqr.base.main(controller_cls=WujiLQRQuery, configure_parser=configure_parser)
