#!/usr/bin/env python3
"""Query predicted fingertip/jack states for the Trifinger hybrid LQR controller.

The C3 query (query_LLM.py) plus predicted states over the stage (see
systems/llm/query_LLM_lqr.py); run trifinger_LLM_c3_controller --hybrid_lqr.
"""
import importlib.util
import sys

import numpy as np

from query_LLM import TrifingerMixin, configure_parser as configure_c3, base, SHARED

# The shared module imports query_LLM as its base: give it the shared client,
# not this directory's adapter of the same name.
spec = importlib.util.spec_from_file_location("shared_query_LLM_lqr", SHARED / "query_LLM_lqr.py")
lqr = importlib.util.module_from_spec(spec)
local_adapter = sys.modules["query_LLM"]
sys.modules["query_LLM"] = base
spec.loader.exec_module(lqr)
sys.modules["query_LLM"] = local_adapter


class TrifingerLQRQuery(TrifingerMixin, lqr.LQRQueryMixin, base.LLMQueryController):
    reasoning_trace_filename = "test/results/query_LLM_lqr_reasoning_trace.txt"

    def __init__(self, args):
        super().__init__(args)
        self.configure_lqr(args)

    def actor_description(self):
        return ("a list of the 3 fingertip-center positions [[x1, y1, z1], [x2, y2, z2], "
                "[x3, y3, z3]] in fingertip_1, fingertip_2, fingertip_3 order (world, meters)")

    def trajectory_specification(self):
        return self.lqr_format()

    def parse_response(self, text, num_objects=None, prompt_type=None, *, request_state=None):
        data, rest = self.split_lqr_response(text)
        result = super().parse_response(rest, num_objects, prompt_type, request_state=request_state)
        result = self.attach_reference(result, data)
        if result is None:
            return None
        _, positions = result["lqr_reference"]
        tips = positions[:, :9]
        self.robot.check_workspace(tips)
        seed = None
        for p in tips:
            seed = self.robot.solve_ik(p, seed)
            points = p.reshape(3, 3)
            if any(np.linalg.norm(points[a] - points[b]) < .02 for a in range(3) for b in range(a)):
                raise ValueError("A predicted state collides fingertips")
        return result


def configure_parser(parser):
    lqr.configure_parser(parser)
    configure_c3(parser)
    from pathlib import Path
    root = Path(parser.get_default("demo_dir"))
    parser.set_defaults(prompt_base_file=str(root / "model_prompt_lqr_base.txt"),
                        prompt_update_file=str(root / "model_prompt_lqr_update.txt"),
                        reference_json_file=str(root / "test/results/predicted_states.json"))


if __name__ == "__main__":
    base.main(controller_cls=TrifingerLQRQuery, configure_parser=configure_parser)
