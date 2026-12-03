#!/usr/bin/env python3
"""Query and validate synchronized nine-coordinate Trifinger PD references."""
import importlib.util
from pathlib import Path
import sys
import numpy as np
from query_LLM import TrifingerMixin, configure_parser as configure_c3, base, SHARED
from model import ROOT

spec = importlib.util.spec_from_file_location("shared_query_LLM_pd", SHARED / "query_LLM_pd.py")
pd = importlib.util.module_from_spec(spec)
local_adapter = sys.modules["query_LLM"]
sys.modules["query_LLM"] = base
spec.loader.exec_module(pd)
sys.modules["query_LLM"] = local_adapter


class TrifingerPDQuery(TrifingerMixin, pd.LLMPDQueryController):
    reasoning_trace_filename = "test/results/query_LLM_pd_reasoning_trace.txt"

    def parse_response(self, text, num_objects=None, prompt_type=None, *, request_state=None):
        result = super().parse_response(text, num_objects, prompt_type,
                                        request_state=request_state)
        if result is None:
            return None
        _, positions, velocities, _ = pd.validate_end_effector_states(
            result["end_effector_trajectory"], num_end_effectors=3)
        self.robot.check_workspace(positions)
        if np.max(np.abs(velocities)) > .12+1e-8:
            raise ValueError("Every fingertip velocity component must be within +/-0.12 m/s")
        if not np.allclose(positions[0], np.asarray(result["samples_xyz"]).reshape(9), atol=1e-5, rtol=0):
            raise ValueError("The first nine-coordinate knot must equal the three samples")
        seed = None
        for p in positions:
            seed = self.robot.solve_ik(p, seed)
            points = p.reshape(3, 3)
            if any(np.linalg.norm(points[a]-points[b]) < .02 for a in range(3) for b in range(a)):
                raise ValueError("A trajectory knot collides fingertips")
        return result


def configure_parser(parser):
    pd.configure_parser(parser)
    configure_c3(parser)
    root = Path(parser.get_default("demo_dir"))
    parser.set_defaults(prompt_base_file=str(root / "model_prompt_pd_base.txt"),
                        prompt_update_file=str(root / "model_prompt_pd_update.txt"),
                        trajectory_json_file=str(root / "test/results/first_stage_trajectory.json"),
                        max_tokens=10000)


if __name__ == "__main__":
    base.main(controller_cls=TrifingerPDQuery, configure_parser=configure_parser)
