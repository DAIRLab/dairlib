#!/usr/bin/env python3
"""Validate PD trajectory parsing, serialization, retries, and broadcasting."""

import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import query_LLM as base
import query_LLM_pd as pd


def states():
    return {"end_effector_states": [
        {"time": 0, "position": [0.4, 0.1, 0.05], "velocity": [0.02, 0, 0]},
        {"time": 1, "position": [0.5, 0.2, 0.06], "velocity": [0.04, 0.01, 0]},
    ]}


def response(data=None):
    result = states() if data is None else copy.deepcopy(data)
    result.update({"sample location": [0.4, 0.1, 0.05],
                   "object 0 goal orientation": [1, 0, 0, 0],
                   "object 0 goal position": [0.6, 0.1, 0.05]})
    return json.dumps(result)


class QueryLLMPDTest(unittest.TestCase):
    def controller(self):
        controller = pd.LLMPDQueryController.__new__(pd.LLMPDQueryController)
        controller.z_height = 0.05
        return controller

    def test_extract_json_from_text_and_ignore_reasoning(self):
        text = '<think>{"end_effector_states": []}</think>sample location: [0.4,0.1]\n```json\n' + json.dumps(states()) + '\n```'
        self.assertEqual(pd.extract_trajectory_json(text), states())

    def test_invalid_dimensions_times_and_values(self):
        cases = []
        for field, value in [("position", [1, 2]), ("velocity", [1, 2, 3, 4]),
                             ("velocity", [True, 0, 0]), ("position", [None, 0, 0]),
                             ("position", [float("nan"), 0, 0]),
                             ("velocity", [float("inf"), 0, 0]),
                             ("time", 0), ("time", -1)]:
            data = states()
            data["end_effector_states"][1][field] = value
            cases.append(data)
        cases.append({"end_effector_states": states()["end_effector_states"][:1]})
        for data in cases:
            with self.subTest(data=data), self.assertRaises(ValueError):
                pd.validate_end_effector_states(data)

    def test_column_arrays_and_combined_sample_subgoal_json(self):
        data = {"times": [0, 1],
                "end_effector_position": [[0.4, 0.1, 0.05], [0.5, 0.2, 0.06]],
                "end_effector_velocity": [[0.02, 0, 0], [0.04, 0.01, 0]]}
        parsed = self.controller().parse_response(response(data), num_objects=1)
        self.assertEqual(parsed["objects_pos"], [[0.6, 0.1, 0.05]])
        self.assertEqual(parsed["end_effector_trajectory"], states())

    def test_sample_must_match_trajectory_start(self):
        data = states()
        data["end_effector_states"][0]["position"][0] += 0.1
        with self.assertRaisesRegex(ValueError, "match the sample"):
            self.controller().parse_response(response(data), num_objects=1)

    def test_message_round_trip_and_foh(self):
        from pydrake.trajectories import PiecewisePolynomial
        message = pd.create_trajectory_message(states())
        decoded = base.dairlib.lcmt_saved_traj.decode(message.encode())
        self.assertEqual(decoded.trajectory_names,
                         ["end_effector_position", "end_effector_velocity"])
        for block in decoded.trajectories:
            self.assertEqual(block.num_datatypes, 3)
            self.assertEqual(block.num_points, 2)
        position, velocity = [PiecewisePolynomial.FirstOrderHold(
            block.time_vec, np.array(block.datapoints)
        ) for block in decoded.trajectories]
        np.testing.assert_allclose(position.value(0.5).ravel(), [0.45, 0.15, 0.055])
        np.testing.assert_allclose(velocity.value(0.5).ravel(), [0.03, 0.005, 0])
        self.assertNotEqual(message.metadata.datetime,
                            pd.create_trajectory_message(states()).metadata.datetime)

    def test_broadcast_order_and_stable_plan_id(self):
        with mock.patch.object(base.lcm, "LCM") as lcm_factory:
            broadcaster = pd.PDLCMBroadcaster(None, "sample", "subgoal",
                                              trajectory_channel="LLM_ee_trajectory")
        broadcaster.sample_msg = base.create_sample_message([0.4, 0.1, 0.05])
        broadcaster.subgoal_msg = base.create_subgoal_message(
            objects_pos=[[0.6, 0.1, 0.05]], objects_quat=[[1, 0, 0, 0]])
        broadcaster.trajectory_msg = pd.create_trajectory_message(states())
        encoded = broadcaster.trajectory_msg.encode()
        broadcaster.lc.publish.side_effect = lambda channel, data: (
            broadcaster._stop_event.set() if channel == "LLM_ee_trajectory" else None)
        for _ in range(2):
            broadcaster._stop_event.clear()
            broadcaster._run()
        calls = broadcaster.lc.publish.call_args_list
        self.assertEqual([call.args[0] for call in calls],
                         ["sample", "subgoal", "LLM_ee_trajectory"] * 2)
        self.assertEqual(calls[2].args[1], encoded)
        self.assertEqual(calls[5].args[1], encoded)

    def test_json_artifact_and_broadcast(self):
        controller = self.controller()
        controller.broadcaster = mock.Mock()
        with tempfile.TemporaryDirectory() as directory:
            controller.trajectory_json_file = Path(directory) / "states.json"
            with redirect_stdout(io.StringIO()):
                controller.publish_llm_messages({"end_effector_trajectory": states()}, "sample", "subgoal")
            self.assertEqual(json.loads(controller.trajectory_json_file.read_text()), states())
        args = controller.broadcaster.start_broadcasting.call_args.args
        self.assertEqual(args[:2], ("sample", "subgoal"))
        self.assertEqual(args[2].num_trajectories, 2)

    def test_provider_reprompts_for_invalid_trajectory_with_context(self):
        bad = states()
        bad["end_effector_states"][1]["velocity"] = [1, 2]
        fake_responses = [
            {"id": "bad_response", "output_text": response(bad)},
            {"id": "good_response", "output_text": response()},
        ]
        history = [{"role": "system", "content": "Retain geometry"},
                   {"role": "assistant", "content": "Earlier plan"}]
        with mock.patch.object(base, "read_json_http_response", side_effect=fake_responses) as read, redirect_stdout(io.StringIO()):
            result = base.query_openai_with_reprompt(
                "test", "test-model", "geometry", "task", conversation_history=history,
                last_response_id="previous_response", num_objects=1, max_reprompts=1,
                response_parser=self.controller().parse_response,
                response_format=pd.TRAJECTORY_FORMAT,
            )
        self.assertEqual(read.call_count, 2)
        self.assertEqual(result["response_id"], "good_response")
        self.assertEqual(result["updated_history"][:2], history)
        feedback = [item["content"] for item in result["updated_history"] if item["role"] == "user"][-1]
        self.assertIn("exactly 3 position and 3 velocity", feedback)
        self.assertIn("end_effector_states", feedback)


if __name__ == "__main__":
    unittest.main()
