#!/usr/bin/env python3
"""Validate PD trajectory parsing, serialization, retries, and broadcasting."""

import copy
import io
import json
import re
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from contextlib import redirect_stdout
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "systems" / "llm"))
import query_LLM as base
from systems.llm.llm_query import controller as query_controller
from systems.llm.llm_query import geometry as query_geometry
from systems.llm.llm_query import providers as query_providers
import query_LLM_pd as pd


def states():
    return {"end_effector_states": [
        {"time": 0.05 * i,
         "position": [0.4, 0.1, 0.05] if i == 0 else [0.5, 0.2, 0.06],
         "velocity": [0.02, 0, 0] if i == 0 else ([0.04, 0.01, 0] if i == 1 else [0, 0, 0])}
        for i in range(100)
    ]}


def response(data=None):
    result = states() if data is None else copy.deepcopy(data)
    result.update({"sample location": [0.4, 0.1, 0.05],
                   "object 0 goal orientation": [1, 0, 0, 0],
                   "object 0 goal position": [0.6, 0.1, 0.05]})
    return json.dumps(result)


def stage():
    return {"dt": 0.05, "trajectory": [
        {"t": 0.05 * i, "position": [0.4 + 0.005 * min(i, 1), 0.1, 0.05],
         "velocity": [0.1, 0, 0] if i == 0 else [0, 0, 0]}
        for i in range(100)
    ]}


def stage_response(data=None):
    return "```json\n" + json.dumps(stage() if data is None else data) + "\n```\n" + "\n".join([
        "sample location: [0.4, 0.1]",
        "object 0 goal orientation: [1, 0, 0, 0]",
        "object 0 goal position: [0.6, 0.1, 0.05]",
        "object 1 goal orientation: [1, 0, 0, 0]",
        "object 1 goal position: [0.5, -0.1, 0.05]",
    ])


class QueryLLMPDTest(unittest.TestCase):
    def controller(self):
        controller = pd.LLMPDQueryController.__new__(pd.LLMPDQueryController)
        controller.z_height = 0.05
        return controller

    def test_collision_meshes_in_first_prompt_and_missing_file(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            sdf = '<sdf version="1.7"><model name="object"><link name="body">' + (
                '<collision name="piece"><pose>1 2 3 0 0 0</pose><geometry><mesh>'
                '<uri>object_convex_0.obj</uri><scale>2 2 2</scale>'
                '</mesh></geometry></collision>'
            ) * 2 + '</link></model></sdf>'
            (root / "object.sdf").write_text(sdf)
            (root / "object.obj").write_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")
            collision = root / "object_convex_0.obj"
            collision.write_text("v 2 0 0\nv 0 2 0\nv 0 0 2\nf 1 2 3\n")
            params = root / "sim_params.yaml"
            params.write_text("object_models: [object.sdf]\n")
            with mock.patch.object(query_geometry, "DAIRLIB_DIR", directory):
                legacy = base.load_object_files_context(str(params))
                self.assertNotIn("collision_meshes", legacy[0])
                contexts = base.load_object_files_context(str(params), include_collision_meshes=True)
                self.assertEqual(len(contexts[0]["collision_meshes"]), 1)
                first = base.format_object_files_context_str(contexts, include_obj=True)
                self.assertIn(sdf, first)
                self.assertIn((root / "object.obj").read_text().strip(), first)
                self.assertIn(collision.read_text().strip(), first)
                update = base.format_object_files_context_str(contexts, include_obj=False)
                self.assertNotIn("OBJ Geometry", update)
                self.assertIn(sdf, update)
                collision.unlink()
                with self.assertRaisesRegex(FileNotFoundError, "missing collision mesh"):
                    base.load_object_files_context(str(params), include_collision_meshes=True)

    def test_shipped_collision_meshes_are_all_in_context(self):
        script_dir = pd.SAMPLING_C3_DIR
        for demo in ("anything", "3d_printer"):
            contexts = base.load_object_files_context(
                str(script_dir / demo / "parameters/sim_params.yaml"),
                include_collision_meshes=pd.LLMPDQueryController.include_collision_meshes,
            )
            first = base.format_object_files_context_str(contexts)
            for context in contexts:
                root = base.ET.fromstring(base.clean_xml_namespaces(context["sdf_content"]))
                for node in root.findall(".//collision/geometry/mesh/uri"):
                    mesh = Path(base.DAIRLIB_DIR) / Path(context["sdf_path"]).parent / node.text.strip()
                    with self.subTest(demo=demo, mesh=mesh.name):
                        self.assertIn(mesh.read_text().strip(), first)

    def test_pd_retains_geometry_and_resets_to_base_at_context_limit(self):
        controller = self.controller()
        controller._lock = threading.Lock()
        controller.broadcaster = mock.Mock()
        controller.lc = mock.Mock()
        controller.sample_channel = "LLM_SAMPLE"
        controller.latest_actual_msg = base.create_subgoal_message(
            objects_pos=[[0.5, 0, 0.05], [0.6, 0, 0.05]],
            objects_quat=[[1, 0, 0, 0]] * 2,
        )
        controller.latest_final_target_msg = None
        controller.args = SimpleNamespace(max_tokens=16384, max_reprompts=1)
        controller.provider = "openai"
        controller.api_key = "test"
        controller.model = "test-model"
        controller.service_tier = "default"
        controller.api_base = "https://example.invalid"
        controller.reasoning_effort = "low"
        controller.prompt_type = "anything"
        controller.num_objects = 2
        controller.min_sample_clearance = 0.03
        controller.object_meshes = {}
        controller.object_contexts = [{
            "object_index": 0, "object_name": "test", "sdf_path": "test.sdf",
            "sdf_content": "<sdf/>", "obj_path": "test.obj", "obj_content": "primary OBJ",
            "collision_meshes": [{"path": "test_convex.obj", "content": "collision OBJ"}],
        }]
        controller.prompt_base_template = "PD base prompt"
        controller.prompt_update_template = "PD update prompt"
        controller.conversation_history = []
        controller.last_response_id = None
        controller.context_token_count = 0
        controller.active_context_tokens = 0
        controller.context_start_session_tokens = 0
        controller.context_limit_tokens = 260000
        controller.event_count = 0
        controller.token_logger = SimpleNamespace(
            session_total_tokens=0, session_cost_usd=0, session_cached_tokens=0,
            session_prompt_tokens=0, session_completion_tokens=0, query_count=0,
        )
        controller.build_prompt = mock.Mock(side_effect=lambda template, *_: template)
        controller.load_c3_limits = mock.Mock(return_value=(None, None))
        controller.load_sample_clearance = mock.Mock(return_value=0.03)
        controller.load_sampling_z_height = mock.Mock(return_value=0.05)
        controller.publish_llm_messages = mock.Mock()

        def query(**kwargs):
            history = list(kwargs["conversation_history"]) or [
                {"role": "system", "content": kwargs["system_context"]}]
            history.append({"role": "user", "content": kwargs["user_prompt"]})
            controller.token_logger.session_total_tokens += 1000
            controller.token_logger.query_count += 1
            return dict(self.controller().parse_response(stage_response()),
                        updated_history=history,
                        response_id=f"response_{controller.event_count}",
                        token_usage={"prompt_tokens": 1000})

        with mock.patch.object(query_controller, "query_openai_with_reprompt", side_effect=query) as provider, \
                mock.patch.object(base.time, "sleep"), redirect_stdout(io.StringIO()):
            controller.handle_repositioning_event()
            controller.handle_repositioning_event()
            controller.token_logger.session_total_tokens = 260000
            controller.handle_repositioning_event()
        first, update, reset = [call.kwargs for call in provider.call_args_list]
        self.assertEqual([call["user_prompt"] for call in (first, update, reset)],
                         ["PD base prompt", "PD update prompt", "PD base prompt"])
        for call in (first, reset):
            self.assertTrue(call["include_obj"])
            self.assertIn("primary OBJ", call["system_context"])
            self.assertIn("collision OBJ", call["system_context"])
            self.assertEqual(call["conversation_history"], [])
            self.assertIsNone(call["last_response_id"])
        self.assertFalse(update["include_obj"])
        self.assertEqual(update["last_response_id"], "response_1")
        self.assertIn("collision OBJ", update["conversation_history"][0]["content"])
        self.assertNotIn("OBJ Geometry", update["system_context"])

    def test_anthropic_never_resets_context_at_token_limit(self):
        # Anthropic's per-token cost does not grow as the window fills, so the
        # token-based reset is disabled: history keeps growing past the limit.
        controller = self.controller()
        controller._lock = threading.Lock()
        controller.broadcaster = mock.Mock()
        controller.lc = mock.Mock()
        controller.sample_channel = "LLM_SAMPLE"
        controller.latest_actual_msg = base.create_subgoal_message(
            objects_pos=[[0.5, 0, 0.05], [0.6, 0, 0.05]],
            objects_quat=[[1, 0, 0, 0]] * 2,
        )
        controller.latest_final_target_msg = None
        controller.args = SimpleNamespace(max_tokens=16384, max_reprompts=1)
        controller.provider = "anthropic"
        controller.anthropic_client = mock.Mock()
        controller.model = "test-model"
        controller.service_tier = "standard"
        controller.reasoning_effort = "low"
        controller.prompt_type = "anything"
        controller.num_objects = 2
        controller.min_sample_clearance = 0.03
        controller.object_meshes = {}
        controller.object_contexts = [{
            "object_index": 0, "object_name": "test", "sdf_path": "test.sdf",
            "sdf_content": "<sdf/>", "obj_path": "test.obj", "obj_content": "primary OBJ",
        }]
        controller.prompt_base_template = "PD base prompt"
        controller.prompt_update_template = "PD update prompt"
        controller.conversation_history = []
        controller.last_response_id = None
        controller.context_token_count = 0
        controller.active_context_tokens = 0
        controller.context_start_session_tokens = 0
        controller.context_limit_tokens = 260000
        controller.event_count = 0
        controller.token_logger = SimpleNamespace(
            session_total_tokens=0, session_cost_usd=0, session_cached_tokens=0,
            session_prompt_tokens=0, session_completion_tokens=0, query_count=0,
        )
        controller.build_prompt = mock.Mock(side_effect=lambda template, *_: template)
        controller.load_c3_limits = mock.Mock(return_value=(None, None))
        controller.load_sample_clearance = mock.Mock(return_value=0.03)
        controller.load_sampling_z_height = mock.Mock(return_value=0.05)
        controller.publish_llm_messages = mock.Mock()

        def query(**kwargs):
            history = list(kwargs["conversation_history"]) or [
                {"role": "system", "content": kwargs["system_context"]}]
            history.append({"role": "user", "content": kwargs["user_prompt"]})
            # Far past the limit, both cumulatively and per prompt.
            controller.token_logger.session_total_tokens += 10 * 260000
            controller.token_logger.query_count += 1
            return dict(self.controller().parse_response(stage_response()),
                        updated_history=history, response_id=None,
                        token_usage={"prompt_tokens": 10 * 260000})

        with mock.patch.object(query_controller, "query_anthropic_with_reprompt", side_effect=query) as provider, \
                mock.patch.object(base.time, "sleep"), redirect_stdout(io.StringIO()):
            for _ in range(3):
                controller.handle_repositioning_event()
        calls = [call.kwargs for call in provider.call_args_list]
        self.assertEqual([c["user_prompt"] for c in calls],
                         ["PD base prompt", "PD update prompt", "PD update prompt"])
        self.assertEqual([len(c["conversation_history"]) for c in calls], [0, 2, 3])
        self.assertFalse(calls[2]["include_obj"])
        self.assertEqual(len(controller.conversation_history), 4)

    def test_clearance_uses_the_prompt_state_not_the_current_state(self):
        # The sample clearance check must use the (noisy) object state given
        # to the LLM, as printed in the prompt, even though C3_ACTUAL keeps
        # arriving while the LLM answers.
        controller = self.controller()
        controller._lock = threading.Lock()
        controller.broadcaster = mock.Mock()
        controller.lc = mock.Mock()
        controller.sample_channel = "LLM_SAMPLE"
        prompt_pos = [[0.50004, 0.02, 0.05], [0.6, 0, 0.05]]
        controller.latest_actual_msg = base.create_subgoal_message(
            objects_pos=prompt_pos, objects_quat=[[1, 0, 0, 0]] * 2)
        controller.latest_final_target_msg = None
        controller.args = SimpleNamespace(max_tokens=16384, max_reprompts=1)
        controller.provider = "anthropic"
        controller.anthropic_client = mock.Mock()
        controller.model = "test-model"
        controller.service_tier = "standard"
        controller.reasoning_effort = "low"
        controller.prompt_type = "anything"
        controller.num_objects = 2
        controller.fallback_goals = None
        controller.object_meshes = {0: {"name": "tri", "v0": np.array([[-0.01, -0.01, 0.0]]),
                                        "v1": np.array([[0.01, -0.01, 0.0]]),
                                        "v2": np.array([[0.0, 0.01, 0.0]])}}
        controller.object_contexts = [{
            "object_index": i, "object_name": f"object{i}", "sdf_path": "test.sdf",
            "sdf_content": "<sdf/>", "obj_path": "test.obj", "obj_content": "OBJ",
        } for i in range(2)]
        controller.prompt_base_template = "pose: {object 0 position} {object 0 orientation}"
        controller.prompt_update_template = controller.prompt_base_template
        controller.conversation_history = []
        controller.last_response_id = None
        controller.context_token_count = 0
        controller.active_context_tokens = 0
        controller.context_start_session_tokens = 0
        controller.context_limit_tokens = 260000
        controller.event_count = 0
        controller.token_logger = SimpleNamespace(
            session_total_tokens=0, session_cost_usd=0, session_cached_tokens=0,
            session_prompt_tokens=0, session_completion_tokens=0, query_count=0,
        )
        controller.build_prompt = lambda template, actual, final: base.LLMQueryController.build_prompt(
            controller, template, actual, final)
        controller.load_c3_limits = mock.Mock(return_value=(None, None))
        controller.load_sample_clearance = mock.Mock(return_value=0.03)
        controller.load_sampling_z_height = mock.Mock(return_value=0.05)
        controller.publish_llm_messages = mock.Mock()
        checks = []

        def query(**kwargs):
            self.assertIn("pose: [0.5000, 0.0200, 0.0500]", kwargs["user_prompt"])
            # A newer measurement arrives during generation: the object moved
            # 1 cm toward the sample, which would now be too close.
            with controller._lock:
                controller.latest_actual_msg = base.create_subgoal_message(
                    objects_pos=[[0.5, 0.0, 0.05], [0.6, 0, 0.05]], objects_quat=[[1, 0, 0, 0]] * 2)
            checks.append(base.validate_sample_clearance(
                [0.5, -0.0255, 0.05], kwargs["object_poses"], kwargs["object_meshes"],
                min_clearance=kwargs["min_sample_clearance"]))
            checks.append(kwargs["object_poses"])
            return dict(self.controller().parse_response(stage_response()),
                        updated_history=[], response_id=None, token_usage={"prompt_tokens": 1})

        with mock.patch.object(query_controller, "query_anthropic_with_reprompt", side_effect=query), \
                mock.patch.object(base.time, "sleep"), redirect_stdout(io.StringIO()):
            controller.handle_repositioning_event()
        (valid, reason, distance), poses = checks
        # Exactly the printed pose (0.50004 -> 0.5000), not the live one.
        self.assertEqual(poses[0]["position_xyz"], [0.5, 0.02, 0.05])
        self.assertEqual(poses[0]["quaternion_wxyz"], [1.0, 0.0, 0.0, 0.0])
        self.assertTrue(valid, reason)
        self.assertGreater(distance, 0.03)
        # Against the live pose the same sample would have been rejected.
        live = [{"object_index": 0, "position_xyz": [0.5, 0.0, 0.05], "quaternion_wxyz": [1, 0, 0, 0]}]
        self.assertFalse(base.validate_sample_clearance(
            [0.5, -0.0255, 0.05], live, controller.object_meshes, min_clearance=0.03)[0])

    def test_new_prompt_json_and_five_text_lines(self):
        parsed = self.controller().parse_response(stage_response(), num_objects=2)
        self.assertEqual(parsed["sample_xy"], [0.4, 0.1])
        self.assertEqual(parsed["objects_pos"], [[0.6, 0.1, 0.05], [0.5, -0.1, 0.05]])
        self.assertEqual(parsed["end_effector_trajectory"], stage())
        message = pd.create_trajectory_message(parsed["end_effector_trajectory"])
        decoded = base.dairlib.lcmt_saved_traj.decode(message.encode())
        self.assertEqual(decoded.trajectories[0].num_points, 101)
        self.assertEqual(decoded.trajectories[0].time_vec[:2], (0.0, 0.05))
        self.assertEqual(decoded.trajectories[0].time_vec[-2:], (4.95, 5.0))
        np.testing.assert_allclose(np.array(decoded.trajectories[1].datapoints)[:, :2],
                                   [[0.1, 0], [0, 0], [0, 0]])

    def test_new_schema_rejects_inconsistent_dt_time_velocity_and_shape(self):
        cases = []
        for dt in (0, 0.1, True, None, float("inf")):
            data = stage()
            data["dt"] = dt
            cases.append(data)
        for key, value in (("t", 0.06), ("position", [0.405, 0.1]), ("velocity", [0.01, 0, 0])):
            data = stage()
            data["trajectory"][1][key] = value
            cases.append(data)
        data = stage()
        data["trajectory"][0]["velocity"] = [0.14, 0, 0]
        cases.append(data)
        data = stage()
        data["trajectory"][-1]["velocity"] = [0.1, 0, 0]
        cases.append(data)
        for data in cases:
            with self.subTest(data=data), self.assertRaises(ValueError):
                pd.validate_end_effector_states(data)

    def test_failure_json_does_not_create_a_plan(self):
        for data in ({"failure": "missing table geometry"},
                     {"status": "failure", "reason": "no feasible approach"}):
            with self.subTest(data=data), self.assertRaisesRegex(ValueError, "no usable stage"):
                self.controller().parse_response(json.dumps(data), num_objects=2)

    def test_optional_duration_cap(self):
        controller = self.controller()
        controller.max_trajectory_duration = 5
        controller.parse_response(stage_response(), num_objects=2)
        controller.max_trajectory_duration = 4.95
        with self.assertRaisesRegex(ValueError, "duration exceeds"):
            controller.parse_response(stage_response(), num_objects=2)

    def test_requires_100_states_at_20_hz(self):
        for count in (2, 99, 101):
            data = stage()
            data["trajectory"] = [
                {"t": 0.05 * i, "position": [0.4, 0.1, 0.05], "velocity": [0, 0, 0]}
                for i in range(count)
            ]
            with self.subTest(count=count), self.assertRaisesRegex(ValueError, "exactly 100"):
                pd.validate_end_effector_states(data)
        for factory, key, time_key in ((stage, "trajectory", "t"),
                                       (states, "end_effector_states", "time")):
            data = factory()
            # Stretch 100 states to include t=5; this changes the required dt.
            for i, state in enumerate(data[key]):
                state[time_key] = 5 * i / 99
            with self.subTest(schema=key), self.assertRaisesRegex(ValueError, "t\\[k\\]"):
                pd.validate_end_effector_states(data)

    def test_demo_prompt_resolution_and_explicit_override(self):
        script_dir = pd.SAMPLING_C3_DIR
        for kind in ("base", "update"):
            path = pd.resolve_prompt_path(script_dir, "anything", kind)
            self.assertEqual(path, script_dir / "anything" / f"model_prompt_pd_{kind}.txt")
        with tempfile.TemporaryDirectory() as directory:
            override = Path(directory) / "custom.txt"
            override.write_text("custom PD prompt")
            self.assertEqual(pd.resolve_prompt_path(script_dir, "anything", "base", str(override)), override)
            with self.assertRaises(FileNotFoundError):
                pd.resolve_prompt_path(script_dir, "anything", "base", str(override.with_name("missing.txt")))
            self.assertIsNone(pd.resolve_prompt_path(Path(directory), "anything", "base"))

    def test_shipped_templates_populate_new_placeholders_without_old_schema(self):
        controller = self.controller()
        controller.demo_name = "anything"
        controller.prompt_type = "anything"
        controller.num_objects = 2
        controller.object_contexts = [{"object_name": "H_shape_cad"}, {"object_name": "N_shape_cad"}]
        controller.fallback_goals = None
        controller.c3plus_options_path = str(pd.SAMPLING_C3_DIR / "anything/parameters/sampling_c3plus_options.yaml")
        controller.workspace_limits = [[1, 0, 0, 0.24, 0.79]]
        controller.robot_radius_limits = [0.29, 0.74]
        controller.conversation_history = []
        actual = {
            "ee_position": [0.4, 0.1, 0.002],
            "raw_vector": [0] * 17 + [0.02, 0.03, 0],
            "objects": [
                {"quaternion_wxyz": [1, 0, 0, 0], "position_xyz": [0.5, 0, 0]},
                {"quaternion_wxyz": [1, 0, 0, 0], "position_xyz": [0.6, 0, 0]},
            ],
        }
        for kind in ("base", "update"):
            template = pd.resolve_prompt_path(pd.SAMPLING_C3_DIR, "anything", kind).read_text()
            template = base.prepare_anything_prompt(template, controller.num_objects)
            with self.subTest(kind=kind), mock.patch.object(controller, "load_sampling_z_height", return_value=0.002):
                prompt = controller.build_prompt(template, actual, actual)
            for placeholder in re.findall(r"\{[^{}\n]+\}", template):
                self.assertNotIn(placeholder, prompt)
            self.assertIn("first_stage_trajectory.json", prompt)
            self.assertNotIn("end_effector_states", prompt)
            if kind == "base":
                self.assertIn("z = 0.002 m", prompt)
                self.assertIn("<robot name=\"ground\">", prompt)
            self.assertIn("[0.14, 0.14, 0.0] m/s", prompt)
            self.assertIn('"velocity": [0.02, 0.03, 0]', prompt)
            self.assertIn("No dynamics rollout", prompt)
            self.assertIn("five-second playback starts at that sample", prompt)
            self.assertRegex(prompt, r"exactly 100 (?:explicit )?records")
            self.assertIn(pd.PD_PLANNING_GUIDANCE, prompt)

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
        records = states()["end_effector_states"]
        data = {"times": [state["time"] for state in records],
                "end_effector_position": [state["position"] for state in records],
                "end_effector_velocity": [state["velocity"] for state in records]}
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
            self.assertEqual(block.num_points, 101)
        position, velocity = [PiecewisePolynomial.FirstOrderHold(
            block.time_vec, np.array(block.datapoints)
        ) for block in decoded.trajectories]
        np.testing.assert_allclose(position.value(0.025).ravel(), [0.45, 0.15, 0.055])
        np.testing.assert_allclose(velocity.value(0.025).ravel(), [0.03, 0.005, 0])
        self.assertEqual(position.end_time(), 5.0)
        self.assertEqual(velocity.end_time(), 5.0)
        np.testing.assert_allclose(position.value(4.975).ravel(), [0.5, 0.2, 0.06])
        np.testing.assert_allclose(velocity.value(4.975).ravel(), [0, 0, 0])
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
        sample_msg = base.create_sample_message([0.4, 0.1, 0.05])
        with tempfile.TemporaryDirectory() as directory:
            controller.trajectory_json_file = Path(directory) / "states.json"
            with redirect_stdout(io.StringIO()):
                controller.publish_llm_messages({"end_effector_trajectory": stage()}, sample_msg, "subgoal")
            self.assertEqual(json.loads(controller.trajectory_json_file.read_text()), stage())
        args = controller.broadcaster.start_broadcasting.call_args.args
        self.assertEqual(args[:2], (sample_msg, "subgoal"))
        self.assertEqual(controller.previous_sample, [0.4, 0.1, 0.05])
        self.assertEqual(args[2].num_trajectories, 2)

    def printer_controller(self):
        controller = self.controller()
        controller.demo_name = "3d_printer"
        controller.prompt_type = "3d_printer"
        controller.num_objects = 1
        controller.z_height = None
        controller.object_contexts = [{"object_name": "cone"}]
        controller.env_contexts = base.load_environment_files_context("3d_printer")
        controller.fallback_goals = None
        controller.c3plus_options_path = str(pd.SAMPLING_C3_DIR / "3d_printer/parameters/sampling_c3plus_options.yaml")
        controller.workspace_limits = [[1, 0, 0, 0.24, 0.74], [0, 1, 0, -0.39, 0.39],
                                       [0, 0, 1, 0.025, 0.49]]
        controller.robot_radius_limits = [0.29, 0.74]
        controller.ramp_position = base.DEFAULT_RAMP_POSITION
        controller.ramp_orientation = base.DEFAULT_RAMP_ORIENTATION
        controller.conversation_history = []
        return controller

    def test_printer_pd_startup_loads_demo_templates_and_channels(self):
        script_dir = pd.SAMPLING_C3_DIR
        with mock.patch.object(sys, "argv", [
            "query_LLM_pd.py", "--demo-name", "3d_printer", "--token-log-file", "", "--api-key", "test",
        ]), mock.patch.object(base.lcm, "LCM"), \
                mock.patch.object(query_controller, "ReasoningTraceLogger"), \
                mock.patch.object(query_controller, "load_object_meshes", return_value={}), \
                mock.patch.object(query_controller, "load_environment_meshes", return_value={}), \
                mock.patch.object(pd.LLMPDQueryController, "run", autospec=True) as run, \
                redirect_stdout(io.StringIO()):
            base.main(controller_cls=pd.LLMPDQueryController, configure_parser=pd.configure_parser)
        controller = run.call_args.args[0]
        self.assertEqual(controller.prompt_type, "3d_printer")
        self.assertIsNone(controller.z_height)
        self.assertEqual(controller.num_objects, 1)
        for kind in ("base", "update"):
            self.assertEqual(getattr(controller, f"prompt_{kind}_template"),
                             (script_dir / "3d_printer" / f"model_prompt_pd_{kind}.txt").read_text())
        self.assertEqual(controller.trajectory_channel, "LLM_ee_trajectory")
        # 14 visual meshes plus ramp9's two convex collision pieces.
        self.assertEqual(len(controller.env_contexts[0]["objs"]), 16)
        self.assertEqual(controller.context_limit_tokens, 260000)

    def printer_state(self):
        return base.parse_state_vector(
            [0.3551, 0.1829, 0.08] + [0.5, 0.5, -0.5, 0.5] + [0.3551, 0.1829, 0.021]
            + [0.02, -0.03, 0.01] + [0.1, 0.2, 0.3] + [0.04, 0.05, 0.06]
        )

    def printer_response(self, data=None):
        if data is None:
            data = {"dt": 0.05, "trajectory": [
                {"t": 0.05 * i, "position": [0.35 + 0.0005 * i, 0.18 - 0.0001 * i, 0.16 + 0.0003 * i],
                 "velocity": [0.01, -0.002, 0.006] if i < 99 else [0, 0, 0]}
                for i in range(100)
            ]}
        return "```json\n" + json.dumps(data) + "\n```\n" + "\n".join([
            "sample location: [0.35, 0.18, 0.16]",
            "object 0 goal orientation: [0.5, -0.5, 0.5, 0.5]",
            "object 0 goal position: [0.4791, -0.1028, 0.071]",
        ])

    def test_printer_pd_templates_populate_all_runtime_fields(self):
        controller = self.printer_controller()
        actual = self.printer_state()
        for kind in ("base", "update"):
            path = pd.resolve_prompt_path(pd.SAMPLING_C3_DIR, "3d_printer", kind)
            self.assertEqual(path.parent.name, "3d_printer")
            template = path.read_text()
            controller.conversation_history = [] if kind == "base" else [{"role": "assistant", "content": "Previous plan"}]
            with self.subTest(kind=kind), mock.patch.object(controller, "load_sampling_z_height") as planar_height:
                prompt = controller.build_prompt(template, actual, actual)
                planar_height.assert_not_called()
            for placeholder in re.findall(r"\{[^{}\n]+\}", template):
                self.assertNotIn(placeholder, prompt)
            self.assertIn("[0.02, -0.03, 0.01]", prompt)
            self.assertIn("[0.12, 0.12, 0.12] m/s", prompt)
            self.assertIn('"angular_velocity_xyz": [0.1, 0.2, 0.3]', prompt)
            self.assertIn('"linear_velocity_xyz": [0.04, 0.05, 0.06]', prompt)
            self.assertIn("[0.5391, -0.1534, -0.0290]", prompt)
            self.assertIn("trajectory[0].position", prompt)
            self.assertIn("Repositioning is outside", prompt)
            self.assertNotIn("sample_index", prompt)

    def test_printer_spatial_response_and_lcm_playback(self):
        controller = self.printer_controller()
        parsed = controller.parse_response(self.printer_response(), num_objects=1, prompt_type="3d_printer")
        self.assertEqual(parsed["sample_z"], 0.16)
        self.assertEqual(len(parsed["objects_pos"]), 1)
        self.assertEqual(parsed["objects_pos"][0], [0.4791, -0.1028, 0.071])
        self.assertEqual(len(parsed["end_effector_trajectory"]["trajectory"]), 100)
        controller.broadcaster = mock.Mock()
        sample = base.create_sample_message([*parsed["sample_xy"], parsed["sample_z"]])
        subgoal = base.create_subgoal_message(objects_pos=parsed["objects_pos"], objects_quat=parsed["objects_quat"])
        with tempfile.TemporaryDirectory() as directory, redirect_stdout(io.StringIO()):
            controller.trajectory_json_file = Path(directory) / "first_stage_trajectory.json"
            controller.publish_llm_messages(parsed, sample, subgoal)
            self.assertEqual(json.loads(controller.trajectory_json_file.read_text()), parsed["end_effector_trajectory"])
        message = controller.broadcaster.start_broadcasting.call_args.args[2]
        decoded = base.dairlib.lcmt_saved_traj.decode(message.encode())
        self.assertEqual(decoded.trajectory_names, ["end_effector_position", "end_effector_velocity"])
        self.assertEqual(decoded.trajectories[0].time_vec[-1], 5.0)
        positions = np.array(decoded.trajectories[0].datapoints)
        np.testing.assert_allclose(positions[:, 0], [0.35, 0.18, 0.16])
        self.assertGreater(positions[2, -1], positions[2, 0])
        self.assertIsNone(controller.z_height)

    def test_printer_rejects_sample_partway_through_playback(self):
        controller = self.printer_controller()
        data = pd.extract_trajectory_json(self.printer_response())
        data["sample_index"] = 0
        self.assertIsNotNone(controller.parse_response(self.printer_response(data), num_objects=1, prompt_type="3d_printer"))
        for index in (1, -1, 100, True, 0.0):
            data["sample_index"] = index
            with self.subTest(index=index), self.assertRaisesRegex(ValueError, "sample_index must be 0"):
                controller.parse_response(self.printer_response(data), num_objects=1, prompt_type="3d_printer")
        text = self.printer_response().replace("sample location: [0.35, 0.18, 0.16]", "sample location: [0.35, 0.18]")
        with self.assertRaisesRegex(ValueError, "3D sample location"):
            controller.parse_response(text, num_objects=1, prompt_type="3d_printer")

    def test_provider_reprompts_for_new_schema_timing(self):
        bad = stage()
        bad["trajectory"][1]["t"] = 0.06
        fake_responses = [
            {"id": "bad_stage", "output_text": stage_response(bad)},
            {"id": "good_stage", "output_text": stage_response()},
        ]
        history = [{"role": "system", "content": "Retain geometry"}]
        with mock.patch.object(query_providers, "read_json_http_response", side_effect=fake_responses), redirect_stdout(io.StringIO()):
            result = base.query_openai_with_reprompt(
                "test", "test-model", "geometry", "task", conversation_history=history,
                num_objects=2, max_reprompts=1,
                response_parser=self.controller().parse_response,
                response_format=pd.TRAJECTORY_FORMAT,
            )
        self.assertEqual(result["end_effector_trajectory"], stage())
        self.assertEqual(result["updated_history"][0], history[0])
        self.assertEqual(result["response_id"], "good_stage")
        feedback = [item["content"] for item in result["updated_history"] if item["role"] == "user"][-1]
        self.assertIn("t[k] must equal k * 0.05", feedback)
        self.assertIn("first_stage_trajectory.json", feedback)

    def test_provider_reprompts_for_invalid_trajectory_with_context(self):
        bad = states()
        bad["end_effector_states"][1]["velocity"] = [1, 2]
        fake_responses = [
            {"id": "bad_response", "output_text": response(bad)},
            {"id": "good_response", "output_text": response()},
        ]
        history = [{"role": "system", "content": "Retain geometry"},
                   {"role": "assistant", "content": "Earlier plan"}]
        with mock.patch.object(query_providers, "read_json_http_response", side_effect=fake_responses) as read, redirect_stdout(io.StringIO()):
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
        self.assertIn("first_stage_trajectory.json", feedback)

    def test_verification_refusal_retry_requests_best_effort_plan(self):
        refusal = json.dumps({"failure": "No dynamics rollout is available to verify predicted object motion"})
        fake_responses = [
            {"id": "refusal", "output_text": refusal},
            {"id": "candidate", "output_text": stage_response()},
        ]
        requests = []

        def read(request, *args, **kwargs):
            requests.append(json.loads(request.data))
            return fake_responses.pop(0)

        with mock.patch.object(query_providers, "read_json_http_response", side_effect=read), redirect_stdout(io.StringIO()):
            result = base.query_openai_with_reprompt(
                "test", "test-model", "Geometry retained here", "Return a PD stage",
                num_objects=2, max_reprompts=1,
                response_parser=self.controller().parse_response,
                response_format=pd.TRAJECTORY_FORMAT,
            )
        self.assertEqual(result["end_effector_trajectory"], stage())
        self.assertEqual(requests[1]["previous_response_id"], "refusal")
        self.assertIn(pd.PD_PLANNING_GUIDANCE, requests[1]["input"][0]["content"])
        self.assertIn("not prerequisites", requests[1]["input"][0]["content"])


if __name__ == "__main__":
    unittest.main()
