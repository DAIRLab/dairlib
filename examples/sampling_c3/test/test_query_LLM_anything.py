"""Startup object counts, live poses, and complete multi-object subgoals."""

from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT.parents[1] / "systems" / "llm"))
import query_LLM as base
from systems.llm.llm_query import controller as query_controller
from systems.llm.llm_query import providers as query_providers
import query_LLM_pd as pd


class AnythingObjectCountTest(unittest.TestCase):
    def controller(self, directory, count, provider="openai", use_pd=False):
        demo = Path(directory) / "examples/sampling_c3/anything"
        params = demo / "parameters"
        shutil.copytree(ROOT / "anything/parameters", params)
        for kind in ("base", "update"):
            filename = f"model_prompt_{'pd_' if use_pd else ''}{kind}.txt"
            shutil.copyfile(ROOT / "anything" / filename, demo / filename)
        models = []
        for i in range(count):
            model_dir = Path(directory) / f"shape_{i}"
            model_dir.mkdir()
            sdf = model_dir / f"shape_{i}.sdf"
            sdf.write_text(f'<sdf version="1.7"><model name="shape_{i}"><link name="body"/></model></sdf>')
            (model_dir / f"shape_{i}.obj").write_text("v 0 0 0\nv 0.01 0 0\nv 0 0.01 0\nf 1 2 3\n")
            models.append(str(sdf))
        (params / "sim_params.yaml").write_text(yaml.safe_dump({"object_models": models}))
        argv = ["query_LLM_pd.py" if use_pd else "query_LLM.py", "--demo-name=anything",
                f"--provider={provider}", "--llm-backend=api", "--api-key=test", "--token-log-file="]
        if use_pd:
            for kind in ("base", "update"):
                argv.extend([f"--prompt-{kind}-file", str(demo / f"model_prompt_pd_{kind}.txt")])
        with mock.patch.object(query_controller, "DAIRLIB_DIR", directory), \
                mock.patch.object(query_controller, "ReasoningTraceLogger"), \
                mock.patch.object(base.lcm, "LCM"), \
                mock.patch.object(base.LLMQueryController, "run", autospec=True) as run, \
                mock.patch.object(sys, "argv", argv), \
                redirect_stdout(io.StringIO()):
            base.main(controller_cls=pd.LLMPDQueryController if use_pd else base.LLMQueryController,
                      configure_parser=pd.configure_parser if use_pd else None)
        return run.call_args.args[0], params

    @staticmethod
    def message(count, offset=0):
        return base.create_subgoal_message(
            [[0.4 + i * 0.01 + offset, 0.1, 0.01] for i in range(count)],
            [[1, 0, 0, 0] for _ in range(count)],
        )

    @staticmethod
    def response(count, as_json=False):
        data = {"sample location": [0.65, -0.25]}
        for i in range(count):
            data[f"object {i} goal orientation"] = [1, 0, 0, 0]
            data[f"object {i} goal position"] = [0.5 + i * 0.01, 0.2, 0.01]
        return json.dumps(data) if as_json else "\n".join(f"{k}: {v}" for k, v in data.items())

    def test_startup_expands_all_poses_and_schemas_without_reloading_count(self):
        for count in (1, 3, 11):
            with self.subTest(count=count), tempfile.TemporaryDirectory() as directory:
                controller, params = self.controller(directory, count)
                self.assertEqual(controller.num_objects, count)
                actual = base.parse_state_vector(self.message(count).state)
                final = base.parse_state_vector(self.message(count, offset=0.05).state)
                # Changing the configuration only takes effect on the next startup.
                (params / "sim_params.yaml").write_text("object_models: []\n")
                with mock.patch.object(query_controller, "load_object_files_context", side_effect=AssertionError("reloaded count")):
                    for kind in ("base", "update"):
                        template = getattr(controller, f"prompt_{kind}_template")
                        prompt = controller.build_prompt(template, actual, final)
                        self.assertNotRegex(prompt, r"\{[^{}]+\}")
                        self.assertIn(f"configured object count: {count}", prompt)
                        self.assertIn(f"required {1 + 2 * count} lines", prompt)
                        self.assertIn("Already at goal:", prompt)
                        self.assertNotRegex(prompt, r"(?i)\b(?:both objects|both goals|both final goals|five-line|five lines)\b")
                        for i in range(count):
                            self.assertIn(f"Object {i} (shape_{i}) Pose:", prompt)
                            for pose in (actual, final):
                                position = pose["objects"][i]["position_xyz"]
                                self.assertIn("[" + ", ".join(f"{x:.4f}" for x in position) + "]", prompt)
                            self.assertIn(f"object {i} goal position:", prompt)
                        # The count is fixed; the measured pose remains live.
                        moved = base.parse_state_vector(self.message(count, offset=0.02).state)
                        self.assertIn("[0.4200, 0.1000, 0.0100]", controller.build_prompt(template, moved, final))

    def test_requires_exactly_one_goal_per_configured_object_in_text_and_json(self):
        with tempfile.TemporaryDirectory() as directory:
            controller, _ = self.controller(directory, 11)
            for count in (1, 3, 11):
                controller.num_objects = count
                for as_json in (False, True):
                    with self.subTest(count=count, as_json=as_json):
                        parsed = controller.parse_response(self.response(count, as_json))
                        self.assertEqual(len(parsed["objects_pos"]), count)
                        for i, position in enumerate(parsed["objects_pos"]):
                            np.testing.assert_allclose(position, [0.5 + i * 0.01, 0.2, 0.01])
                        self.assertIsNone(controller.parse_response(self.response(count - 1, as_json)))
                        self.assertIsNone(controller.parse_response(self.response(count + 1, as_json)))
                extra_markdown = "\n".join(
                    f"**{line.split(':', 1)[0]}**:{line.split(':', 1)[1]}"
                    for line in self.response(count + 1).splitlines())
                self.assertIsNone(controller.parse_response(extra_markdown))

    def test_provider_retries_missing_goal_and_broadcasts_every_subgoal(self):
        for provider, use_pd in (("openai", False), ("ollama", False), ("openai", True), ("ollama", True)):
            with self.subTest(provider=provider, use_pd=use_pd), tempfile.TemporaryDirectory() as directory:
                controller, _ = self.controller(directory, 3, provider, use_pd=use_pd)
                if use_pd:
                    controller.trajectory_json_file = Path(directory) / "trajectory.json"
                controller.broadcaster = mock.Mock()
                controller.latest_actual_msg = self.message(3)
                controller.latest_final_target_msg = self.message(3, offset=0.05)
                make_response = self.pd_response if use_pd else self.response
                replies = [make_response(2), make_response(3)]
                # The pose as printed in the prompt (4 decimals).
                expected_poses = [
                    dict(pose, **{key: [float(f"{v:.4f}") for v in pose[key]]
                                  for key in ("position_xyz", "quaternion_wxyz")})
                    for pose in controller.parse_controller_state(controller.latest_actual_msg.state)["objects"]]
                requests = []

                def reply(request, *args, **kwargs):
                    requests.append(json.loads(request.data))
                    # The simulator moves while the provider is generating its
                    # reply. Both the retry and clearance check keep the pose
                    # that was serialized into the original user prompt.
                    controller.latest_actual_msg = self.message(3, offset=.7)
                    content = replies[len(requests) - 1]
                    if provider == "openai":
                        return {"id": f"response_{len(requests)}", "output_text": content}
                    return {"message": {"content": content}}

                def urlopen(request, *args, **kwargs):
                    response = mock.MagicMock()
                    response.__enter__.return_value.read.return_value = json.dumps(reply(request)).encode()
                    return response

                with mock.patch.object(query_providers, "read_json_http_response", side_effect=reply), \
                        mock.patch.object(base.urllib.request, "urlopen", side_effect=urlopen), \
                        mock.patch.object(base.time, "sleep"), \
                        mock.patch.object(query_providers, "validate_sample_clearance", wraps=base.validate_sample_clearance) as clearance, \
                        redirect_stdout(io.StringIO()):
                    controller.handle_repositioning_event()
                self.assertTrue(clearance.called)
                for call in clearance.call_args_list:
                    self.assertEqual(call.kwargs["object_poses"], expected_poses)
                self.assertEqual(len(requests), 2)
                if provider == "openai":
                    task = requests[0]["input"][-1]["content"]
                    self.assertEqual(requests[0]["max_output_tokens"], 20_000)
                else:
                    task = requests[0]["messages"][-1]["content"]
                    self.assertEqual(requests[0]["options"]["num_predict"], 20_000)
                self.assertEqual(task.count("20,000 tokens"), 1)
                self.assertIn("Object 2 (shape_2) Pose:", task)
                controller.broadcaster.start_broadcasting.assert_called_once()
                sample, subgoal, *trajectory = controller.broadcaster.start_broadcasting.call_args.args
                np.testing.assert_allclose(sample.state, [0.65, -0.25, 0.002])
                decoded = base.dairlib.lcmt_c3_state.decode(subgoal.encode())
                goals = base.parse_state_vector(decoded.state)["objects"]
                self.assertEqual(len(goals), 3)
                for i, goal in enumerate(goals):
                    np.testing.assert_allclose(goal["position_xyz"], [0.5 + i * 0.01, 0.2, 0.01])
                if use_pd:
                    self.assertEqual(len(trajectory), 1)
                    decoded_trajectory = base.dairlib.lcmt_saved_traj.decode(trajectory[0].encode())
                    self.assertEqual(decoded_trajectory.num_trajectories, 2)
                    self.assertEqual(decoded_trajectory.trajectories[0].time_vec[-1], 5.0)
                    self.assertEqual(len(json.loads(controller.trajectory_json_file.read_text())["trajectory"]), 100)

    def test_missing_configured_model_fails_at_startup(self):
        with tempfile.TemporaryDirectory() as directory:
            params = Path(directory) / "sim_params.yaml"
            params.write_text("object_models: [/missing/shape.sdf]\n")
            with self.assertRaisesRegex(FileNotFoundError, "Configured object 0"):
                base.load_object_files_context(params, require_all_models=True)

    @staticmethod
    def pd_response(count, as_json=False):
        trajectory = {"dt": 0.05, "trajectory": [
            {"t": i * 0.05, "position": [0.65, -0.25, 0.002], "velocity": [0, 0, 0]}
            for i in range(100)
        ]}
        if as_json:
            trajectory.update(json.loads(AnythingObjectCountTest.response(count, True)))
            return json.dumps(trajectory)
        return "```json\n" + json.dumps(trajectory) + "\n```\n" + AnythingObjectCountTest.response(count)

    def test_pd_startup_populates_every_pose_and_schema_without_reloading_count(self):
        for count in (1, 3, 11):
            with self.subTest(count=count), tempfile.TemporaryDirectory() as directory:
                controller, params = self.controller(directory, count, use_pd=True)
                self.assertEqual(controller.num_objects, count)
                actual = base.parse_state_vector(self.message(count).state)
                final = base.parse_state_vector(self.message(count, offset=0.05).state)
                (params / "sim_params.yaml").write_text("object_models: []\n")
                with mock.patch.object(query_controller, "load_object_files_context", side_effect=AssertionError("reloaded count")):
                    for kind in ("base", "update"):
                        template = getattr(controller, f"prompt_{kind}_template")
                        self.assertNotIn("{num_objects}", template)
                        self.assertNotIn("{subgoal output format}", template)
                        prompt = controller.build_prompt(template, actual, final)
                        self.assertIn(f"Configured object count: {count}", prompt)
                        self.assertIn(f"exactly these {1 + 2 * count} lines", prompt)
                        self.assertIn("first_stage_trajectory.json", prompt)
                        self.assertRegex(prompt, r"exactly 100 (?:explicit )?records")
                        self.assertNotRegex(prompt, r"(?i)\b(?:both objects|both goals|both final goals|five-line|five lines)\b")
                        for i in range(count):
                            self.assertIn(f"Object {i} (shape_{i}) Pose:", prompt)
                            self.assertIn(f"object {i} goal orientation:", prompt)
                            self.assertIn(f"object {i} goal position:", prompt)
                            for pose in (actual, final):
                                position = pose["objects"][i]["position_xyz"]
                                self.assertIn("[" + ", ".join(f"{x:.4f}" for x in position) + "]", prompt)
                        moved = base.parse_state_vector(self.message(count, offset=0.02).state)
                        self.assertIn("[0.4200, 0.1000, 0.0100]", controller.build_prompt(template, moved, final))
                for as_json in (False, True):
                    parsed = controller.parse_response(self.pd_response(count, as_json))
                    self.assertEqual(len(parsed["objects_pos"]), count)
                    message = pd.create_trajectory_message(parsed["end_effector_trajectory"])
                    self.assertEqual(message.trajectories[0].num_points, 101)
                    self.assertEqual(message.trajectories[0].time_vec[-1], 5.0)
                    self.assertIsNone(controller.parse_response(self.pd_response(count - 1, as_json)))
                    self.assertIsNone(controller.parse_response(self.pd_response(count + 1, as_json)))


if __name__ == "__main__":
    unittest.main()
