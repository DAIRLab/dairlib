#!/usr/bin/env python3
"""Unit tests for the pose-private vision query helpers."""

import json
import os.path as op
import re
import socket
import sys
import unittest
from unittest import mock

import numpy as np


SCRIPT_DIR = op.dirname(op.dirname(op.abspath(__file__)))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)
LLM_DIR = op.join(op.dirname(op.dirname(SCRIPT_DIR)), "systems", "llm")
if LLM_DIR not in sys.path:
    sys.path.insert(0, LLM_DIR)

import query_LLM as base  # noqa: E402
import query_LLM_vision as vision  # noqa: E402


class QueryLLMVisionTest(unittest.TestCase):
    def test_openai_read_timeout_is_retried(self):
        class FakeResponse:
            def __enter__(self):
                return self

            def __exit__(self, exc_type, exc_value, traceback):
                return False

            def read(self):
                return b'{"ok": true}'

        request = base.urllib.request.Request("https://example.test/responses")
        with mock.patch.object(
            base.urllib.request,
            "urlopen",
            side_effect=[socket.timeout("read timed out"), FakeResponse()],
        ) as urlopen:
            result = base.read_json_http_response(request, timeout_seconds=600)

        self.assertEqual(result, {"ok": True})
        self.assertEqual(urlopen.call_count, 2)
        self.assertEqual(urlopen.call_args_list[0].kwargs["timeout"], 600)

    def test_pose_fields_are_removed_from_model_prompt(self):
        template = """Plan for {object 0}.
Object 0 Pose:
  Orientation [qw, qx, qy, qz]: {object 0 orientation}
  Position [x, y, z]: {object 0 position}
The final goal configuration is:
  Orientation: {object 0 final orientation goal}
  Position: {object 0 final position goal}
Keep the output schema.
"""
        contexts = [{"object_index": 0, "object_name": "test_shape"}]
        result = vision.strip_object_pose_text(template, contexts)
        self.assertIn("test_shape", result)
        self.assertIn("Keep the output schema", result)
        self.assertIn("[CURRENT AND FINAL STATE — VISION ONLY]", result)
        self.assertIn("three attached calibrated images", result)
        self.assertIsNone(vision._POSE_PLACEHOLDER.search(result))
        self.assertNotIn("Object 0 Pose", result)
        self.assertNotIn("The final goal configuration", result)

    def test_all_shipped_prompts_remove_state_blocks(self):
        prompt_paths = [
            op.join(SCRIPT_DIR, "anything", "model_prompt_base.txt"),
            op.join(SCRIPT_DIR, "anything", "model_prompt_update.txt"),
            op.join(SCRIPT_DIR, "jacktoy", "model_prompt_base.txt"),
            op.join(SCRIPT_DIR, "jacktoy", "model_prompt_update.txt"),
            op.join(SCRIPT_DIR, "3d_printer", "model_prompt_base.txt"),
            op.join(SCRIPT_DIR, "3d_printer", "model_prompt_update.txt"),
        ]
        contexts = [
            {"object_index": 0, "object_name": "cone"},
            {"object_index": 1, "object_name": "object_one"},
        ]
        for prompt_path in prompt_paths:
            with self.subTest(prompt_path=prompt_path):
                with open(prompt_path, "r") as stream:
                    template = stream.read()
                if op.basename(op.dirname(prompt_path)) == "anything":
                    template = base.prepare_anything_prompt(template, len(contexts))
                result = vision.strip_object_pose_text(template, contexts)
                self.assertEqual(result.count(vision.VISION_STATE_REPLACEMENT), 1)
                self.assertIsNone(vision._POSE_PLACEHOLDER.search(result))
                self.assertNotIn("with the following poses", result)
                self.assertNotIn("with pose:", result)
                self.assertNotRegex(result, r"Object\s+\d+\s+Pose:")

    def test_3d_printer_prompt_values_population(self):
        class DummyController(base.LLMQueryController):
            def __init__(self):
                self.num_objects = 1
                self.prompt_type = "3d_printer"
                self.object_contexts = [{"object_index": 0, "object_name": "cone"}]
                self.fallback_goals = {
                    "positions": [[0.4791, -0.1028, 0.0710]],
                    "orientations": [[0.5, -0.5, 0.5, 0.5]],
                }
                self.ramp_position = base.DEFAULT_RAMP_POSITION
                self.ramp_orientation = base.DEFAULT_RAMP_ORIENTATION

        controller = DummyController()
        actual_parsed = {
            "objects": [{
                "object_index": 0,
                "quaternion_wxyz": [0.5, 0.5, -0.5, 0.5],
                "position_xyz": [0.3551, 0.1829, 0.0210],
            }]
        }
        for prompt_name in ("model_prompt_base.txt", "model_prompt_update.txt"):
            prompt_path = op.join(SCRIPT_DIR, "3d_printer", prompt_name)
            with open(prompt_path, "r") as f:
                template = f.read()

            # Text prompt population via query_LLM
            built_text = controller.build_prompt(template, actual_parsed)
            self.assertIn("[0.5000, 0.5000, -0.5000, 0.5000]", built_text)
            self.assertIn("[0.3551, 0.1829, 0.0210]", built_text)
            self.assertIn("[0.5000, -0.5000, 0.5000, 0.5000]", built_text)
            self.assertIn("[0.4791, -0.1028, 0.0710]", built_text)
            self.assertIn("[0.7071, 0.0000, 0.0000, -0.7071]", built_text)
            self.assertIn("[0.5391, -0.1534, -0.0290]", built_text)
            self.assertNotIn("{ramp link world orientation}", built_text)
            self.assertNotIn("{ramp link world position}", built_text)
            self.assertNotIn("{object 0 orientation}", built_text)
            self.assertNotIn("{object 0 position}", built_text)
            self.assertNotIn("{current ee position}", built_text)
            self.assertIn("[0.3551, 0.1829, 0.0800]", built_text)

            # Vision prompt stripping & ramp population
            vision_text = vision.strip_object_pose_text(template, controller.object_contexts)
            self.assertIn(vision.VISION_STATE_REPLACEMENT, vision_text)
            self.assertIn("[0.7071, 0.0000, 0.0000, -0.7071]", vision_text)
            self.assertIn("[0.5391, -0.1534, -0.0290]", vision_text)
            self.assertNotIn("{ramp link world orientation}", vision_text)
            self.assertNotIn("{ramp link world position}", vision_text)
            self.assertNotIn("{current ee position}", vision_text)
            self.assertNotRegex(vision_text, r"Current end-effector position")

    def test_built_request_has_no_textual_live_state(self):
        class RecordingRenderer:
            def __init__(self):
                self.actual_objects = None

            def render(self, actual_objects, final_objects):
                self.actual_objects = actual_objects
                return [
                    ({"name": f"camera_{i}", "projection": "pinhole"}, b"png")
                    for i in range(3)
                ]

        controller = vision.VisionLLMQueryController.__new__(vision.VisionLLMQueryController)
        controller.object_contexts = [{"object_index": 0, "object_name": "test_shape"}]
        controller.snapshot_renderer = RecordingRenderer()
        controller.snapshot_dir = None
        controller.scene_description = "A static, pose-free scene description."
        controller.image_detail = "high"
        controller.event_count = 0
        controller.fallback_goals = None
        controller.ramp_position = base.DEFAULT_RAMP_POSITION
        controller.ramp_orientation = base.DEFAULT_RAMP_ORIENTATION

        actual = {
            "ee_position": [0.8123, -0.7456, 0.6789],
            "objects": [{
                "object_index": 0,
                "quaternion_wxyz": [0.1111, 0.2222, 0.3333, 0.4444],
                "position_xyz": [0.5123, -0.2456, 0.0789],
            }],
        }
        final = {"objects": [{
            "object_index": 0,
            "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0],
            "position_xyz": [0.4, 0.1, 0.02],
        }]}
        template = """Move {object 0}.
Current orientation [qw, qx, qy, qz]: {object 0 orientation}
Current model-origin position [x, y, z]: {object 0 position}
Final orientation [qw, qx, qy, qz]: {object 0 final orientation goal}
Final model-origin position [x, y, z]: {object 0 final position goal}
Current end-effector position [x, y, z]: {current ee position}
Return the required output.
"""

        content = controller.build_prompt(template, actual, final)
        request_text = "\n".join(
            item["text"] for item in content if item["type"] == "input_text"
        )

        # Live values reach the renderer and therefore the images.
        self.assertEqual(controller.snapshot_renderer.actual_objects, actual["objects"])
        # They never reach any textual content in the model request.
        for live_value in ("0.1111", "0.2222", "0.5123", "-0.2456", "0.8123", "-0.7456"):
            self.assertNotIn(live_value, request_text)
        self.assertNotIn("Current end-effector position", request_text)
        self.assertNotIn("{current ee position}", request_text)
        self.assertIn("[CURRENT AND FINAL STATE — VISION ONLY]", request_text)

    def test_clearance_retry_does_not_send_state_derived_feedback(self):
        response_text = """sample location: [0.0, 0.0]
object 0 goal orientation: [1.0, 0.0, 0.0, 0.0]
object 0 goal position: [0.1, 0.0, 0.0]
"""

        class FakeResponse:
            def __init__(self, response_id):
                self.body = json.dumps({
                    "id": response_id,
                    "output_text": response_text,
                    "usage": {},
                }).encode("utf-8")

            def __enter__(self):
                return self

            def __exit__(self, exc_type, exc_value, traceback):
                return False

            def read(self):
                return self.body

        triangle = np.asarray([[-1.0, -1.0, 0.0], [1.0, -1.0, 0.0], [0.0, 1.0, 0.0]])
        object_meshes = {0: {
            "name": "test_shape",
            "v0": triangle[[0]],
            "v1": triangle[[1]],
            "v2": triangle[[2]],
        }}
        object_poses = [{
            "object_index": 0,
            "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0],
            "position_xyz": [0.0, 0.0, 0.0],
        }]
        image_prompt = [
            {"type": "input_text", "text": "Infer the current state from this image."},
            {"type": "input_image", "image_url": "data:image/png;base64,AAAA"},
        ]

        with mock.patch.object(
            base.urllib.request,
            "urlopen",
            side_effect=[FakeResponse("response_1"), FakeResponse("response_2")],
        ) as urlopen:
            result = base.query_openai_with_reprompt(
                api_key="test-key",
                model="gpt-test",
                system_context="Static model geometry.",
                user_prompt=image_prompt,
                num_objects=1,
                max_reprompts=1,
                object_poses=object_poses,
                object_meshes=object_meshes,
                min_sample_clearance=0.035,
                state_from_images_only=True,
            )

        self.assertIsNone(result)
        self.assertEqual(urlopen.call_count, 2)
        sent_payloads = [
            json.loads(call.args[0].data.decode("utf-8"))
            for call in urlopen.call_args_list
        ]
        self.assertEqual(sent_payloads[0]["input"], sent_payloads[1]["input"])
        second_request = json.dumps(sent_payloads[1])
        self.assertNotIn("distance to Object", second_request)
        self.assertNotIn("REJECTED", second_request)
        self.assertNotIn("previous_response_id", sent_payloads[1])

    def test_hard_coded_state_values_are_removed(self):
        template = """Controller instructions.
Object 0 Pose:
  Orientation [qw, qx, qy, qz]: [0.1, 0.2, 0.3, 0.4]
  Position [x, y, z]: [0.51, -0.12, 0.03]
The final goal configuration is:
  Orientation [qw, qx, qy, qz]: [1, 0, 0, 0]
  Position [x, y, z]: [0.62, 0.13, 0.03]
Return the required output.
"""
        result = vision.strip_object_pose_text(template, [])
        self.assertIn(vision.VISION_STATE_REPLACEMENT, result)
        self.assertIn("Return the required output", result)
        self.assertNotIn("0.51", result)
        self.assertNotIn("0.62", result)
        self.assertIsNone(vision._STATE_POSE_FIELD.search(result))

    def test_renderer_produces_three_png_composites(self):
        vertices = np.asarray([
            [0.0, 0.0, 0.0],
            [0.08, 0.0, 0.0],
            [0.0, 0.08, 0.0],
            [0.0, 0.0, 0.08],
        ])
        faces = np.asarray([[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]])
        meshes = {0: {
            "name": "tetrahedron",
            "v0": vertices[faces[:, 0]],
            "v1": vertices[faces[:, 1]],
            "v2": vertices[faces[:, 2]],
        }}
        renderer = vision.CalibratedSnapshotRenderer(meshes, width=128, height=128)
        current = [{
            "object_index": 0,
            "quaternion_wxyz": [1, 0, 0, 0],
            "position_xyz": [0.4, 0.0, 0.0],
        }]
        target = [{
            "object_index": 0,
            "quaternion_wxyz": [1, 0, 0, 0],
            "position_xyz": [0.5, 0.1, 0.0],
        }]
        snapshots = renderer.render(current, target)
        self.assertEqual(len(snapshots), 3)
        for metadata, png in snapshots:
            self.assertEqual(metadata["projection"], "pinhole")
            self.assertEqual(metadata["composite_resolution_px"], [256, 128])
            self.assertTrue(png.startswith(b"\x89PNG\r\n\x1a\n"))

    def test_responses_images_convert_for_chat_fallback(self):
        content = [
            {"type": "input_text", "text": "inspect"},
            {
                "type": "input_image",
                "image_url": "data:image/png;base64,AAAA",
                "detail": "high",
            },
        ]
        converted = base._responses_content_to_chat(content)
        self.assertEqual(converted[0], {"type": "text", "text": "inspect"})
        self.assertEqual(converted[1], {
            "type": "image_url",
            "image_url": {
                "url": "data:image/png;base64,AAAA",
                "detail": "high",
            },
        })


    def test_3d_printer_prompt_workspace_limits_extraction(self):
        base_path = op.join(SCRIPT_DIR, "3d_printer", "model_prompt_base.txt")
        update_path = op.join(SCRIPT_DIR, "3d_printer", "model_prompt_update.txt")
        for path in (base_path, update_path):
            with open(path, "r") as f:
                prompt_text = f.read()
            ws_limits, rad_limits = base.extract_limits_from_prompt(prompt_text)
            self.assertIsNotNone(ws_limits)
            self.assertIsNotNone(rad_limits)
            # Verify extracted workspace limits:
            # - 0.23 <= x <= 0.75
            # - -0.40 <= y <= 0.40
            # The prompt is descriptive only. Its z lower bound may differ
            # between base/update templates; runtime enforcement uses YAML.
            # - 0.28 <= sqrt(x^2+y^2) <= 0.75
            self.assertEqual(ws_limits[0], [1, 0, 0, 0.23, 0.75])
            self.assertEqual(ws_limits[1], [0, 1, 0, -0.40, 0.40])
            expected_z_min = float(re.search(r"([-0-9.]+)\s*<=\s*z\s*<=", prompt_text).group(1))
            self.assertEqual(ws_limits[2], [0, 0, 1, expected_z_min, 0.50])
            self.assertEqual(rad_limits, [0.28, 0.75])

    def test_3d_printer_controller_limits_override_prompt_limits(self):
        class DummyController(base.LLMQueryController):
            def __init__(self):
                self.c3plus_options_path = op.join(
                    SCRIPT_DIR, "3d_printer", "parameters", "sampling_c3plus_options.yaml"
                )
                self.workspace_buffer = 0.0
                # These intentionally conflict with the controller's YAML.
                self.prompt_base_template = "0.30 <= x <= 0.40"

        workspace_limits, radius_limits = DummyController().load_c3_limits()
        with open(DummyController().c3plus_options_path, "r") as f:
            expected_cfg = base.yaml.safe_load(f)
        self.assertEqual(
            workspace_limits,
            expected_cfg["workspace_limits"],
        )
        self.assertEqual(radius_limits, expected_cfg["robot_radius_limits"])

    def test_3d_printer_reprompts_for_workspace_violation(self):
        rejected = """sample location: [0.80, 0.00, 0.10]
object 0 goal orientation: [1.0, 0.0, 0.0, 0.0]
object 0 goal position: [0.48, -0.10, 0.07]
"""
        accepted = """sample location: [0.50, 0.10, 0.10]
object 0 goal orientation: [1.0, 0.0, 0.0, 0.0]
object 0 goal position: [0.48, -0.10, 0.07]
"""

        class FakeResponse:
            def __init__(self, response_id, content):
                self.body = json.dumps({
                    "id": response_id,
                    "output_text": content,
                    "usage": {},
                }).encode("utf-8")

            def __enter__(self):
                return self

            def __exit__(self, exc_type, exc_value, traceback):
                return False

            def read(self):
                return self.body

        workspace_limits = [[1, 0, 0, 0.23, 0.75], [0, 1, 0, -0.50, 0.50], [0, 0, 1, -0.02, 0.50]]
        with mock.patch.object(
            base.urllib.request,
            "urlopen",
            side_effect=[FakeResponse("response_1", rejected), FakeResponse("response_2", accepted)],
        ) as urlopen:
            result = base.query_openai_with_reprompt(
                api_key="test-key",
                model="gpt-test",
                system_context="Static context.",
                user_prompt="Choose a 3D sample.",
                num_objects=1,
                max_reprompts=1,
                workspace_limits=workspace_limits,
                robot_radius_limits=[0.28, 0.75],
                prompt_type="3d_printer",
            )

        self.assertEqual(urlopen.call_count, 2)
        self.assertEqual(result["sample_xyz"], [0.50, 0.10, 0.10])
        second_payload = json.loads(urlopen.call_args_list[1].args[0].data.decode("utf-8"))
        self.assertIn("previous_response_id", second_payload)
        correction = second_payload["input"][0]["content"]
        self.assertIn("violated workspace limits", correction)
        self.assertIn("x=0.8000 is outside [0.23, 0.75]", correction)

    def test_3d_printer_sample_limits_validation(self):
        ws_limits = [[1, 0, 0, 0.23, 0.75], [0, 1, 0, -0.40, 0.40], [0, 0, 1, 0.006, 0.50]]
        rad_limits = [0.28, 0.75]

        # Valid sample
        valid, reason = base.validate_sample_limits([0.35, 0.05, 0.05], ws_limits, rad_limits)
        self.assertTrue(valid)
        self.assertEqual(reason, "")

        # Sample with z below 0.006 (e.g. 0.005)
        valid, reason = base.validate_sample_limits([0.35, 0.05, 0.005], ws_limits, rad_limits)
        self.assertFalse(valid)
        self.assertIn("z=0.0050", reason)

        # Sample with radius below 0.28 (e.g. x=0.24, y=0.0 -> r=0.24)
        valid, reason = base.validate_sample_limits([0.24, 0.0, 0.05], ws_limits, rad_limits)
        self.assertFalse(valid)
        self.assertIn("exclusion zone", reason)

        # Sample with x outside [0.23, 0.75]
        valid, reason = base.validate_sample_limits([0.20, 0.25, 0.05], ws_limits, rad_limits)
        self.assertFalse(valid)
        self.assertIn("x=0.2000", reason)

        # Sample with z at or below 0.50 (valid)
        valid, reason = base.validate_sample_limits([0.35, 0.05, 0.45], ws_limits, rad_limits)
        self.assertTrue(valid)

        # Sample with z above 0.50 (invalid)
        valid, reason = base.validate_sample_limits([0.35, 0.05, 0.51], ws_limits, rad_limits)
        self.assertFalse(valid)
        self.assertIn("z=0.5100", reason)

    def test_3d_printer_response_parsing(self):
        sample_output = """
sample location: [0.35, 0.05, 0.08]
object 0 goal orientation: [1.0, 0.0, 0.0, 0.0]
object 0 goal position: [0.4791, -0.1028, 0.071]
"""
        parsed = base.parse_llm_response(sample_output, prompt_type="3d_printer")
        self.assertIsNotNone(parsed)
        self.assertEqual(parsed["sample_xy"], [0.35, 0.05])
        self.assertEqual(parsed["sample_z"], 0.08)
        self.assertEqual(parsed["sample_xyz"], [0.35, 0.05, 0.08])
        self.assertEqual(parsed["objects_quat"], [[1.0, 0.0, 0.0, 0.0]])
        self.assertEqual(parsed["objects_pos"], [[0.4791, -0.1028, 0.071]])

    def test_extract_clearance_from_prompt(self):
        # 1. Shipped 3d_printer prompts specify 0.03 (1 cm ball clearance)
        for prompt_name in ("model_prompt_base.txt", "model_prompt_update.txt"):
            prompt_path = op.join(SCRIPT_DIR, "3d_printer", prompt_name)
            with open(prompt_path, "r") as f:
                clearance = base.extract_clearance_from_prompt(f.read())
            self.assertEqual(clearance, 0.03)

        # 2. Text variations
        self.assertEqual(
            base.extract_clearance_from_prompt("The sample MUST BE at least 0.035 away from every cone AND ramp geometry"),
            0.035,
        )
        self.assertEqual(
            base.extract_clearance_from_prompt("Maintain at least 0.04m clearance from obstacles"),
            0.04,
        )

        # 3. Prompts without explicit clearance return None
        self.assertIsNone(base.extract_clearance_from_prompt("General prompt text with no clearance rule."))

    def test_load_sample_clearance(self):
        class DummyArgs:
            min_sample_clearance = None

        class DummyController(base.LLMQueryController):
            def __init__(self, prompt_text=None, prompt_type="3d_printer", arg_clearance=None):
                self.args = DummyArgs()
                self.args.min_sample_clearance = arg_clearance
                self.prompt_type = prompt_type
                if prompt_text is not None:
                    self.prompt_base_template = prompt_text

        # 3d_printer with prompt text containing 0.035
        c_prompt = DummyController(
            prompt_text="The sample MUST BE at least 0.035 away from every cone AND ramp geometry",
            prompt_type="3d_printer",
        )
        self.assertEqual(c_prompt.load_sample_clearance(), 0.035)

        # 3d_printer without prompt clearance defaults to 0.03 like every demo
        c_3d = DummyController(prompt_text="", prompt_type="3d_printer")
        self.assertEqual(c_3d.load_sample_clearance(), 0.03)

        # Non-3d_printer without prompt clearance defaults to 0.03
        c_other = DummyController(prompt_text="", prompt_type="anything")
        self.assertEqual(c_other.load_sample_clearance(), 0.03)

        # Explicit CLI arg overrides when no prompt clearance is present
        c_cli = DummyController(prompt_text="", prompt_type="3d_printer", arg_clearance=0.045)
        self.assertEqual(c_cli.load_sample_clearance(), 0.045)

    def test_3d_printer_clearance_against_cone_and_ramp(self):
        env_contexts = base.load_environment_files_context("3d_printer")
        env_meshes = base.load_environment_meshes(env_contexts)
        self.assertIn("ramp", env_meshes)

        # Check ramp world bounds match reference facts in prompt
        v_all = np.vstack([
            env_meshes["ramp"]["v0"],
            env_meshes["ramp"]["v1"],
            env_meshes["ramp"]["v2"],
        ])
        min_pt = v_all.min(axis=0)
        max_pt = v_all.max(axis=0)
        self.assertAlmostEqual(min_pt[0], 0.4165, delta=0.005)
        self.assertAlmostEqual(max_pt[0], 0.5397, delta=0.005)
        self.assertAlmostEqual(min_pt[1], -0.1536, delta=0.005)
        self.assertAlmostEqual(max_pt[1], 0.2156, delta=0.005)
        self.assertAlmostEqual(min_pt[2], -0.0291, delta=0.005)
        self.assertAlmostEqual(max_pt[2], 0.0754, delta=0.005)

        # Load cone mesh
        sim_params = op.join(SCRIPT_DIR, "3d_printer", "parameters", "sim_params.yaml")
        obj_contexts = base.load_object_files_context(sim_params)
        obj_meshes = base.load_object_meshes(obj_contexts)

        p_cone = [0.3551, 0.1829, 0.0210]
        object_poses = [{"object_index": 0, "position_xyz": p_cone, "quaternion_wxyz": [1, 0, 0, 0]}]

        # 1. Sample directly inside cone (offset 0.010 -> dist ~ 0.0117m)
        close_cone_sample = [p_cone[0] - 0.010, p_cone[1], p_cone[2] + 0.05]
        val, reason, dist = base.validate_sample_clearance(
            close_cone_sample, object_poses, obj_meshes, env_meshes, min_clearance=0.035
        )
        self.assertFalse(val)
        self.assertLess(dist, 0.035)
        self.assertIn("Object 0", reason)

        # 2. Sample at distance ~0.0326m from cone:
        # Fails at 0.035 (the prompt's requirement), but would have passed at 0.030!
        borderline_cone_sample = [p_cone[0] - 0.032, p_cone[1], p_cone[2] + 0.05]
        val_35, _, dist_cone = base.validate_sample_clearance(
            borderline_cone_sample, object_poses, obj_meshes, env_meshes, min_clearance=0.035
        )
        val_30, _, _ = base.validate_sample_clearance(
            borderline_cone_sample, object_poses, obj_meshes, env_meshes, min_clearance=0.030
        )
        self.assertFalse(val_35)
        self.assertTrue(val_30)
        self.assertAlmostEqual(dist_cone, 0.0326, delta=0.001)

        # 3. Sample directly against ramp surface (e.g. [0.45, 0.0, 0.02] -> dist ~ 0.0032m)
        close_ramp_sample = [0.45, 0.0, 0.02]
        val, reason, dist = base.validate_sample_clearance(
            close_ramp_sample, object_poses, obj_meshes, env_meshes, min_clearance=0.035
        )
        self.assertFalse(val)
        self.assertLess(dist, 0.035)
        self.assertIn("fixed environment (ramp)", reason)

        # 4. Sample near ramp receiving hole (e.g. [0.48, -0.10, 0.07] -> dist ~ 0.0326m)
        # Fails at 0.035, but would have passed at 0.030
        borderline_ramp_sample = [0.48, -0.10, 0.07]
        val_35, _, dist_ramp = base.validate_sample_clearance(
            borderline_ramp_sample, object_poses, obj_meshes, env_meshes, min_clearance=0.035
        )
        val_30, _, _ = base.validate_sample_clearance(
            borderline_ramp_sample, object_poses, obj_meshes, env_meshes, min_clearance=0.030
        )
        self.assertFalse(val_35)
        self.assertTrue(val_30)
        self.assertAlmostEqual(dist_ramp, 0.0326, delta=0.002)

        # 5. Safe pushing sample clear of both cone and ramp (e.g. [0.27, 0.18, 0.05])
        clear_sample = [0.27, 0.18, 0.05]
        val, reason, dist = base.validate_sample_clearance(
            clear_sample, object_poses, obj_meshes, env_meshes, min_clearance=0.035
        )
        self.assertTrue(val)
        self.assertGreaterEqual(dist, 0.035)
        self.assertEqual(reason, "")

    def test_unpruned_sdf_and_obj_loading(self):
        sim_params = op.join(SCRIPT_DIR, "3d_printer", "parameters", "sim_params.yaml")
        contexts = base.load_object_files_context(sim_params)
        self.assertEqual(len(contexts), 1)
        cone_ctx = contexts[0]
        # Verify SDF is not pruned
        self.assertIn("<sdf version=", cone_ctx["sdf_content"])
        self.assertIn("cone_collision", cone_ctx["sdf_content"])
        # Verify OBJ is NOT pruned: contains original faces and vertices
        self.assertIn("v ", cone_ctx["obj_content"])
        self.assertIn("f ", cone_ctx["obj_content"])
        self.assertIn("f 1//1 2//1 3//1", cone_ctx["obj_content"])
        self.assertNotIn("unique vertices omitted", cone_ctx["obj_content"])
        formatted = base.format_object_files_context_str(contexts, include_obj=True)
        self.assertIn(
            f"OBJ Geometry ({cone_ctx['obj_path']}):\n{cone_ctx['obj_content'].strip()}",
            formatted,
        )

    def test_environment_files_loading(self):
        env_contexts = base.load_environment_files_context("3d_printer")
        self.assertEqual(len(env_contexts), 1)
        ramp_env = env_contexts[0]
        self.assertEqual(ramp_env["env_name"], "ramp")
        self.assertIn("ramp_link", ramp_env["urdf_content"])
        # The 14 visual meshes, plus ramp9's two exact convex collision pieces
        # (decompose_ramp.py), in URDF order.
        expected = [f"ramp{i}.obj" for i in range(1, 10)]
        expected += ["ramp9_convex_0.obj", "ramp9_convex_1.obj"]
        expected += [f"ramp{i}.obj" for i in range(10, 15)]
        self.assertEqual([obj["name"] for obj in ramp_env["objs"]], expected)
        for obj in ramp_env["objs"]:
            self.assertIn("v ", obj["content"])
            self.assertIn("f ", obj["content"])
            self.assertNotIn("unique vertices omitted", obj["content"])

        # Test context formatting includes fixed environment URDF and all 14 OBJs
        formatted = base.format_object_files_context_str([], include_obj=True, env_contexts=env_contexts)
        self.assertIn("[Fixed Environment: ramp]", formatted)
        self.assertIn("URDF (examples/sampling_c3/urdf/three_d_printer/ramp/new_ramp.urdf):", formatted)
        for obj in ramp_env["objs"]:
            self.assertIn(f"OBJ Geometry ({obj['path']}):\n{obj['content'].strip()}", formatted)

    def test_only_first_context_prompt_contains_obj_geometry(self):
        object_contexts = [{
            "object_index": 0,
            "object_name": "cone",
            "sdf_path": "cone.sdf",
            "sdf_content": "<sdf>cone collision data</sdf>",
            "obj_path": "cone.obj",
            "obj_content": "v 0 0 0\nf 1 1 1",
        }]
        env_contexts = [{
            "env_name": "ramp",
            "urdf_path": "new_ramp.urdf",
            "urdf_content": "<robot/>",
            "objs": [{"name": "ramp1.obj", "path": "ramp1.obj", "content": "v 1 0 0\nf 1 1 1"}],
        }]
        first_context = base.format_object_files_context_str(
            object_contexts, include_obj=True, env_contexts=env_contexts
        )
        update_context = base.format_object_files_context_str(
            object_contexts, include_obj=False, env_contexts=env_contexts
        )
        self.assertIn("OBJ Geometry (cone.obj)", first_context)
        self.assertIn("OBJ Geometry (ramp1.obj)", first_context)
        self.assertNotIn("OBJ Geometry", update_context)
        self.assertIn("SDF (cone.sdf)", update_context)
        self.assertIn("URDF (new_ramp.urdf)", update_context)

    def test_context_reset_starts_a_new_base_prompt_window(self):
        import threading

        controller = base.LLMQueryController.__new__(base.LLMQueryController)
        controller._lock = threading.Lock()
        controller.conversation_history = [{"role": "system", "content": "prior base"}]
        controller.last_response_id = "response_previous"
        controller.context_token_count = 260000
        controller.active_context_tokens = 260000
        controller.token_logger = None

        self.assertFalse(controller.is_first_prompt_in_context())
        controller.reset_context("260,000-token regression test")
        self.assertTrue(controller.is_first_prompt_in_context())
        self.assertEqual(controller.conversation_history, [])
        self.assertIsNone(controller.last_response_id)
        self.assertEqual(controller.context_token_count, 0)
        self.assertEqual(controller.active_context_tokens, 0)

    def test_broadcaster_stops_only_on_c3_to_repositioning_transition(self):
        dairlib = base.dairlib
        import threading

        class MockBroadcaster:
            def __init__(self):
                self.is_broadcasting = True
                self.stopped_count = 0

            def stop(self):
                self.is_broadcasting = False
                self.stopped_count += 1

        controller = base.LLMQueryController.__new__(base.LLMQueryController)
        controller._lock = threading.Lock()
        controller._reposition_trigger_event = threading.Event()
        controller.handled_repositioning = True
        controller.prev_is_c3 = None
        controller.broadcaster = MockBroadcaster()

        def make_debug_data(is_c3):
            msg = dairlib.lcmt_sampling_c3_debug()
            msg.is_c3_mode = is_c3
            return msg.encode()

        # Step 1: Controller enters C3 mode (is_c3 = True)
        controller._on_debug("DEBUG", make_debug_data(True))
        # Broadcaster should NOT stop when entering C3 mode!
        self.assertTrue(controller.broadcaster.is_broadcasting)
        self.assertEqual(controller.broadcaster.stopped_count, 0)
        self.assertFalse(controller.handled_repositioning)

        # Step 2: Controller continues in C3 mode
        controller._on_debug("DEBUG", make_debug_data(True))
        self.assertTrue(controller.broadcaster.is_broadcasting)
        self.assertEqual(controller.broadcaster.stopped_count, 0)

        # Step 3: Controller transitions from C3 mode -> repositioning mode (is_c3 = False)
        controller._on_debug("DEBUG", make_debug_data(False))
        # Broadcaster MUST stop now!
        self.assertFalse(controller.broadcaster.is_broadcasting)
        self.assertEqual(controller.broadcaster.stopped_count, 1)
        self.assertTrue(controller.handled_repositioning)


if __name__ == "__main__":
    unittest.main()
