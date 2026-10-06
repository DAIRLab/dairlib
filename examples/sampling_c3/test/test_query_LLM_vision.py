#!/usr/bin/env python3
"""Unit tests for the pose-private vision query helpers."""

import os.path as op
import sys
import unittest

import numpy as np


SCRIPT_DIR = op.dirname(op.dirname(op.abspath(__file__)))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import query_LLM as base  # noqa: E402
import query_LLM_vision as vision  # noqa: E402


class QueryLLMVisionTest(unittest.TestCase):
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
            op.join(SCRIPT_DIR, "model_prompt_base.txt"),
            op.join(SCRIPT_DIR, "model_prompt_update.txt"),
            op.join(SCRIPT_DIR, "jacktoy", "model_prompt_base.txt"),
            op.join(SCRIPT_DIR, "jacktoy", "model_prompt_update.txt"),
        ]
        contexts = [
            {"object_index": 0, "object_name": "object_zero"},
            {"object_index": 1, "object_name": "object_one"},
        ]
        for prompt_path in prompt_paths:
            with self.subTest(prompt_path=prompt_path):
                with open(prompt_path, "r") as stream:
                    result = vision.strip_object_pose_text(stream.read(), contexts)
                self.assertEqual(result.count(vision.VISION_STATE_REPLACEMENT), 1)
                self.assertIsNone(vision._POSE_PLACEHOLDER.search(result))
                self.assertNotIn("with the following poses", result)
                self.assertNotIn("with pose:", result)
                self.assertNotIn("The final goal configuration", result)
                self.assertNotRegex(result, r"Object\s+\d+\s+Pose:")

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


if __name__ == "__main__":
    unittest.main()
