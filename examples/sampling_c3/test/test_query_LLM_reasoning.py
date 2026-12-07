"""Reasoning logging for returned summaries, retries, and script restarts."""

import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "systems" / "llm"))
import query_LLM as base
from systems.llm.llm_query import providers as query_providers


ANSWER = """sample location: [0.4, 0.1]
object 0 goal orientation: [1, 0, 0, 0]
object 0 goal position: [0.6, 0.1, 0.05]"""


class GPT62CostTest(unittest.TestCase):
    def test_mixed_cached_input_and_output_across_tiers_and_aliases(self):
        for family, expected in (("sol", 3.24), ("astra", 12.96)):
            for model in (f"gpt-6.2-{family}", f"GPT 6.2 {family}",
                          f"gpt6-2-{family}", f"gpt_6_2_{family}",
                          f"gpt-6.2-{family}-2026-11-01"):
                for tier, multiplier in (("standard", 1), ("fast", 2), ("priority", 2)):
                    with self.subTest(model=model, tier=tier):
                        self.assertAlmostEqual(base.estimate_prompt_cost(
                            "openai", model, 1_000_000, 200_000,
                            cached_tokens=400_000, service_tier=tier), expected * multiplier)


class ReasoningTraceTest(unittest.TestCase):
    def test_restart_clears_trace_and_records_missing_reasoning(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "reasoning.txt"
            logger = base.ReasoningTraceLogger(path)
            logger.log_response({"output_text": ANSWER}, "openai", "test", 1, 1)
            self.assertIn("No reasoning text", path.read_text())
            self.assertIn(ANSWER, path.read_text())
            restarted = base.ReasoningTraceLogger(path)
            self.assertEqual(path.read_text(), "")
            restarted.log_response({"message": {"thinking": "New reasoning", "content": ANSWER}},
                                   "ollama", "test", 1, 1)
            self.assertIn("New reasoning", path.read_text())
            self.assertNotIn("No reasoning text", path.read_text())

    def test_openai_summary_retries_are_logged_before_parsing(self):
        responses = [
            {"id": "bad", "output_text": "bad format", "output": [
                {"type": "reasoning", "summary": [{"type": "summary_text", "text": "First summary"}],
                 "encrypted_content": "opaque secret"}]},
            {"id": "good", "output_text": ANSWER, "output": [
                {"type": "reasoning", "summary": [{"type": "summary_text", "text": "Corrected summary"}]}]},
        ]
        requests = []

        def read(request, *args):
            requests.append(json.loads(request.data))
            return responses.pop(0)

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "reasoning.txt"
            logger = base.ReasoningTraceLogger(path)
            with mock.patch.object(query_providers, "read_json_http_response", side_effect=read), redirect_stdout(io.StringIO()):
                result = base.query_openai_with_reprompt(
                    "test", "gpt-test-reasoning", "geometry", "task", num_objects=1,
                    max_reprompts=1, reasoning_trace_logger=logger,
                )
            self.assertIsNotNone(result)
            self.assertTrue(all(request["reasoning"]["summary"] == "detailed" for request in requests))
            trace = path.read_text()
            for expected in ("First summary", "Corrected summary", "Attempt 1", "Attempt 2", "bad format", ANSWER):
                self.assertIn(expected, trace)
            self.assertNotIn("opaque secret", trace)

    def test_ollama_thinking_is_logged(self):
        response = {"message": {"thinking": "Choose an accessible pushing face", "content": ANSWER}}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "reasoning.txt"
            logger = base.ReasoningTraceLogger(path)
            with mock.patch.object(base.urllib.request, "urlopen", return_value=io.BytesIO(json.dumps(response).encode())), \
                    redirect_stdout(io.StringIO()):
                result = base.query_ollama_with_reprompt(
                    "http://example.invalid", "test", "geometry", "task", num_objects=1,
                    max_reprompts=0, reasoning_trace_logger=logger,
                )
            self.assertIsNotNone(result)
            self.assertIn(response["message"]["thinking"], path.read_text())

    def test_chat_and_inline_reasoning_extraction(self):
        response = {"choices": [{"message": {
            "reasoning_content": "Provider reasoning", "content": "<think>Inline trace</think>" + ANSWER,
        }}]}
        self.assertEqual(base.extract_reasoning_trace(response), "Provider reasoning\n\nInline trace")
        self.assertEqual(base.extract_reasoning_trace({"output": [
            {"type": "reasoning", "summary": [], "encrypted_content": "opaque"}
        ]}), "")


if __name__ == "__main__":
    unittest.main()
