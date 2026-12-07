"""Anthropic request construction in systems/llm/query_LLM.py (no API calls)."""
import io
from contextlib import redirect_stdout
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "systems" / "llm"))
import query_LLM as base  # noqa: E402

RESPONSE = ("sample location: [0.355, 0.29, 0.03]\n"
            "object 0 goal orientation: [1, 0, 0, 0]\n"
            "object 0 goal position: [0.355, 0.10, 0.011]")


class _Stream:
    def __init__(self, message):
        self.message = message

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def get_final_message(self):
        return self.message


class FakeClient:
    """Records the keyword arguments of every streaming request."""

    def __init__(self):
        self.calls = []
        usage = SimpleNamespace(input_tokens=10, cache_read_input_tokens=0,
                                cache_creation_input_tokens=0, output_tokens=5,
                                iterations=None, speed=None, output_tokens_details=None)
        text = SimpleNamespace(type="text", text=RESPONSE)
        self.message = SimpleNamespace(
            content=[text], usage=usage, stop_reason="end_turn", stop_details=None,
            model=None, id="msg_test",
            model_dump=lambda **_: {"content": [{"type": "text", "text": RESPONSE}]})
        self.messages = SimpleNamespace(stream=self._stream(beta=False))
        self.beta = SimpleNamespace(messages=SimpleNamespace(stream=self._stream(beta=True)))

    def _stream(self, beta):
        def stream(**kwargs):
            self.calls.append(dict(kwargs, _beta_endpoint=beta))
            self.message.model = kwargs["model"]
            return _Stream(self.message)
        return stream


def query(client, model, max_tokens, fallbacks="default"):
    with redirect_stdout(io.StringIO()):
        return base.query_anthropic_with_reprompt(
            client=client, model=model, system_context="context", user_prompt="prompt",
            max_tokens=max_tokens, fallbacks=fallbacks, num_objects=1,
            prompt_type="block_ramp", max_reprompts=0)


class AnthropicTaskBudgetTest(unittest.TestCase):
    def test_default_output_limit_matches_the_prompt(self):
        client = FakeClient()
        with redirect_stdout(io.StringIO()):
            result = base.query_anthropic_with_reprompt(
                client=client, model="claude-opus-5-5", system_context="context",
                user_prompt="prompt", num_objects=1, prompt_type="block_ramp",
                max_reprompts=0,
            )
        self.assertIsNotNone(result)
        call, = client.calls
        self.assertEqual(call["max_tokens"], 20_000)
        self.assertIn("20,000 tokens", call["messages"][-1]["content"])

    def test_task_budget_is_80_percent_of_max_tokens(self):
        client = FakeClient()
        self.assertIsNotNone(query(client, "claude-opus-5-5", 40000))
        call = client.calls[0]
        self.assertTrue(call["_beta_endpoint"])
        self.assertEqual(call["output_config"]["task_budget"], {"type": "tokens", "total": 32000})
        self.assertIn(base.ANTHROPIC_TASK_BUDGET_BETA, call["betas"])
        self.assertIn(base.ANTHROPIC_FALLBACK_BETA, call["betas"])  # fallbacks still on
        self.assertEqual(call["fallbacks"], "default")
        self.assertIn("effort", call["output_config"])

    def test_unlimited_max_tokens_uses_64000(self):
        client = FakeClient()
        query(client, "claude-fable-5-2", -1)
        self.assertEqual(client.calls[0]["max_tokens"], 64000)
        self.assertEqual(client.calls[0]["output_config"]["task_budget"]["total"], 51200)

    def test_no_budget_below_the_api_minimum(self):
        client = FakeClient()
        query(client, "claude-opus-5-5", 16384, fallbacks="none")   # 80% = 13107 < 20000
        call = client.calls[0]
        self.assertFalse(call["_beta_endpoint"])
        self.assertNotIn("task_budget", call.get("output_config", {}))
        self.assertNotIn("betas", call)

    def test_no_budget_on_unsupported_model(self):
        client = FakeClient()
        query(client, "claude-opus-4-6", 40000)
        call = client.calls[0]
        self.assertNotIn("task_budget", call.get("output_config", {}))
        self.assertNotIn(base.ANTHROPIC_TASK_BUDGET_BETA, call.get("betas", []))


if __name__ == "__main__":
    unittest.main()
