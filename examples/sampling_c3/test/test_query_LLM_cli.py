"""CLI backends in systems/llm/query_LLM.py: Codex CLI for OpenAI, Claude CLI
for Anthropic except Fable. Uses fake `codex` / `claude` executables that log
their argv/stdin and print canned JSONL (no model calls)."""
import io
import json
import os
from contextlib import redirect_stdout
from pathlib import Path
import stat
import sys
import tempfile
import textwrap
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "systems" / "llm"))
import query_LLM as base  # noqa: E402

GOOD = ("sample location: [0.355, 0.29, 0.03]\n"
        "object 0 goal orientation: [1, 0, 0, 0]\n"
        "object 0 goal position: [0.355, 0.10, 0.011]")
BAD = "I am not sure."

# Each call appends {"argv", "stdin", "env"} to $FAKE_LOG and answers with the
# next entry of $FAKE_REPLIES (the last one repeats).
FAKE_CLI = textwrap.dedent("""\
    #!{python}
    import json, os, sys
    log, replies = os.environ["FAKE_LOG"], json.loads(os.environ["FAKE_REPLIES"])
    if sys.argv[1:3] == ["debug", "models"]:
        print(json.dumps({{"models": [{{"slug": "gpt-6.2-sol", "tool_mode": "code_mode_only",
                                       "multi_agent_version": "v2", "apply_patch_tool_type": "freeform",
                                       "experimental_supported_tools": ["clock"], "context_window": 1}}]}}))
        sys.exit(0)
    n = sum(1 for _ in open(log)) if os.path.exists(log) else 0
    stdin = sys.stdin.read()
    env = {{k: os.environ.get(k) for k in ("CLAUDE_CODE_EFFORT_LEVEL", "CLAUDE_CODE_MAX_OUTPUT_TOKENS",
                                          "CLAUDE_CODE_DISABLE_CLAUDE_MDS")}}
    with open(log, "a") as f:
        f.write(json.dumps({{"argv": sys.argv[1:], "stdin": stdin, "env": env, "cwd": os.getcwd()}}) + "\\n")
    text = replies[min(n, len(replies) - 1)]
    if "{kind}" == "codex":
        events = [{{"type": "thread.started", "thread_id": "thread-%d" % n}},
                  {{"type": "item.completed", "item": {{"type": "reasoning", "text": "thinking %d" % n}}}},
                  {{"type": "item.completed", "item": {{"type": "agent_message", "text": text}}}},
                  {{"type": "turn.completed", "usage": {{"input_tokens": 100, "cached_input_tokens": 40,
                                                       "output_tokens": 20, "reasoning_output_tokens": 5}}}}]
    else:
        events = [{{"type": "system", "subtype": "init", "session_id": "sess-%d" % n}},
                  {{"type": "assistant", "message": {{"model": "claude-opus-5-5", "stop_reason": "end_turn",
                   "content": [{{"type": "thinking", "thinking": "hmm"}}, {{"type": "text", "text": text}}]}}}},
                  {{"type": "result", "subtype": "success", "is_error": False, "result": text,
                   "session_id": "sess-%d" % n, "total_cost_usd": 99.0,
                   "usage": {{"input_tokens": 10, "cache_read_input_tokens": 1000,
                             "cache_creation_input_tokens": 50, "output_tokens": 30}}}}]
    for e in events:
        print(json.dumps(e))
    """)


class CLIBackendTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.log = os.path.join(self.tmp.name, "calls.jsonl")
        env = {}
        for kind, var in (("codex", base.CODEX_CLI_ENV), ("claude", base.CLAUDE_CLI_ENV)):
            path = os.path.join(self.tmp.name, kind)
            with open(path, "w") as f:
                f.write(FAKE_CLI.format(python=sys.executable, kind=kind))
            os.chmod(path, os.stat(path).st_mode | stat.S_IEXEC)
            env[var] = path
        env.update(FAKE_LOG=self.log, FAKE_REPLIES=json.dumps([GOOD]))
        patcher = mock.patch.dict(os.environ, env)
        patcher.start()
        self.addCleanup(patcher.stop)
        base._codex_catalog_path.clear()
        self.addCleanup(base._codex_catalog_path.clear)

    def replies(self, *texts):
        os.environ["FAKE_REPLIES"] = json.dumps(list(texts))

    def calls(self):
        with open(self.log) as f:
            return [json.loads(line) for line in f]

    def openai(self, **kwargs):
        args = dict(api_key=None, api_base=None, model="gpt-6.2-sol",
                    system_context="SYSTEM", user_prompt="PROMPT",
                    num_objects=1, prompt_type="block_ramp", max_reprompts=1, backend="cli")
        args.update(kwargs)
        with redirect_stdout(io.StringIO()):
            return base.query_openai_with_reprompt(**args)

    def anthropic(self, **kwargs):
        args = dict(client=None, model="claude-opus-5-5", system_context="SYSTEM", user_prompt="PROMPT",
                    num_objects=1, prompt_type="block_ramp", max_reprompts=1,
                    backend="cli")
        args.update(kwargs)
        with redirect_stdout(io.StringIO()):
            return base.query_anthropic_with_reprompt(**args)

    def test_backend_resolution(self):
        r = base.resolve_llm_backend
        self.assertEqual(r("openai", "gpt-6.2-sol"), "cli")
        self.assertEqual(r("openai", "gpt-6-luna", "api"), "api")
        self.assertEqual(r("anthropic", "claude-opus-5-5"), "cli")
        self.assertEqual(r("anthropic", "claude-opus-4-6"), "cli")
        self.assertEqual(r("anthropic", "claude-fable-5-2"), "api")
        self.assertEqual(r("anthropic", "claude-fable-5-1"), "api")
        self.assertEqual(r("anthropic", "claude-opus-5-5", "api"), "api")
        self.assertEqual(r("ollama", "deepseek-r1:32b"), "api")
        with self.assertRaises(ValueError):
            r("anthropic", "claude-fable-5-2", "cli")

    def test_codex_new_thread_then_resume(self):
        first = self.openai(reasoning_effort="low")
        self.assertEqual(first["sample_xy"][:2], [0.355, 0.29])
        self.assertEqual(first["response_id"], "thread-0")
        self.assertEqual(first["token_usage"]["cached_tokens"], 40)
        self.assertEqual(first["token_usage"]["reasoning_tokens"], 5)
        second = self.openai(
            user_prompt="PROMPT2\nOutput length: your whole response, including "
                        "your private reasoning, is limited to 10,000 tokens.",
            conversation_history=first["updated_history"],
            last_response_id=first["response_id"], system_context="IGNORED",
            max_tokens=12_000,
        )
        self.assertEqual(second["response_id"], "thread-1")

        call0, call1 = self.calls()
        argv0 = call0["argv"]
        self.assertEqual(argv0[:2], ["exec", "--json"])
        self.assertIn("read-only", argv0)
        self.assertEqual(argv0[argv0.index("-m") + 1], "gpt-6.2-sol")
        self.assertIn('model_reasoning_effort="low"', argv0)
        self.assertNotIn("resume", argv0)
        self.assertEqual(argv0[-1], "-")
        # Lean mode: agent tooling stripped from config and the model catalog.
        for flag in ("include_environment_context=false", "skills.include_instructions=false", "multi_agent"):
            self.assertIn(flag, argv0)
        catalog_arg = next(a for a in argv0 if a.startswith("model_catalog_json="))
        with open(json.loads(catalog_arg.split("=", 1)[1])) as f:
            entry = json.load(f)["models"][0]
        self.assertEqual(entry, {"slug": "gpt-6.2-sol", "experimental_supported_tools": [],
                                 "context_window": 1})
        self.assertTrue(call0["stdin"].startswith("PROMPT\n\n"))
        self.assertIn("20,000 tokens", call0["stdin"])
        self.assertEqual(call0["cwd"], base.LLM_CLI_WORKDIR)
        # Resume continues thread-0 with only the new prompt; the original
        # system context (from history) is the instructions file.
        argv1 = call1["argv"]
        self.assertEqual(argv1[argv1.index("resume") + 1], "thread-0")
        self.assertTrue(call1["stdin"].startswith("PROMPT2\n\n"))
        self.assertIn("12,000 tokens", call1["stdin"])
        self.assertNotIn("10,000 tokens", call1["stdin"])

    def test_codex_reprompt_resumes_attempt_thread(self):
        self.replies(BAD, GOOD)
        result = self.openai()
        self.assertIsNotNone(result)
        call0, call1 = self.calls()
        self.assertNotIn("resume", call0["argv"])
        self.assertEqual(call1["argv"][call1["argv"].index("resume") + 1], "thread-0")
        self.assertIn("FORMAT REMINDER", call1["stdin"])
        self.assertIn("20,000 tokens", call1["stdin"])

    def test_claude_new_session_then_fork(self):
        first = self.anthropic(reasoning_effort="medium")
        self.assertEqual(first["response_id"], "sess-0")
        usage = first["token_usage"]
        self.assertEqual(usage["prompt_tokens"], 1060)
        self.assertEqual(usage["cached_tokens"], 1000)
        self.assertEqual(usage["cache_write_tokens"], 50)
        # Cost from this turn's tokens, not the CLI's cumulative total_cost_usd.
        self.assertAlmostEqual(usage["cost_usd"], base.estimate_anthropic_cost(
            "claude-opus-5-5", 10, 1000, 50, 30))
        second = self.anthropic(user_prompt="PROMPT2", conversation_history=first["updated_history"],
                                session_id=first["response_id"])
        self.assertEqual(second["response_id"], "sess-1")

        call0, call1 = self.calls()
        argv0 = call0["argv"]
        self.assertEqual(argv0[argv0.index("--model") + 1], "claude-opus-5-5")
        self.assertEqual(argv0[argv0.index("--tools") + 1], "")
        self.assertIn("--system-prompt-file", argv0)
        self.assertNotIn("--resume", argv0)
        self.assertEqual(call0["env"]["CLAUDE_CODE_EFFORT_LEVEL"], "medium")
        self.assertEqual(call0["env"]["CLAUDE_CODE_MAX_OUTPUT_TOKENS"], "20000")
        self.assertEqual(call0["env"]["CLAUDE_CODE_DISABLE_CLAUDE_MDS"], "1")
        msg = json.loads(call0["stdin"])
        text, = msg["message"]["content"]
        self.assertEqual(text["type"], "text")
        self.assertTrue(text["text"].startswith("PROMPT\n\n"))
        self.assertIn("20,000 tokens", text["text"])
        argv1 = call1["argv"]
        self.assertEqual(argv1[argv1.index("--resume") + 1], "sess-0")
        self.assertIn("--fork-session", argv1)

    def test_claude_reprompt_resumes_attempt_session(self):
        self.replies(BAD, GOOD)
        result = self.anthropic(session_id="base-sess")
        self.assertEqual(result["response_id"], "sess-1")
        call0, call1 = self.calls()
        self.assertEqual(call0["argv"][call0["argv"].index("--resume") + 1], "base-sess")
        self.assertEqual(call1["argv"][call1["argv"].index("--resume") + 1], "sess-0")
        self.assertIn("FORMAT REMINDER", json.loads(call1["stdin"])["message"]["content"][0]["text"])

    def test_claude_images_sent_as_blocks(self):
        prompt = [{"type": "input_text", "text": "look"},
                  {"type": "input_image", "image_url": "data:image/png;base64,iVBORw0KGgo="}]
        self.anthropic(user_prompt=prompt)
        content = json.loads(self.calls()[0]["stdin"])["message"]["content"]
        self.assertEqual(content[1], {"type": "image", "source": {
            "type": "base64", "media_type": "image/png", "data": "iVBORw0KGgo="}})
        self.assertIn("20,000 tokens", content[2]["text"])

    def test_fable_rejected_on_cli(self):
        with self.assertRaises(ValueError):
            self.anthropic(model="claude-fable-5-2")

    def test_missing_executable(self):
        os.environ[base.CODEX_CLI_ENV] = ""
        with mock.patch.object(base.shutil, "which", return_value=None), \
                self.assertRaises(base.LLMCLIError):
            self.openai()


if __name__ == "__main__":
    unittest.main()
