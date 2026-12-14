"""HTTP responses and CLI adapters for Codex and Claude Code."""

import base64
import json
import os.path as op
import os
import re
import shutil
import socket
import subprocess
import tempfile
import threading
import urllib.error
import urllib.request


def extract_response_content(resp_data):
    """Extracts text content from either OpenAI Responses API or Chat Completions API response."""
    if not resp_data or not isinstance(resp_data, dict):
        return ""
    # 0. Anthropic Messages API: content is a list of typed blocks
    if resp_data.get("type") == "message" and isinstance(resp_data.get("content"), list):
        return "".join(
            b.get("text", "") for b in resp_data["content"]
            if isinstance(b, dict) and b.get("type") == "text"
        ).strip()
    # 1. Responses API output array (items with type == 'message')
    output_items = resp_data.get("output", [])
    if isinstance(output_items, list):
        for item in output_items:
            if isinstance(item, dict) and item.get("type") == "message" and item.get("role", "assistant") == "assistant":
                content_parts = item.get("content", [])
                if isinstance(content_parts, list):
                    texts = [part.get("text", "") for part in content_parts if isinstance(part, dict) and part.get("text")]
                    if texts:
                        return "".join(texts).strip()
                elif isinstance(content_parts, str):
                    return content_parts.strip()
    # 2. Top-level output_text or text
    if resp_data.get("output_text"):
        return str(resp_data["output_text"]).strip()
    if resp_data.get("text"):
        return str(resp_data["text"]).strip()
    # 3. Chat Completions choices array
    choices = resp_data.get("choices", [])
    if isinstance(choices, list) and len(choices) > 0:
        msg = choices[0].get("message", {})
        if msg.get("content"):
            return str(msg["content"]).strip()
    return ""


def _responses_content_to_chat(content):
    """Converts Responses API multimodal content to Chat Completions content.

    Plain string prompts are returned unchanged. This keeps the text-only
    query path compatible while allowing callers to supply ``input_text`` and
    ``input_image`` parts.
    """
    if not isinstance(content, list):
        return content

    converted = []
    for part in content:
        if not isinstance(part, dict):
            continue
        part_type = part.get("type")
        if part_type == "input_text":
            converted.append({"type": "text", "text": part.get("text", "")})
        elif part_type == "input_image":
            image_url = part.get("image_url")
            if image_url:
                chat_part = {
                    "type": "image_url",
                    "image_url": {"url": image_url},
                }
                detail = part.get("detail")
                if detail:
                    chat_part["image_url"]["detail"] = detail
                converted.append(chat_part)
        else:
            converted.append(part)
    return converted


def _responses_message_to_chat(message):
    """Returns a Chat Completions-compatible copy of a Responses message."""
    converted = dict(message)
    converted["content"] = _responses_content_to_chat(message.get("content"))
    return converted


def read_json_http_response(request, timeout_seconds, max_timeout_retries=1):
    """Reads an HTTP JSON response, retrying transient socket read timeouts."""
    for timeout_attempt in range(max_timeout_retries + 1):
        try:
            with urllib.request.urlopen(request, timeout=timeout_seconds) as response:
                return json.loads(response.read().decode("utf-8"))
        except (TimeoutError, socket.timeout) as error:
            if timeout_attempt >= max_timeout_retries:
                raise
            print(
                f"[OpenAI Warning] Request timed out after {timeout_seconds}s "
                f"({error}); retrying once ({timeout_attempt + 1}/{max_timeout_retries})..."
            )


# ---------------------------------------------------------------------------
# CLI backends: Codex CLI for OpenAI models, Claude Code CLI for Anthropic
# models other than Fable (not offered by the Claude CLI by default).
# ---------------------------------------------------------------------------

LLM_BACKENDS = ("auto", "cli", "api")
CODEX_CLI_ENV = "CODEX_CLI"    # optional path override for the `codex` executable
CLAUDE_CLI_ENV = "CLAUDE_CLI"  # optional path override for the `claude` executable
AGY_CLI_ENV = "AGY_CLI"        # optional path override for the Antigravity `agy` executable
# Where agy keeps one SQLite file per conversation (<id>.db).
AGY_CONVERSATIONS_ENV = "AGY_CONVERSATIONS_DIR"
AGY_MAX_ARG_BYTES = 120_000
# Both CLIs look sessions up from their working directory, so every call runs
# in the same empty directory (also keeps repo files / CLAUDE.md / AGENTS.md
# out of the model's context).
LLM_CLI_WORKDIR = op.join(tempfile.gettempdir(), f"dairlib_llm_cli_{os.getuid()}")
CLI_NO_TOOLS_NOTE = (
    "\n\nAnswer directly in your final message from the information above. "
    "Do not run commands, read files, or edit files."
)


class LLMCLIError(RuntimeError):
    """A CLI backend failed (missing executable, non-zero exit, or error event)."""


def anthropic_model_in_claude_cli(model):
    """Fable is not available in the Claude CLI by default; every other supported model is."""
    return not str(model).startswith("claude-fable")


def resolve_llm_backend(provider, model, requested="auto"):
    """Returns 'cli' or 'api' for a provider and normalized model.

    auto: OpenAI -> Codex CLI; Anthropic -> Claude CLI, except Fable -> API;
    Ollama -> its local HTTP API. 'api' forces the HTTP APIs; 'cli' is auto
    but errors for Fable instead of silently using the API.
    """
    requested = (requested or "auto").lower()
    if requested not in LLM_BACKENDS:
        raise ValueError(f"Unknown LLM backend '{requested}' (choose from {', '.join(LLM_BACKENDS)}).")
    if provider == "ollama":
        return "api"
    if provider == "google":
        if requested == "api":
            raise ValueError("Google models are only available through the Antigravity CLI (agy); "
                             "use --llm-backend auto or cli.")
        return "cli"
    if provider == "anthropic" and not anthropic_model_in_claude_cli(model):
        if requested == "cli":
            raise ValueError(f"{model} is not available in the Claude CLI by default; use --llm-backend api.")
        return "api"
    return "api" if requested == "api" else "cli"


def _cli_executable(env_var, name):
    path = os.environ.get(env_var) or shutil.which(name)
    if not path:
        raise LLMCLIError(
            f"'{name}' CLI not found on PATH. Install it, set {env_var} to its path, "
            "or pass --llm-backend api."
        )
    return path


def _cli_workdir():
    os.makedirs(LLM_CLI_WORKDIR, exist_ok=True)
    return LLM_CLI_WORKDIR


def _split_prompt_content(content):
    """Returns (text, [(media_type, bytes)]) from a string or Responses-style multimodal content."""
    if not isinstance(content, list):
        return str(content or ""), []
    texts, images = [], []
    for part in content:
        if not isinstance(part, dict):
            continue
        part_type = part.get("type")
        if part_type in ("input_text", "text"):
            texts.append(part.get("text", ""))
        elif part_type == "input_image":
            url = part.get("image_url") or ""
            match = re.match(r"data:(image/[\w.+-]+);base64,(.*)", url, flags=re.DOTALL)
            if not match:
                raise LLMCLIError("CLI backends accept only inline base64 (data: URL) images.")
            images.append((match.group(1), base64.b64decode(match.group(2))))
    return "\n\n".join(texts), images


def _parse_jsonl(stdout):
    events = []
    for line in (stdout or "").splitlines():
        line = line.strip()
        if not line.startswith("{"):
            continue
        try:
            events.append(json.loads(line))
        except json.JSONDecodeError:
            continue
    return events


def _run_cli(cmd, stdin_text, timeout, label, env=None):
    """Runs a CLI command in the shared work directory; TimeoutError on timeout."""
    try:
        return subprocess.run(
            cmd, input=stdin_text, capture_output=True, text=True,
            timeout=timeout, cwd=_cli_workdir(), env=env,
        )
    except subprocess.TimeoutExpired as error:
        raise TimeoutError(f"{label} did not finish within {timeout}s") from error


def _cli_failure(label, proc, detail=None):
    stderr_tail = (proc.stderr or "").strip()[-2000:]
    msg = f"{label} exited with code {proc.returncode}"
    if detail:
        msg += f": {detail}"
    if stderr_tail:
        msg += f"\n  stderr: {stderr_tail}"
    return LLMCLIError(msg)


# Codex runs as a coding agent and by default sends ~12k tokens of tool
# definitions and agent instructions with every request. These overrides
# cut that to the system context, the prompt, and ~500 tokens for two tools
# that cannot be switched off (request_user_input, view_image). Check with
# `codex debug prompt-input` after a Codex upgrade.
CODEX_LEAN_ARGS = [
    "-c", "skills.include_instructions=false",
    "-c", "include_environment_context=false",
    "-c", "include_permissions_instructions=false",
    "-c", "include_apps_instructions=false",
    "-c", "include_collaboration_mode_instructions=false",
    "-c", 'web_search="disabled"',
    "--disable", "shell_tool",
    "--disable", "plugins",
    "--disable", "apps",
    "--disable", "multi_agent",
]
_codex_catalog_lock = threading.Lock()
_codex_catalog_path = {}


def _codex_lean_catalog(exe):
    """Returns a model catalog with the agent tooling removed, or None.

    The catalog entry, not config, turns on the code-mode `exec` tool
    (tool_mode), the multi-agent tools and instructions (multi_agent_version,
    experimental_supported_tools), and apply_patch. Built once per process
    from `codex debug models`, so it follows the installed Codex version.
    """
    with _codex_catalog_lock:
        if exe in _codex_catalog_path:
            return _codex_catalog_path[exe]
        path = None
        try:
            proc = subprocess.run([exe, "debug", "models"], capture_output=True, text=True,
                                  timeout=60, cwd=_cli_workdir())
            catalog = json.loads(proc.stdout)
            for entry in catalog["models"]:
                entry.pop("tool_mode", None)
                entry.pop("multi_agent_version", None)
                entry.pop("apply_patch_tool_type", None)
                entry["experimental_supported_tools"] = []
            path = op.join(_cli_workdir(), "codex_model_catalog.json")
            with open(path, "w", encoding="utf-8") as f:
                json.dump(catalog, f)
        except (OSError, ValueError, KeyError, TypeError, subprocess.TimeoutExpired) as error:
            print(f"[Codex CLI Warning] Could not build the lean model catalog ({error}); "
                  "requests will carry Codex's full agent tooling.")
        _codex_catalog_path[exe] = path
        return path


def codex_cli_request(model, prompt_content, system_context, resume_id=None, fork_id=None,
                      reasoning_effort=None, reasoning_summary=False, service_tier=None,
                      timeout=600):
    """Runs one `codex exec` turn and returns a Responses-API-shaped dict.

    system_context replaces Codex's built-in agent instructions
    (model_instructions_file) on every turn. resume_id continues that thread;
    fork_id continues a copy of it and leaves the original thread unchanged.
    The returned dict's "id" is the thread id to pass as resume_id next turn.
    """
    exe = _cli_executable(CODEX_CLI_ENV, "codex")
    text, images = _split_prompt_content(prompt_content)
    with tempfile.TemporaryDirectory(prefix="llm_codex_") as tmp:
        instructions_path = op.join(tmp, "instructions.md")
        with open(instructions_path, "w", encoding="utf-8") as f:
            f.write((system_context or "") + CLI_NO_TOOLS_NOTE)
        image_paths = []
        for i, (media_type, data) in enumerate(images):
            ext = media_type.split("/", 1)[1].split("+", 1)[0]
            path = op.join(tmp, f"image_{i}.{ext}")
            with open(path, "wb") as f:
                f.write(data)
            image_paths.append(path)

        # Exec-level options go before the resume/fork subcommand.
        cmd = [exe, "exec", "--json", "--skip-git-repo-check", "--sandbox", "read-only",
               "-C", _cli_workdir(), "-m", model,
               "-c", f"model_instructions_file={json.dumps(instructions_path)}"]
        cmd += CODEX_LEAN_ARGS
        catalog_path = _codex_lean_catalog(exe)
        if catalog_path:
            cmd += ["-c", f"model_catalog_json={json.dumps(catalog_path)}"]
        if reasoning_effort and reasoning_effort.lower() != "none":
            cmd += ["-c", f"model_reasoning_effort={json.dumps(reasoning_effort.lower())}"]
        cmd += ["-c", f"model_reasoning_summary={json.dumps('detailed' if reasoning_summary else 'none')}"]
        tier = str(service_tier or "").lower().strip()
        if tier in ("fast", "priority", "flex"):
            cmd += ["-c", f"service_tier={json.dumps('fast' if tier == 'priority' else tier)}"]
        if fork_id:
            cmd += ["fork", fork_id]
        elif resume_id:
            cmd += ["resume", resume_id]
        for path in image_paths:
            cmd += ["-i", path]
        cmd.append("-")  # prompt from stdin (no argv length limit)

        proc = _run_cli(cmd, text, timeout, "codex exec")

    events = _parse_jsonl(proc.stdout)
    thread_id = None
    messages, reasoning, usage, errors = [], [], {}, []
    for ev in events:
        ev_type = ev.get("type")
        if ev_type == "thread.started":
            thread_id = ev.get("thread_id") or thread_id
        elif ev_type == "item.completed":
            item = ev.get("item") or {}
            if item.get("type") == "agent_message" and item.get("text"):
                messages.append(item["text"])
            elif item.get("type") == "reasoning":
                summary = item.get("text") or item.get("summary") or ""
                if isinstance(summary, list):
                    summary = "\n".join(s.get("text", "") if isinstance(s, dict) else str(s) for s in summary)
                if summary:
                    reasoning.append(summary)
        elif ev_type == "turn.completed":
            usage = ev.get("usage") or usage
        elif ev_type in ("turn.failed", "error"):
            err = ev.get("error") or ev
            errors.append(err.get("message") if isinstance(err, dict) else str(err))
    if not messages:
        raise _cli_failure("codex exec", proc, "; ".join(e for e in errors if e) or "no agent message returned")

    input_tokens = usage.get("input_tokens", 0) or 0
    output_tokens = usage.get("output_tokens", 0) or 0
    output = [{"type": "reasoning", "summary": [{"type": "summary_text", "text": r}]} for r in reasoning]
    output.append({"type": "message", "role": "assistant",
                   "content": [{"type": "output_text", "text": messages[-1]}]})
    return {
        "id": thread_id or fork_id or resume_id,
        "model": model,
        "output": output,
        "usage": {
            "input_tokens": input_tokens,
            "output_tokens": output_tokens,
            "total_tokens": input_tokens + output_tokens,
            "input_tokens_details": {"cached_tokens": usage.get("cached_input_tokens", 0) or 0},
            "output_tokens_details": {"reasoning_tokens": usage.get("reasoning_output_tokens", 0) or 0},
        },
    }


def claude_cli_request(model, prompt_content, system_context, resume_id=None,
                       reasoning_effort=None, max_tokens=None, timeout=600):
    """Runs one `claude -p` turn with tools disabled and returns an Anthropic-Message-shaped dict.

    system_context replaces Claude Code's system prompt on every turn.
    resume_id continues a copy of that session (--fork-session), so the
    original session is never modified and a rejected attempt can be retried
    from it. The CLI records the system prompt on a session's first request and
    reuses it on resume. The returned dict's "id" is the new session id.
    reasoning_effort=None leaves the CLI's default effort.
    """
    exe = _cli_executable(CLAUDE_CLI_ENV, "claude")
    blocks = _responses_content_to_anthropic(prompt_content)
    if not isinstance(blocks, list):
        blocks = [{"type": "text", "text": str(blocks or "")}]
    stdin_line = json.dumps({"type": "user", "message": {"role": "user", "content": blocks},
                             "parent_tool_use_id": None}) + "\n"

    env = dict(os.environ)
    env["CLAUDE_CODE_DISABLE_CLAUDE_MDS"] = "1"  # no user/project CLAUDE.md or auto memory
    if max_tokens:
        env["CLAUDE_CODE_MAX_OUTPUT_TOKENS"] = str(int(max_tokens))
    # The env var outranks --effort, so set it to keep a user's shell value from overriding ours.
    env["CLAUDE_CODE_EFFORT_LEVEL"] = reasoning_effort.lower() if reasoning_effort else "auto"
    with tempfile.TemporaryDirectory(prefix="llm_claude_") as tmp:
        system_path = op.join(tmp, "system_prompt.md")
        with open(system_path, "w", encoding="utf-8") as f:
            f.write(system_context or "")
        cmd = [exe, "-p", "--model", model,
               "--input-format", "stream-json", "--output-format", "stream-json", "--verbose",
               "--system-prompt-file", system_path,
               "--tools", "", "--disallowedTools", "mcp__*", "--strict-mcp-config",
               "--disable-slash-commands"]
        if resume_id:
            cmd += ["--resume", resume_id, "--fork-session"]
        proc = _run_cli(cmd, stdin_line, timeout, "claude -p", env=env)

    events = _parse_jsonl(proc.stdout)
    content_blocks, stop_reason, served_by, result = [], None, None, None
    for ev in events:
        if ev.get("type") == "assistant":
            message = ev.get("message") or {}
            content_blocks.extend(b for b in message.get("content") or [] if isinstance(b, dict))
            stop_reason = message.get("stop_reason") or stop_reason
            served_by = message.get("model") or served_by
        elif ev.get("type") == "result":
            result = ev
    if result is None:
        raise _cli_failure("claude -p", proc, "no result event returned")
    if result.get("is_error") or result.get("subtype") not in (None, "success"):
        detail = result.get("result") or result.get("errors") or result.get("subtype")
        raise _cli_failure("claude -p", proc, str(detail))
    if not any(b.get("type") == "text" for b in content_blocks) and result.get("result"):
        content_blocks.append({"type": "text", "text": result["result"]})
    return {
        "type": "message",
        "id": result.get("session_id"),
        "model": served_by or model,
        "content": content_blocks,
        "stop_reason": result.get("stop_reason") or stop_reason,
        "usage": result.get("usage") or {},
        # Client-side estimate, cumulative over a resumed session's earlier turns.
        "total_cost_usd": result.get("total_cost_usd"),
    }


def _agy_conversation_files(conversation_id):
    base = os.environ.get(AGY_CONVERSATIONS_ENV) or op.expanduser(
        "~/.gemini/antigravity-cli/conversations")
    db = op.join(base, f"{conversation_id}.db")
    return [db, db + "-wal", db + "-shm"]


def agy_snapshot_conversation(conversation_id):
    """Copies an agy conversation's files; returns a snapshot handle or None.

    agy resumes a conversation in place and cannot fork one, so a copy taken
    before a request lets agy_restore_conversation roll the conversation back
    (e.g. drop a rejected attempt). Restoring the files was checked to work
    with agy 1.1.13; a copy under a new id is NOT accepted by agy.
    """
    if not conversation_id:
        return None
    files = _agy_conversation_files(conversation_id)
    if not op.exists(files[0]):
        print(f"[Antigravity Warning] Conversation file {files[0]} not found; "
              "rejected attempts cannot be rolled back.")
        return None
    snap_dir = tempfile.mkdtemp(prefix="agy_snap_", dir=_cli_workdir())
    saved = {}
    for path in files:
        if op.exists(path):
            dst = op.join(snap_dir, op.basename(path))
            shutil.copy2(path, dst)
            saved[path] = dst
    return {"id": conversation_id, "dir": snap_dir, "files": files, "saved": saved}


def agy_restore_conversation(snapshot):
    """Rolls a conversation back to a snapshot (the snapshot stays usable)."""
    if not snapshot:
        return
    for path in snapshot["files"]:
        if path in snapshot["saved"]:
            shutil.copy2(snapshot["saved"][path], path)
        elif op.exists(path):
            os.remove(path)


def agy_discard_snapshot(snapshot):
    if snapshot:
        shutil.rmtree(snapshot["dir"], ignore_errors=True)


def agy_cli_request(model, prompt_content, system_context, resume_id=None, timeout=600):
    """Runs one `agy -p` (Antigravity CLI) turn and returns an Anthropic-Message-shaped dict.

    agy has no system-prompt flag, so system_context is sent at the top of a
    new conversation's first message; a resumed conversation already holds it.
    resume_id continues that conversation IN PLACE (agy cannot fork): use
    agy_snapshot_conversation / agy_restore_conversation to undo a turn.
    model is an agy model id with its effort suffix (gemini-4-hydrogen-high);
    agy has no output-token limit flag. Its agent tools cannot be switched
    off: the run uses plan mode and the terminal sandbox, and the prompt asks
    for no tool use. The returned dict's "id" is the conversation id.
    """
    exe = _cli_executable(AGY_CLI_ENV, "agy")
    text, images = _split_prompt_content(prompt_content)
    if images:
        raise LLMCLIError("The Antigravity CLI backend does not take image inputs.")
    if not resume_id:
        text = ("<system_instructions>\n" + (system_context or "") + CLI_NO_TOOLS_NOTE
                + "\n</system_instructions>\n\n" + text)
    # agy takes the prompt only as an argument, and Linux caps one argument at
    # 128 KiB: a longer prompt goes in a file the model is asked to read.
    prompt_file = None
    if len(text.encode("utf-8")) > AGY_MAX_ARG_BYTES:
        fd, prompt_file = tempfile.mkstemp(prefix="agy_prompt_", suffix=".md", dir=_cli_workdir())
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(text)
        print(f"[Antigravity] Prompt is {len(text.encode('utf-8')):,} bytes; sending it as {prompt_file}.")
        text = (f"Your full message is in the file {prompt_file}. Read the whole file with your "
                "file viewer (this is the only tool you may use), then do exactly what it says.")
    cmd = [exe, f"-p={text}", "--output-format", "stream-json", "--model", model,
           "--mode", "plan", "--sandbox", "--print-timeout", f"{int(timeout)}s"]
    if resume_id:
        cmd += ["--conversation", resume_id]
    try:
        proc = _run_cli(cmd, None, timeout + 30, "agy -p")
    finally:
        if prompt_file:
            os.remove(prompt_file)

    events = _parse_jsonl(proc.stdout)
    texts, thinking, result, conversation_id = [], [], None, resume_id
    for ev in events:
        if ev.get("event") == "init":
            conversation_id = ev.get("conversation_id") or conversation_id
        elif ev.get("event") == "step_update":
            step = ev.get("step_update") or {}
            if step.get("step_type") == "agent_response":
                if step.get("text_delta"):
                    texts.append(step["text_delta"])
                for key in ("thinking_delta", "thinking"):
                    if isinstance(step.get(key), str):
                        thinking.append(step[key])
        elif ev.get("event") == "result":
            result = ev.get("result") or {}
    if result is None:
        raise _cli_failure("agy -p", proc, "no result event returned")
    if result.get("status") != "SUCCESS":
        raise _cli_failure("agy -p", proc, result.get("error") or result.get("status"))
    response = result.get("response") or "".join(texts)
    usage = result.get("usage") or {}
    content = []
    if thinking:
        content.append({"type": "thinking", "thinking": "".join(thinking)})
    content.append({"type": "text", "text": response.strip()})
    return {
        "type": "message",
        "id": result.get("conversation_id") or conversation_id,
        "model": model,
        "content": content,
        "stop_reason": result.get("finished_reason"),
        # agy: input_tokens exclude cache_read_tokens; output_tokens include thinking_tokens.
        "usage": usage,
    }


def _responses_content_to_anthropic(content):
    """Converts Responses API multimodal content (input_text / input_image parts) to Anthropic blocks.

    Plain strings are returned unchanged.
    """
    if not isinstance(content, list):
        return content
    converted = []
    for part in content:
        if not isinstance(part, dict):
            continue
        part_type = part.get("type")
        if part_type == "input_text":
            converted.append({"type": "text", "text": part.get("text", "")})
        elif part_type == "input_image":
            url = part.get("image_url") or ""
            match = re.match(r"data:(image/[\w.+-]+);base64,(.*)", url, flags=re.DOTALL)
            if match:
                converted.append({"type": "image", "source": {
                    "type": "base64", "media_type": match.group(1), "data": match.group(2)}})
            elif url:
                converted.append({"type": "image", "source": {"type": "url", "url": url}})
        else:
            converted.append(part)
    return converted


def _anthropic_request_messages(turn_messages):
    """Splits the shared history layout ([system, user, assistant, ...]) into (system, messages)."""
    system = None
    messages = []
    for m in turn_messages:
        if m["role"] in ("system", "developer") and system is None and not messages:
            system = m["content"]
            continue
        messages.append({"role": m["role"], "content": _responses_content_to_anthropic(m["content"])})
    return system, messages
