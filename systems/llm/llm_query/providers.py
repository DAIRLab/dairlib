"""Provider requests, conversation state, validation, and retries."""

import copy
import json
import socket
import time
import urllib.error
import urllib.request

try:
    import anthropic
except ImportError:
    anthropic = None

from .geometry import validate_sample_clearance
from .models import (
    ANTHROPIC_FALLBACK_BETA,
    ANTHROPIC_MODEL_SPECS,
    anthropic_reasoning_config,
    anthropic_task_budget,
    ANTHROPIC_TASK_BUDGET_BETA,
    DEFAULT_OUTPUT_TOKENS,
    _anthropic_usage_breakdown,
    estimate_anthropic_cost,
    estimate_prompt_cost,
    normalize_anthropic_model,
    normalize_google_model,
    normalize_model_name,
)
from .prompts import SPATIAL_PROMPT_TYPES, with_output_token_budget
from .responses import format_limits_summary, parse_llm_response, validate_sample_limits
from .transport import (
    agy_cli_request,
    agy_discard_snapshot,
    agy_restore_conversation,
    agy_snapshot_conversation,
    anthropic_model_in_claude_cli,
    _anthropic_request_messages,
    claude_cli_request,
    codex_cli_request,
    extract_response_content,
    read_json_http_response,
    _responses_message_to_chat,
)


def query_openai_with_reprompt(
    api_key,
    model,
    system_context,
    user_prompt,
    conversation_history=None,
    last_response_id=None,
    service_tier="standard",
    api_base="https://api.openai.com/v1",
    num_objects=2,
    max_reprompts=2,
    temperature=0.2,
    max_tokens=DEFAULT_OUTPUT_TOKENS,
    reasoning_effort="low",
    event_idx=1,
    token_logger=None,
    workspace_limits=None,
    robot_radius_limits=None,
    z_height=0.002,
    include_obj=True,
    object_poses=None,
    object_meshes=None,
    env_meshes=None,
    min_sample_clearance=0.03,
    prompt_type="anything",
    state_from_images_only=False,
    request_timeout=600,
    max_timeout_retries=1,
    response_parser=None,
    response_format=None,
    reasoning_trace_logger=None,
    backend="api",
):
    """Queries OpenAI Responses API (with reasoning persistence via previous_response_id and all_turns context),
    falling back to Chat Completions API if the endpoint does not support /responses.

    backend="cli" runs each request through the Codex CLI instead (no API key;
    last_response_id / the returned response_id are Codex thread ids)."""
    use_cli = backend == "cli"
    user_prompt = with_output_token_budget(user_prompt, max_tokens)
    # Freeze geometry transforms once for every response and retry in this call.
    object_poses = copy.deepcopy(object_poses)
    if not use_cli:
        base = api_base.rstrip('/')
        if base.endswith("/chat/completions"):
            base = base[:-17].rstrip('/')
        elif base.endswith("/responses"):
            base = base[:-10].rstrip('/')
        responses_endpoint = f"{base}/responses"
        completions_endpoint = f"{base}/chat/completions"
        headers = {
            "Content-Type": "application/json",
            "Authorization": f"Bearer {api_key}",
        }

    model = normalize_model_name(model)
    is_reasoning_model = any(m in model.lower() for m in ["o1", "o3", "o4", "reasoning", "luna", "gpt-6", "sol", "astra"])
    t_query_total = time.time()
    last_reprompt_feedback = ""
    call_total_tokens = 0
    call_prompt_tokens = 0
    call_completion_tokens = 0

    # Start from existing conversation history or establish initial system/developer context.
    # The mesh geometry established in Turn 1 is permanently retained in turn_messages[0]
    # throughout the context window and is NEVER erased or overwritten.
    turn_messages = list(conversation_history) if conversation_history else []
    if len(turn_messages) == 0:
        turn_messages.append({"role": "system", "content": system_context})

    current_response_id = last_response_id
    retry_without_state_feedback = False

    for attempt in range(max_reprompts + 1):
        is_state_private_retry = retry_without_state_feedback
        retry_without_state_feedback = False
        if attempt == 0:
            turn_messages.append({"role": "user", "content": user_prompt})
        elif not is_state_private_retry:
            last_reprompt_feedback = with_output_token_budget(
                last_reprompt_feedback, max_tokens)
            # Multi-turn conversational correction within the current turn
            turn_messages.append({"role": "assistant", "content": content})
            turn_messages.append({"role": "user", "content": last_reprompt_feedback})

        # Prepare messages adapting system to developer role for reasoning models if needed
        adapted_messages = []
        for m in turn_messages:
            if is_reasoning_model and m["role"] == "system":
                adapted = {"role": "developer", "content": m["content"]}
            elif not is_reasoning_model and m["role"] == "developer":
                adapted = {"role": "system", "content": m["content"]}
            else:
                adapted = m
            adapted_messages.append(_responses_message_to_chat(adapted))

        # Build Responses API payload to persist reasoning across prompts per:
        # https://developers.openai.com/api/docs/guides/reasoning?api-mode=responses
        payload = {
            "model": model,
        }
        # OpenAI API service_tier accepts: 'auto', 'default', 'fast', 'flex', 'priority'.
        if service_tier:
            st = str(service_tier).lower().strip()
            if st in ["fast", "priority", "flex", "auto"]:
                payload["service_tier"] = st
            elif st == "default":
                payload["service_tier"] = "default"
            # If 'standard', omit payload["service_tier"] to avoid HTTP 400 error while retaining standard tier pricing

        if is_reasoning_model:
            reasoning_cfg = {
                # Persist compatible reasoning items from earlier turns into the next sample
                "context": "all_turns",
            }
            if reasoning_trace_logger is not None:
                reasoning_cfg["summary"] = "detailed"
            if reasoning_effort and reasoning_effort.lower() != "none":
                reasoning_cfg["effort"] = reasoning_effort.lower()
            payload["reasoning"] = reasoning_cfg
        else:
            payload["temperature"] = temperature

        if max_tokens is not None and max_tokens > 0:
            payload["max_output_tokens"] = max_tokens

        # If previous_response_id is available, pass it to continue reasoning & context state seamlessly.
        # This keeps the mesh geometry from Turn 1 in context without re-sending it.
        if current_response_id:
            payload["previous_response_id"] = current_response_id
            if attempt == 0 or is_state_private_retry:
                payload["input"] = [{"role": "user", "content": user_prompt}]
            else:
                payload["input"] = [{"role": "user", "content": last_reprompt_feedback}]
        else:
            if attempt == 0 or is_state_private_retry:
                # Turn 1: provide initial developer context (with mesh geometry) and initial user prompt
                payload["input"] = [
                    {"role": "developer" if is_reasoning_model else "system", "content": system_context},
                    {"role": "user", "content": user_prompt},
                ]
            else:
                # If no previous response ID is available (e.g. mock or stateless), replay full messages in input
                payload["input"] = [
                    {"role": "developer" if is_reasoning_model and m["role"] == "system" else m["role"], "content": m["content"]}
                    for m in turn_messages
                ]

        reason_info = f", reasoning_effort={reasoning_effort}" if is_reasoning_model and reasoning_effort else ""
        tier_info = f", tier={service_tier}" if service_tier else ""
        ctx_info = f", context={len(turn_messages)} msgs"
        prev_info = f", prev_resp={current_response_id[:16]}..." if current_response_id else ", initial"
        obj_info = ", obj_geom=yes" if include_obj else ", obj_geom=retained"
        via = "Codex CLI" if use_cli else "OpenAI Responses"
        print(f"\n[{via}] Sending request to {model} (attempt {attempt + 1}/{max_reprompts + 1}{reason_info}{tier_info}{ctx_info}{prev_info}{obj_info})...")
        t0 = time.time()

        if use_cli:
            # Codex threads hold the context: resume the current thread, or
            # fork the pre-call thread for a state-private retry so the
            # rejected response is not in the model's context.
            fork_id = last_response_id if is_state_private_retry else None
            resume_id = None if is_state_private_retry else current_response_id
            if attempt == 0 or is_state_private_retry:
                cli_prompt = user_prompt
            else:
                cli_prompt = last_reprompt_feedback
            try:
                resp_data = codex_cli_request(
                    model, cli_prompt,
                    system_context=turn_messages[0]["content"],
                    resume_id=resume_id, fork_id=fork_id,
                    reasoning_effort=reasoning_effort if is_reasoning_model else None,
                    reasoning_summary=reasoning_trace_logger is not None,
                    service_tier=service_tier, timeout=request_timeout,
                )
            except TimeoutError as e:
                print(f"[OpenAI Error] Codex CLI: {e}")
                return None
        else:
            req = urllib.request.Request(
                responses_endpoint,
                data=json.dumps(payload).encode("utf-8"),
                headers=headers,
            )

            try:
                resp_data = read_json_http_response(
                    req, request_timeout, max_timeout_retries
                )
            except urllib.error.HTTPError as e:
                err_body = e.read().decode("utf-8", errors="ignore")
                # If responses endpoint returns 404, fallback to chat/completions endpoint
                if e.code == 404:
                    print(f"[OpenAI Warning] /responses endpoint not found (404), falling back to /chat/completions...")
                    cc_payload = {
                        "model": model,
                        "messages": adapted_messages,
                    }
                    if "service_tier" in payload:
                        cc_payload["service_tier"] = payload["service_tier"]
                    if is_reasoning_model:
                        if max_tokens is not None and max_tokens > 0:
                            cc_payload["max_completion_tokens"] = max_tokens
                        if reasoning_effort and reasoning_effort.lower() != "none":
                            cc_payload["reasoning_effort"] = reasoning_effort.lower()
                    else:
                        cc_payload["temperature"] = temperature
                        if max_tokens is not None and max_tokens > 0:
                            cc_payload["max_tokens"] = max_tokens
                    req = urllib.request.Request(
                        completions_endpoint,
                        data=json.dumps(cc_payload).encode("utf-8"),
                        headers=headers,
                    )
                    try:
                        resp_data = read_json_http_response(
                            req, request_timeout, max_timeout_retries
                        )
                    except Exception as cc_err:
                        print(f"[OpenAI Error] Fallback /chat/completions failed: {cc_err}")
                        raise
                # If service_tier is rejected by an endpoint/model, retry without it
                elif "service_tier" in err_body.lower() and "service_tier" in payload:
                    print("[OpenAI Warning] Endpoint rejected 'service_tier'. Retrying without service_tier...")
                    payload.pop("service_tier", None)
                    req = urllib.request.Request(
                        responses_endpoint,
                        data=json.dumps(payload).encode("utf-8"),
                        headers=headers,
                    )
                    try:
                        resp_data = read_json_http_response(
                            req, request_timeout, max_timeout_retries
                        )
                    except Exception as retry_err:
                        print(f"[OpenAI Error] Retry without service_tier failed: {retry_err}")
                        raise
                else:
                    print(f"[OpenAI Error] HTTP Error {e.code} ({e.reason}): {err_body}")
                    if e.code == 401:
                        print("[OpenAI Error] Invalid or unauthorized API key! Please check your OPENAI_API_KEY.")
                    raise
            except urllib.error.URLError as e:
                print(f"[OpenAI Error] Could not connect to OpenAI at {responses_endpoint}: {e}")
                raise
            except (TimeoutError, socket.timeout) as e:
                print(
                    f"[OpenAI Error] Request did not complete after "
                    f"{max_timeout_retries + 1} attempt(s) with a "
                    f"{request_timeout}s read timeout: {e}"
                )
                return None

        elapsed = time.time() - t0
        if reasoning_trace_logger is not None:
            reasoning_trace_logger.log_response(resp_data, "openai", model, event_idx, attempt + 1)
        content = extract_response_content(resp_data)
        new_response_id = resp_data.get("id")
        if new_response_id:
            current_response_id = new_response_id

        usage = resp_data.get("usage", {})
        prompt_tokens = usage.get("input_tokens", usage.get("prompt_tokens", 0))
        completion_tokens = usage.get("output_tokens", usage.get("completion_tokens", 0))
        total_tokens = usage.get("total_tokens", prompt_tokens + completion_tokens)
        call_total_tokens += total_tokens
        call_prompt_tokens += prompt_tokens
        call_completion_tokens += completion_tokens
        prompt_details = (usage.get("input_tokens_details") or usage.get("prompt_tokens_details") or {})
        cached_tokens = prompt_details.get("cached_tokens", 0)
        details = (usage.get("output_tokens_details") or usage.get("completion_tokens_details") or {})
        reasoning_tokens = details.get("reasoning_tokens", 0)

        parser_error = None
        try:
            parsed = (response_parser or parse_llm_response)(
                content, num_objects=num_objects, prompt_type=prompt_type
            )
        except ValueError as error:
            parsed = None
            parser_error = str(error)
        limit_violation = None
        clearance_violation = None
        format_violation = parser_error
        sample_disp = None
        if parsed is None and "null" in content.lower():
            print(f"[OpenAI Warning] Attempt {attempt + 1}: LLM output contains null. Finite numeric coordinates are required.")
            format_violation = (
                "Do NOT return null. You are provided with the complete geometry and bounds to select a valid, "
                "collision-free candidate. Return finite numeric coordinates [x, y, z] for all fields."
            )
        if parsed is not None:
            sample_xy = parsed["sample_xy"]
            sample_z = parsed.get("sample_z")
            if prompt_type in SPATIAL_PROMPT_TYPES:
                if sample_z is None:
                    print(
                        f"[OpenAI Warning] Attempt {attempt + 1}: "
                        f"{prompt_type} sample requires 3D coordinates "
                        "[x, y, z], but only 2D was returned."
                    )
                    parsed = None
                    format_violation = "Sample location must be 3D [x, y, z] including height z coordinate."
                else:
                    sample_xyz = [sample_xy[0], sample_xy[1], sample_z]
            else:
                sample_xyz = [sample_xy[0], sample_xy[1], sample_z if sample_z is not None else z_height]

            if parsed is not None:
                sample_xyz = parsed.get("samples_xyz", sample_xyz)
                sample_disp = sample_xyz if sample_z is not None else sample_xy
                is_valid_limits, limit_violation = validate_sample_limits(
                    sample_xyz,
                    workspace_limits=workspace_limits,
                    robot_radius_limits=robot_radius_limits,
                )
                if not is_valid_limits:
                    print(f"[OpenAI Warning] Attempt {attempt + 1}: Sample {sample_disp} violates workspace limits: {limit_violation}")
                    parsed = None
                elif object_meshes or env_meshes:
                    is_valid_clearance, clearance_violation, min_d = validate_sample_clearance(
                        sample_xyz,
                        object_poses=object_poses,
                        object_meshes=object_meshes,
                        env_meshes=env_meshes,
                        min_clearance=min_sample_clearance,
                    )
                    if not is_valid_clearance:
                        print(f"[OpenAI Warning] Attempt {attempt + 1}: Sample {sample_disp} violates clearance: {clearance_violation}")
                        parsed = None
                    else:
                        print(f"[Clearance] Sample {sample_disp} satisfies clearance (closest surface: {min_d:.4f}m >= {min_sample_clearance:.4f}m)")

        success = parsed is not None

        cost_usd = 0.0
        if token_logger is not None:
            cost_usd = token_logger.log_attempt(
                event_idx=event_idx,
                attempt=attempt + 1,
                provider="openai",
                model=model,
                reasoning_effort=reasoning_effort,
                prompt_tokens=prompt_tokens,
                completion_tokens=completion_tokens,
                reasoning_tokens=reasoning_tokens,
                total_tokens=total_tokens,
                wall_time_sec=elapsed,
                success=success,
                cached_tokens=cached_tokens,
                service_tier=service_tier,
            )
        else:
            cost_usd = estimate_prompt_cost(
                "openai", model, prompt_tokens, completion_tokens,
                cached_tokens=cached_tokens, service_tier=service_tier
            )
            tok_speed = f"{completion_tokens / elapsed:.1f} tok/s" if elapsed > 0 and completion_tokens > 0 else "N/A"
            reason_str = f" (Reasoning: {reasoning_tokens:,})" if reasoning_tokens > 0 else ""
            cached_str = f" (Cached: {cached_tokens:,})" if cached_tokens > 0 else ""
            cost_str = f"${cost_usd:.5f}" if cost_usd > 0 else "Free / Local"
            tier_str = f" (Tier: {service_tier})" if service_tier else ""
            print(f"\n[Token Log] Attempt {attempt + 1} Prompt & Generation took {elapsed:.2f}s (wall-clock){tier_str}:")
            print(f"  - Prompt Tokens:       {prompt_tokens:,}{cached_str}")
            print(f"  - Completion Tokens:   {completion_tokens:,}{reason_str} @ {tok_speed}")
            print(f"  - Total Tokens:        {total_tokens:,} | Cost: {cost_str}")

        print("--------------------------------------------------")
        print("[OpenAI Responses] Response Content:")
        print("--------------------------------------------------")
        print(content)
        print("--------------------------------------------------")

        if parsed is not None:
            t_total_prompt = time.time() - t_query_total
            print(f"[Timing] Total prompt time: {t_total_prompt:.2f}s (verified valid output on attempt {attempt + 1})")
            print("[OpenAI Responses] Successfully verified output format, workspace limits, and object clearance!")
            # Append final successful assistant answer to context history
            turn_messages.append({"role": "assistant", "content": content})
            parsed["updated_history"] = turn_messages
            parsed["response_id"] = current_response_id
            parsed["context_tokens"] = total_tokens
            parsed["call_total_tokens"] = call_total_tokens
            parsed["call_prompt_tokens"] = call_prompt_tokens
            parsed["call_completion_tokens"] = call_completion_tokens
            parsed["active_prompt_tokens"] = prompt_tokens
            parsed["token_usage"] = {
                "prompt_tokens": prompt_tokens,
                "cached_tokens": cached_tokens,
                "completion_tokens": completion_tokens,
                "reasoning_tokens": reasoning_tokens,
                "total_tokens": total_tokens,
                "call_total_tokens": call_total_tokens,
                "service_tier": service_tier,
                "wall_time_sec": elapsed,
                "cost_usd": cost_usd,
            }
            return parsed

        if attempt < max_reprompts:
            # A clearance result depends on the live object pose. In vision-only
            # mode, retry the original image request independently rather than
            # reveal the result or retain the rejected response in model context.
            if clearance_violation and state_from_images_only:
                print(
                    "[OpenAI] Rejecting sample locally and resampling without "
                    "state-derived feedback."
                )
                current_response_id = last_response_id
                retry_without_state_feedback = True
                continue
            sample_fmt = (
                "[x, y, z]"
                if prompt_type in SPATIAL_PROMPT_TYPES
                else "[x, y]"
            )
            disp = sample_disp if sample_disp else "sample"
            if prompt_type == "jacktoy":
                format_template_str = (
                    "sample location: [x, y, z]\n"
                    "jack goal orientation: [w, x, y, z]\n"
                    "jack goal position: [x, y, z]"
                )
                num_lines_str = "3 lines"
            else:
                lines = [f"sample location: {sample_fmt}"]
                for i in range(num_objects):
                    lines.append(f"object {i} goal orientation: [w{i}, x{i}, y{i}, z{i}]")
                    lines.append(f"object {i} goal position: [x{i}, y{i}, z{i}]")
                format_template_str = "\n".join(lines)
                num_lines_str = f"{1 + 2 * num_objects} lines"
            if response_format:
                format_template_str = response_format
                num_lines_str = "requested sample, subgoals, and trajectory JSON"

            if clearance_violation:
                print(f"[OpenAI] Rejecting attempt {attempt + 1} due to surface clearance violation. Reprompting with constraint reminder...")
                last_reprompt_feedback = (
                    f"[IMPORTANT CORRECTION]: Previous proposed sample location {disp} was REJECTED because it is too close to a surface:\n"
                    f"  - {clearance_violation}\n"
                    f"The end-effector sample MUST have at least {min_sample_clearance:.3g}m ({min_sample_clearance * 1000:.1f}mm) clearance away from ALL object and ramp surfaces, "
                    f"measured from the center of the spherical end-effector.\n"
                    f"Please choose a different sample location {sample_fmt} that maintains at least {min_sample_clearance:.3g}m clearance from every surface."
                )
            elif limit_violation:
                print(f"[OpenAI] Rejecting attempt {attempt + 1} due to workspace limit violation. Reprompting with constraint reminder...")
                last_reprompt_feedback = (
                    f"[IMPORTANT CORRECTION]: Previous proposed sample location {disp} was REJECTED because it violated workspace limits:\n"
                    f"  - {limit_violation}\n"
                    f"Please choose a different sample location {sample_fmt} that strictly obeys all workspace and radius limits:\n"
                    f"{format_limits_summary(workspace_limits, robot_radius_limits)}"
                )
            elif format_violation:
                print(f"[OpenAI] Rejecting attempt {attempt + 1} due to format error: {format_violation}. Retrying with format correction...")
                last_reprompt_feedback = (
                    f"[IMPORTANT FORMAT REMINDER]: {format_violation}\n"
                    f"Output ONLY the {num_lines_str} in the exact format required:\n"
                    f"{format_template_str}\n"
                    f"with no markdown, explanations, or commentary."
                )
            else:
                print(f"[OpenAI] Output did not match required format. Retrying with format correction...")
                last_reprompt_feedback = (
                    f"[IMPORTANT FORMAT REMINDER]: Previous attempt failed to parse.\n"
                    f"Output ONLY the {num_lines_str} in the exact format required:\n"
                    f"{format_template_str}\n"
                    f"with no markdown, explanations, or commentary."
                )
        else:
            if clearance_violation:
                print(f"[OpenAI Error] Exceeded max reprompts ({max_reprompts}). Last attempt rejected due to object clearance: {clearance_violation}")
            elif limit_violation:
                print(f"[OpenAI Error] Exceeded max reprompts ({max_reprompts}). Last attempt rejected due to workspace limits: {limit_violation}")
            elif format_violation:
                print(f"[OpenAI Error] Exceeded max reprompts ({max_reprompts}). Last attempt rejected due to format error: {format_violation}")
            else:
                print(f"[OpenAI Error] Exceeded max reprompts ({max_reprompts}). Output did not match required format.")
            return None

    return None


def _query_messages_with_reprompt(
    client,
    model,
    system_context,
    user_prompt,
    conversation_history=None,
    service_tier="standard",
    num_objects=2,
    max_reprompts=2,
    max_tokens=DEFAULT_OUTPUT_TOKENS,
    reasoning_effort=None,
    fallbacks="default",
    event_idx=1,
    token_logger=None,
    workspace_limits=None,
    robot_radius_limits=None,
    z_height=0.002,
    include_obj=True,
    object_poses=None,
    object_meshes=None,
    env_meshes=None,
    min_sample_clearance=0.03,
    prompt_type="anything",
    state_from_images_only=False,
    response_parser=None,
    response_format=None,
    reasoning_trace_logger=None,
    backend="api",
    session_id=None,
    request_timeout=600,
    agy_snapshot=None,
):
    """Queries the Anthropic Messages API (Opus / Fable), retaining multi-turn context and reprompting if needed.

    backend="cli" runs each request through the Claude Code CLI instead (not
    for Fable): session_id is the Claude CLI session to continue (None starts
    one), and the returned response_id is the new session id. Fast mode, task
    budgets, and refusal fallbacks are API-only.

    backend="agy" runs Google Gemini models through the Antigravity CLI the
    same way (use query_google_with_reprompt, which manages agy_snapshot).

    The API is stateless, so the whole history is resent each turn. Assistant
    turns are stored as full content blocks (thinking blocks included) so the
    model keeps its reasoning across turns, and automatic prompt caching makes
    the resent prefix (system context with mesh geometry + earlier turns) bill
    at cache-read rates.
    """
    use_agy = backend == "agy"
    use_cli = backend in ("cli", "agy")
    tag = "Google" if use_agy else "Anthropic"
    via = "Antigravity CLI" if use_agy else "Claude CLI" if use_cli else "Anthropic"
    if anthropic is None and not use_cli:
        raise RuntimeError("The 'anthropic' package is required for --provider anthropic (pip install anthropic).")
    object_poses = copy.deepcopy(object_poses)
    current_session = session_id
    if use_agy:
        model = normalize_google_model(model, reasoning_effort)
        spec = {"fast": False, "fallbacks": False}
        thinking, effort = None, model.rsplit("-", 1)[-1]  # effort is part of the agy model id
    else:
        model = normalize_anthropic_model(model)
        if use_cli and not anthropic_model_in_claude_cli(model):
            raise ValueError(f"{model} is not available in the Claude CLI by default; use the API backend.")
        spec = ANTHROPIC_MODEL_SPECS[model]
        thinking, effort = anthropic_reasoning_config(
            model, reasoning_effort, summarize=reasoning_trace_logger is not None
        )
    effort_label = effort or "none"

    use_fast = bool(service_tier and str(service_tier).lower() == "fast")
    if use_fast and use_cli:
        print(f"[{tag} Warning] Fast mode is API-only; the {via} uses standard speed.")
        use_fast = False
    if use_fast and not spec["fast"]:
        print(f"[Anthropic Warning] Fast mode is not available for {model}; using standard speed.")
        use_fast = False
    use_fallbacks = bool(fallbacks and fallbacks != "none" and spec["fallbacks"] and not use_cli)

    if max_tokens is None or max_tokens <= 0:
        max_tokens = 64000
    user_prompt = with_output_token_budget(user_prompt, max_tokens)
    if use_cli:
        task_budget = None  # API-only beta
    else:
        task_budget, task_budget_skip = anthropic_task_budget(model, max_tokens)
        if task_budget_skip:
            print(f"[Anthropic] No task budget: {task_budget_skip}.")

    t_query_total = time.time()
    last_reprompt_feedback = ""
    call_total_tokens = 0
    call_prompt_tokens = 0
    call_completion_tokens = 0
    assistant_blocks = None
    content = ""

    turn_messages = list(conversation_history) if conversation_history else []
    if len(turn_messages) == 0:
        turn_messages.append({"role": "system", "content": system_context})
    retry_without_state_feedback = False

    for attempt in range(max_reprompts + 1):
        is_state_private_retry = retry_without_state_feedback
        retry_without_state_feedback = False
        if attempt == 0:
            turn_messages.append({"role": "user", "content": user_prompt})
        elif not is_state_private_retry:
            last_reprompt_feedback = with_output_token_budget(
                last_reprompt_feedback, max_tokens)
            turn_messages.append({"role": "assistant", "content": assistant_blocks})
            turn_messages.append({"role": "user", "content": last_reprompt_feedback})
        # A state-private retry resends the history unchanged: the rejected
        # response was never appended.

        system, messages = _anthropic_request_messages(turn_messages)
        request = dict(
            model=model,
            max_tokens=max_tokens,
            messages=messages,
            # Caches the last cacheable block; each turn reads the previous
            # turn's prefix from cache.
            cache_control={"type": "ephemeral"},
        )
        if system:
            request["system"] = system
        if thinking is not None:
            request["thinking"] = thinking
        output_config = {}
        if effort is not None:
            output_config["effort"] = effort
        if task_budget is not None:
            output_config["task_budget"] = {"type": "tokens", "total": task_budget}
        if output_config:
            request["output_config"] = output_config
        if use_fast:
            request["speed"] = "fast"
        betas = []
        if use_fallbacks:
            betas.append(ANTHROPIC_FALLBACK_BETA)
            request["fallbacks"] = fallbacks
        if task_budget is not None:
            betas.append(ANTHROPIC_TASK_BUDGET_BETA)

        fb_info = ", fallbacks=default" if use_fallbacks else ""
        fast_info = ", speed=fast" if use_fast else ""
        tb_info = f", task_budget={task_budget}" if task_budget is not None else ""
        print(f"\n[{via}] Sending request to {model} (attempt {attempt + 1}/{max_reprompts + 1}, "
              f"effort={effort_label}{fast_info}{fb_info}{tb_info}, context={len(turn_messages)} msgs, "
              f"obj_geom={'yes' if include_obj else 'retained'}, max_tokens={max_tokens})...")
        t0 = time.time()
        if use_agy:
            # agy continues its conversation in place; a state-private retry
            # first rolls it back to the pre-query snapshot.
            if attempt == 0 or is_state_private_retry:
                if is_state_private_retry:
                    agy_restore_conversation(agy_snapshot)
                resume_id, cli_prompt = session_id, user_prompt
            else:
                resume_id, cli_prompt = current_session, last_reprompt_feedback
            try:
                resp_data = agy_cli_request(
                    model, cli_prompt,
                    system_context=turn_messages[0]["content"],
                    resume_id=resume_id, timeout=request_timeout,
                )
            except TimeoutError as e:
                print(f"[{tag} Error] Antigravity CLI: {e}")
                return None
            elapsed = time.time() - t0
            current_session = resp_data.get("id") or current_session
            if reasoning_trace_logger is not None:
                reasoning_trace_logger.log_response(resp_data, "google", model, event_idx, attempt + 1)
            content = extract_response_content(resp_data)
            assistant_blocks = [{"type": "text", "text": content}]
            usage = resp_data.get("usage") or {}
            # agy: input_tokens exclude cache reads; output_tokens include thinking.
            cache_read = usage.get("cache_read_tokens", 0) or 0
            prompt_tokens = (usage.get("input_tokens", 0) or 0) + cache_read
            cache_write = 0
            completion_tokens = usage.get("output_tokens", 0) or 0
            reasoning_tokens = usage.get("thinking_tokens", 0) or 0
            total_tokens = prompt_tokens + completion_tokens
            fast_billed = False
            cost_usd = 0.0  # no per-token pricing for the Antigravity subscription
            call_total_tokens += total_tokens
            call_prompt_tokens += prompt_tokens
            call_completion_tokens += completion_tokens
            stop_reason = resp_data.get("stop_reason")
        elif use_cli:
            # Each request forks a session (claude_cli_request), so the
            # pre-call session stays clean for a state-private retry.
            if attempt == 0 or is_state_private_retry:
                resume_id, cli_prompt = session_id, user_prompt
            else:
                resume_id, cli_prompt = current_session, last_reprompt_feedback
            try:
                resp_data = claude_cli_request(
                    model, cli_prompt,
                    system_context=turn_messages[0]["content"],
                    resume_id=resume_id, reasoning_effort=effort,
                    max_tokens=max_tokens, timeout=request_timeout,
                )
            except TimeoutError as e:
                print(f"[{tag} Error] Claude CLI: {e}")
                return None
            elapsed = time.time() - t0
            current_session = resp_data.get("id") or current_session
            if reasoning_trace_logger is not None:
                reasoning_trace_logger.log_response(resp_data, "anthropic", model, event_idx, attempt + 1)
            content = extract_response_content(resp_data)
            # History is bookkeeping only here (the CLI session holds the
            # context), so keep plain text rather than signed thinking blocks.
            assistant_blocks = [{"type": "text", "text": content}]
            usage = resp_data.get("usage") or {}
            served_by = resp_data.get("model") or model
            uncached_in = usage.get("input_tokens", 0) or 0
            cache_read = usage.get("cache_read_input_tokens", 0) or 0
            cache_write = usage.get("cache_creation_input_tokens", 0) or 0
            completion_tokens = usage.get("output_tokens", 0) or 0
            prompt_tokens = uncached_in + cache_read + cache_write
            total_tokens = prompt_tokens + completion_tokens
            reasoning_tokens = 0
            fast_billed = False
            # API-equivalent cost from this turn's tokens (the CLI's
            # total_cost_usd is cumulative over the resumed session).
            cost_usd = estimate_anthropic_cost(
                served_by if served_by in ANTHROPIC_MODEL_SPECS else model,
                uncached_in, cache_read, cache_write, completion_tokens,
            )
            call_total_tokens += total_tokens
            call_prompt_tokens += prompt_tokens
            call_completion_tokens += completion_tokens
            stop_reason = resp_data.get("stop_reason")
        else:
            try:
                if betas:
                    stream_ctx = client.beta.messages.stream(betas=betas, **request)
                else:
                    stream_ctx = client.messages.stream(**request)
                with stream_ctx as stream:
                    message = stream.get_final_message()
            except anthropic.APITimeoutError as e:
                print(f"[Anthropic Error] Request timed out after SDK retries: {e}")
                return None
            except anthropic.AuthenticationError as e:
                print(f"[Anthropic Error] Invalid or unauthorized API key ({e.message}). Check ANTHROPIC_API_KEY.")
                raise
            except anthropic.APIStatusError as e:
                print(f"[Anthropic Error] HTTP {e.status_code}: {e.message} (request id: {getattr(e, 'request_id', None)})")
                raise
            except anthropic.APIConnectionError as e:
                print(f"[Anthropic Error] Could not connect to the Anthropic API: {e}")
                raise
            elapsed = time.time() - t0

            resp_data = message.model_dump(mode="json", by_alias=True, exclude_none=True)
            if reasoning_trace_logger is not None:
                reasoning_trace_logger.log_response(resp_data, "anthropic", model, event_idx, attempt + 1)
            content = "".join(b.text for b in message.content if b.type == "text").strip()
            assistant_blocks = resp_data.get("content", [])

            usage = message.usage
            rows = _anthropic_usage_breakdown(usage, model)
            fast_billed = getattr(usage, "speed", None) == "fast"
            uncached_in = sum(r[1] for r in rows)
            cache_read = sum(r[2] for r in rows)
            cache_write = sum(r[3] for r in rows)
            completion_tokens = sum(r[4] for r in rows)
            prompt_tokens = uncached_in + cache_read + cache_write
            total_tokens = prompt_tokens + completion_tokens
            out_details = getattr(usage, "output_tokens_details", None)
            reasoning_tokens = (getattr(out_details, "thinking_tokens", 0) or 0) if out_details else 0
            cost_usd = sum(
                estimate_anthropic_cost(m, i, cr, cw, o, fast=fast_billed) for m, i, cr, cw, o in rows
            )
            call_total_tokens += total_tokens
            call_prompt_tokens += prompt_tokens
            call_completion_tokens += completion_tokens

            served_by = getattr(message, "model", model)
            if served_by and served_by != model:
                print(f"[Anthropic] {model} declined; response served by fallback model {served_by}.")

            stop_reason = message.stop_reason
        refused = stop_reason == "refusal"
        truncated = stop_reason == "max_tokens"

        parsed = None
        limit_violation = None
        clearance_violation = None
        format_violation = None
        sample_disp = None
        if not refused:
            try:
                parsed = (response_parser or parse_llm_response)(
                    content, num_objects=num_objects, prompt_type=prompt_type
                )
            except ValueError as error:
                format_violation = str(error)
        if parsed is None and not refused and "null" in content.lower():
            print(f"[{tag} Warning] Attempt {attempt + 1}: LLM output contains null. Finite numeric coordinates are required.")
            format_violation = (
                "Do NOT return null. You are provided with the complete geometry and bounds to select a valid, "
                "collision-free candidate. Return finite numeric coordinates [x, y, z] for all fields."
            )
        if parsed is not None:
            sample_xy = parsed["sample_xy"]
            sample_z = parsed.get("sample_z")
            if prompt_type in SPATIAL_PROMPT_TYPES:
                if sample_z is None:
                    print(
                        f"[{tag} Warning] Attempt {attempt + 1}: "
                        f"{prompt_type} sample requires 3D coordinates "
                        "[x, y, z], but only 2D was returned."
                    )
                    parsed = None
                    format_violation = "Sample location must be 3D [x, y, z] including height z coordinate."
                else:
                    sample_xyz = [sample_xy[0], sample_xy[1], sample_z]
            else:
                sample_xyz = [sample_xy[0], sample_xy[1], sample_z if sample_z is not None else z_height]

            if parsed is not None:
                sample_xyz = parsed.get("samples_xyz", sample_xyz)
                sample_disp = sample_xyz if sample_z is not None else sample_xy
                is_valid_limits, limit_violation = validate_sample_limits(
                    sample_xyz,
                    workspace_limits=workspace_limits,
                    robot_radius_limits=robot_radius_limits,
                )
                if not is_valid_limits:
                    print(f"[{tag} Warning] Attempt {attempt + 1}: Sample {sample_disp} violates workspace limits: {limit_violation}")
                    parsed = None
                elif object_meshes or env_meshes:
                    is_valid_clearance, clearance_violation, min_d = validate_sample_clearance(
                        sample_xyz,
                        object_poses=object_poses,
                        object_meshes=object_meshes,
                        env_meshes=env_meshes,
                        min_clearance=min_sample_clearance,
                    )
                    if not is_valid_clearance:
                        print(f"[{tag} Warning] Attempt {attempt + 1}: Sample {sample_disp} violates clearance: {clearance_violation}")
                        parsed = None
                    else:
                        print(f"[Clearance] Sample {sample_disp} satisfies clearance (closest surface: {min_d:.4f}m >= {min_sample_clearance:.4f}m)")

        success = parsed is not None
        tier_label = "fast" if fast_billed else "standard"
        if token_logger is not None:
            token_logger.log_attempt(
                event_idx=event_idx,
                attempt=attempt + 1,
                provider="google" if use_agy else "anthropic",
                model=model,
                reasoning_effort=effort_label,
                prompt_tokens=prompt_tokens,
                completion_tokens=completion_tokens,
                reasoning_tokens=reasoning_tokens,
                total_tokens=total_tokens,
                wall_time_sec=elapsed,
                success=success,
                cached_tokens=cache_read,
                service_tier=tier_label,
                cache_write_tokens=cache_write,
                cost_usd=cost_usd,
            )
        else:
            tok_speed = f"{completion_tokens / elapsed:.1f} tok/s" if elapsed > 0 and completion_tokens > 0 else "N/A"
            print(f"\n[Token Log] Attempt {attempt + 1} took {elapsed:.2f}s (wall-clock, {tier_label}):")
            print(f"  - Prompt Tokens:       {prompt_tokens:,} (cache read: {cache_read:,}, cache write: {cache_write:,})")
            print(f"  - Completion Tokens:   {completion_tokens:,} @ {tok_speed}")
            print(f"  - Total Tokens:        {total_tokens:,} | Cost: ${cost_usd:.5f}")

        print("--------------------------------------------------")
        print(f"[{tag}] Response Content:")
        print("--------------------------------------------------")
        print(content)
        print("--------------------------------------------------")

        if refused:
            details = getattr(message, "stop_details", None)
            category = getattr(details, "category", None) if details else None
            print(f"[{tag} Error] Request declined by safety classifiers (stop_reason=refusal, category={category}). "
                  "Not reprompting; the same request would be declined again.")
            return None

        if parsed is not None:
            t_total_prompt = time.time() - t_query_total
            print(f"[Timing] Total prompt time: {t_total_prompt:.2f}s (verified valid output on attempt {attempt + 1})")
            print(f"[{tag}] Successfully verified output format, workspace limits, and object clearance!")
            turn_messages.append({"role": "assistant", "content": assistant_blocks})
            parsed["updated_history"] = turn_messages
            # Stateless API: context lives in updated_history. CLI: the session holds it.
            parsed["response_id"] = current_session if use_cli else None
            parsed["context_tokens"] = total_tokens
            parsed["call_total_tokens"] = call_total_tokens
            parsed["call_prompt_tokens"] = call_prompt_tokens
            parsed["call_completion_tokens"] = call_completion_tokens
            parsed["active_prompt_tokens"] = prompt_tokens
            parsed["token_usage"] = {
                "prompt_tokens": prompt_tokens,
                "cached_tokens": cache_read,
                "cache_write_tokens": cache_write,
                "completion_tokens": completion_tokens,
                "reasoning_tokens": reasoning_tokens,
                "total_tokens": total_tokens,
                "call_total_tokens": call_total_tokens,
                "service_tier": tier_label,
                "wall_time_sec": elapsed,
                "cost_usd": cost_usd,
            }
            return parsed

        if truncated:
            print(f"[{tag} Error] Response hit max_tokens={max_tokens} before a parseable answer "
                  "(thinking counts toward max_tokens). Raise --max-tokens or lower --reasoning-effort.")
            return None

        if attempt < max_reprompts:
            if clearance_violation and state_from_images_only:
                print(f"[{tag}] Rejecting sample locally and resampling without state-derived feedback.")
                retry_without_state_feedback = True
                continue
            sample_fmt = "[x, y, z]" if prompt_type in SPATIAL_PROMPT_TYPES else "[x, y]"
            disp = sample_disp if sample_disp else "sample"
            if prompt_type == "jacktoy":
                format_template_str = (
                    "sample location: [x, y, z]\n"
                    "jack goal orientation: [w, x, y, z]\n"
                    "jack goal position: [x, y, z]"
                )
                num_lines_str = "3 lines"
            else:
                lines = [f"sample location: {sample_fmt}"]
                for i in range(num_objects):
                    lines.append(f"object {i} goal orientation: [w{i}, x{i}, y{i}, z{i}]")
                    lines.append(f"object {i} goal position: [x{i}, y{i}, z{i}]")
                format_template_str = "\n".join(lines)
                num_lines_str = f"{1 + 2 * num_objects} lines"
            if response_format:
                format_template_str = response_format
                num_lines_str = "requested sample, subgoals, and trajectory JSON"

            if clearance_violation:
                print(f"[{tag}] Rejecting attempt {attempt + 1} due to surface clearance violation. Reprompting with constraint reminder...")
                last_reprompt_feedback = (
                    f"[IMPORTANT CORRECTION]: Previous proposed sample location {disp} was REJECTED because it is too close to a surface:\n"
                    f"  - {clearance_violation}\n"
                    f"The end-effector sample MUST have at least {min_sample_clearance:.3g}m ({min_sample_clearance * 1000:.1f}mm) clearance away from ALL object and ramp surfaces, "
                    f"measured from the center of the spherical end-effector.\n"
                    f"Please choose a different sample location {sample_fmt} that maintains at least {min_sample_clearance:.3g}m clearance from every surface."
                )
            elif limit_violation:
                print(f"[{tag}] Rejecting attempt {attempt + 1} due to workspace limit violation. Reprompting with constraint reminder...")
                last_reprompt_feedback = (
                    f"[IMPORTANT CORRECTION]: Previous proposed sample location {disp} was REJECTED because it violated workspace limits:\n"
                    f"  - {limit_violation}\n"
                    f"Please choose a different sample location {sample_fmt} that strictly obeys all workspace and radius limits:\n"
                    f"{format_limits_summary(workspace_limits, robot_radius_limits)}"
                )
            elif format_violation:
                print(f"[{tag}] Rejecting attempt {attempt + 1} due to format error: {format_violation}. Retrying with format correction...")
                last_reprompt_feedback = (
                    f"[IMPORTANT FORMAT REMINDER]: {format_violation}\n"
                    f"Output ONLY the {num_lines_str} in the exact format required:\n"
                    f"{format_template_str}\n"
                    f"with no markdown, explanations, or commentary."
                )
            else:
                print(f"[{tag}] Output did not match required format. Retrying with format correction...")
                last_reprompt_feedback = (
                    f"[IMPORTANT FORMAT REMINDER]: Previous attempt failed to parse.\n"
                    f"Output ONLY the {num_lines_str} in the exact format required:\n"
                    f"{format_template_str}\n"
                    f"with no markdown, explanations, or commentary."
                )
        else:
            if clearance_violation:
                print(f"[{tag} Error] Exceeded max reprompts ({max_reprompts}). Last attempt rejected due to object clearance: {clearance_violation}")
            elif limit_violation:
                print(f"[{tag} Error] Exceeded max reprompts ({max_reprompts}). Last attempt rejected due to workspace limits: {limit_violation}")
            elif format_violation:
                print(f"[{tag} Error] Exceeded max reprompts ({max_reprompts}). Last attempt rejected due to format error: {format_violation}")
            else:
                print(f"[{tag} Error] Exceeded max reprompts ({max_reprompts}). Output did not match required format.")
            return None

    return None


def query_anthropic_with_reprompt(*args, **kwargs):
    """Anthropic (API or Claude CLI); see _query_messages_with_reprompt."""
    return _query_messages_with_reprompt(*args, **kwargs)


def query_google_with_reprompt(*, session_id=None, **kwargs):
    """Google Gemini through the Antigravity CLI (agy); see _query_messages_with_reprompt.

    Takes the same keyword arguments as query_anthropic_with_reprompt (no
    client). agy continues a conversation in place, so the conversation is
    snapshotted first and rolled back if the query fails: like the Claude CLI
    path, a failed query leaves session_id's context unchanged. Rejected
    attempts that are followed by a valid one stay in the context, as in the
    Claude CLI path.
    """
    for api_only in ("client", "fallbacks", "backend"):
        kwargs.pop(api_only, None)
    snapshot = agy_snapshot_conversation(session_id)
    result = None
    try:
        result = _query_messages_with_reprompt(
            None, session_id=session_id, backend="agy", agy_snapshot=snapshot, **kwargs)
        return result
    finally:
        if result is None:
            agy_restore_conversation(snapshot)
        agy_discard_snapshot(snapshot)


def query_ollama_with_reprompt(
    ollama_url,
    model,
    system_context,
    user_prompt,
    conversation_history=None,
    num_objects=2,
    max_reprompts=2,
    num_ctx=None,
    num_gpu=None,
    max_tokens=DEFAULT_OUTPUT_TOKENS,
    event_idx=1,
    token_logger=None,
    workspace_limits=None,
    robot_radius_limits=None,
    z_height=0.002,
    include_obj=True,
    object_poses=None,
    object_meshes=None,
    env_meshes=None,
    min_sample_clearance=0.03,
    prompt_type="anything",
    state_from_images_only=False,
    response_parser=None,
    response_format=None,
    reasoning_trace_logger=None,
):
    """Queries Ollama chat API, retaining multi-turn context and reprompting if needed."""
    object_poses = copy.deepcopy(object_poses)
    user_prompt = with_output_token_budget(user_prompt, max_tokens)
    endpoint = f"{ollama_url.rstrip('/')}/api/chat"

    t_query_total = time.time()
    last_reprompt_feedback = ""
    call_total_tokens = 0
    call_prompt_tokens = 0
    call_completion_tokens = 0

    turn_messages = list(conversation_history) if conversation_history else []
    if len(turn_messages) == 0:
        turn_messages.append({"role": "system", "content": system_context})
    retry_without_state_feedback = False

    for attempt in range(max_reprompts + 1):
        is_state_private_retry = retry_without_state_feedback
        retry_without_state_feedback = False
        if attempt == 0:
            turn_messages.append({"role": "user", "content": user_prompt})
        elif not is_state_private_retry:
            last_reprompt_feedback = with_output_token_budget(
                last_reprompt_feedback, max_tokens)
            turn_messages.append({"role": "assistant", "content": content})
            turn_messages.append({"role": "user", "content": last_reprompt_feedback})

        options = {}
        if num_ctx is not None:
            options["num_ctx"] = num_ctx
        if num_gpu is not None:
            options["num_gpu"] = num_gpu
        if max_tokens is not None and max_tokens > 0:
            options["num_predict"] = max_tokens

        payload = {
            "model": model,
            "messages": turn_messages,
            "stream": False,
            "options": options,
        }

        gpu_info = f", num_gpu={num_gpu}" if num_gpu is not None else ", GPU: auto"
        ctx_info = f", context={len(turn_messages)} msgs"
        obj_info = ", obj_geom=yes" if include_obj else ", obj_geom=no"
        print(f"\n[Ollama] Sending request to {model} (attempt {attempt + 1}/{max_reprompts + 1}{ctx_info}{obj_info}, num_ctx={num_ctx}{gpu_info})...")
        t0 = time.time()

        req = urllib.request.Request(
            endpoint,
            data=json.dumps(payload).encode("utf-8"),
            headers={"Content-Type": "application/json"},
        )

        try:
            with urllib.request.urlopen(req, timeout=300) as resp:
                resp_data = json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as e:
            err_body = e.read().decode("utf-8", errors="ignore")
            print(f"[Ollama Error] HTTP Error {e.code} ({e.reason}): {err_body}")
            if ("cudaMalloc failed" in err_body or "out of memory" in err_body or "unable to allocate CUDA" in err_body) and ("num_gpu" in options):
                print("[Ollama] CUDA out of memory with forced num_gpu. Falling back to automatic layer offload...")
                del options["num_gpu"]
                req = urllib.request.Request(
                    endpoint,
                    data=json.dumps(payload).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                )
                with urllib.request.urlopen(req, timeout=300) as resp:
                    resp_data = json.loads(resp.read().decode("utf-8"))
            else:
                raise
        except urllib.error.URLError as e:
            print(f"[Ollama Error] Could not connect to Ollama at {endpoint}: {e}")
            raise

        elapsed = time.time() - t0
        if reasoning_trace_logger is not None:
            reasoning_trace_logger.log_response(resp_data, "ollama", model, event_idx, attempt + 1)
        content = resp_data.get("message", {}).get("content", "").strip()

        # Extract timing and token metrics from Ollama response
        prompt_tokens = resp_data.get("prompt_eval_count", 0)
        completion_tokens = resp_data.get("eval_count", 0)
        total_tokens = prompt_tokens + completion_tokens
        call_total_tokens += total_tokens
        call_prompt_tokens += prompt_tokens
        call_completion_tokens += completion_tokens
        reasoning_tokens = 0
        total_dur = resp_data.get("total_duration", 0) / 1e9
        load_dur = resp_data.get("load_duration", 0) / 1e9
        prompt_eval_dur = resp_data.get("prompt_eval_duration", 0) / 1e9
        eval_dur = resp_data.get("eval_duration", 0) / 1e9

        parser_error = None
        try:
            parsed = (response_parser or parse_llm_response)(
                content, num_objects=num_objects, prompt_type=prompt_type
            )
        except ValueError as error:
            parsed = None
            parser_error = str(error)
        limit_violation = None
        clearance_violation = None
        format_violation = parser_error
        sample_disp = None
        if parsed is None and "null" in content.lower():
            print(f"[Ollama Warning] Attempt {attempt + 1}: LLM output contains null. Finite numeric coordinates are required.")
            format_violation = (
                "Do NOT return null. You are provided with the complete geometry and bounds to select a valid, "
                "collision-free candidate. Return finite numeric coordinates [x, y, z] for all fields."
            )
        if parsed is not None:
            sample_xy = parsed["sample_xy"]
            sample_z = parsed.get("sample_z")
            if prompt_type in SPATIAL_PROMPT_TYPES:
                if sample_z is None:
                    print(
                        f"[Ollama Warning] Attempt {attempt + 1}: "
                        f"{prompt_type} sample requires 3D coordinates "
                        "[x, y, z], but only 2D was returned."
                    )
                    parsed = None
                    format_violation = "Sample location must be 3D [x, y, z] including height z coordinate."
                else:
                    sample_xyz = [sample_xy[0], sample_xy[1], sample_z]
            else:
                sample_xyz = [sample_xy[0], sample_xy[1], sample_z if sample_z is not None else z_height]

            if parsed is not None:
                sample_xyz = parsed.get("samples_xyz", sample_xyz)
                sample_disp = sample_xyz if sample_z is not None else sample_xy
                is_valid_limits, limit_violation = validate_sample_limits(
                    sample_xyz,
                    workspace_limits=workspace_limits,
                    robot_radius_limits=robot_radius_limits,
                )
                if not is_valid_limits:
                    print(f"[Ollama Warning] Attempt {attempt + 1}: Sample {sample_disp} violates workspace limits: {limit_violation}")
                    parsed = None
                elif object_meshes or env_meshes:
                    is_valid_clearance, clearance_violation, min_d = validate_sample_clearance(
                        sample_xyz,
                        object_poses=object_poses,
                        object_meshes=object_meshes,
                        env_meshes=env_meshes,
                        min_clearance=min_sample_clearance,
                    )
                    if not is_valid_clearance:
                        print(f"[Ollama Warning] Attempt {attempt + 1}: Sample {sample_disp} violates clearance: {clearance_violation}")
                        parsed = None
                    else:
                        print(f"[Clearance] Sample {sample_disp} satisfies clearance (closest surface: {min_d:.4f}m >= {min_sample_clearance:.4f}m)")

        success = parsed is not None

        if token_logger is not None:
            token_logger.log_attempt(
                event_idx=event_idx,
                attempt=attempt + 1,
                provider="ollama",
                model=model,
                reasoning_effort="none",
                prompt_tokens=prompt_tokens,
                completion_tokens=completion_tokens,
                reasoning_tokens=reasoning_tokens,
                total_tokens=total_tokens,
                wall_time_sec=elapsed,
                success=success,
                cached_tokens=0,
                service_tier="local",
            )
        else:
            prompt_speed = f"{prompt_tokens / prompt_eval_dur:.1f} tok/s" if prompt_eval_dur > 0 else "N/A"
            eval_speed = f"{completion_tokens / eval_dur:.1f} tok/s" if eval_dur > 0 else "N/A"
            print(f"\n[Token Log] Attempt {attempt + 1} Prompt & Generation took {elapsed:.2f}s (wall-clock):")
            print(f"  - Prompt Evaluation:   {prompt_eval_dur:.2f}s ({prompt_tokens:,} tokens @ {prompt_speed})")
            print(f"  - Response Generation: {eval_dur:.2f}s ({completion_tokens:,} tokens @ {eval_speed})")
            print(f"  - Total Tokens:        {total_tokens:,}")

        print("--------------------------------------------------")
        print("[Ollama] Response Content:")
        print("--------------------------------------------------")
        print(content)
        print("--------------------------------------------------")

        if parsed is not None:
            t_total_prompt = time.time() - t_query_total
            print(f"[Timing] Total prompt time: {t_total_prompt:.2f}s (verified valid output on attempt {attempt + 1})")
            print("[Ollama] Successfully verified output format, workspace limits, and object clearance!")
            turn_messages.append({"role": "assistant", "content": content})
            parsed["updated_history"] = turn_messages
            parsed["context_tokens"] = total_tokens
            parsed["call_total_tokens"] = call_total_tokens
            parsed["call_prompt_tokens"] = call_prompt_tokens
            parsed["call_completion_tokens"] = call_completion_tokens
            parsed["active_prompt_tokens"] = prompt_tokens
            parsed["token_usage"] = {
                "prompt_tokens": prompt_tokens,
                "cached_tokens": 0,
                "completion_tokens": completion_tokens,
                "reasoning_tokens": reasoning_tokens,
                "total_tokens": total_tokens,
                "call_total_tokens": call_total_tokens,
                "service_tier": "local",
                "wall_time_sec": elapsed,
            }
            return parsed

        if attempt < max_reprompts:
            if clearance_violation and state_from_images_only:
                print(
                    "[Ollama] Rejecting sample locally and resampling without "
                    "state-derived feedback."
                )
                retry_without_state_feedback = True
                continue
            sample_fmt = (
                "[x, y, z]"
                if prompt_type in SPATIAL_PROMPT_TYPES
                else "[x, y]"
            )
            disp = sample_disp if sample_disp else "sample"
            if prompt_type == "jacktoy":
                format_template_str = (
                    "sample location: [x, y, z]\n"
                    "jack goal orientation: [w, x, y, z]\n"
                    "jack goal position: [x, y, z]"
                )
                num_lines_str = "3 lines"
            else:
                lines = [f"sample location: {sample_fmt}"]
                for i in range(num_objects):
                    lines.append(f"object {i} goal orientation: [w{i}, x{i}, y{i}, z{i}]")
                    lines.append(f"object {i} goal position: [x{i}, y{i}, z{i}]")
                format_template_str = "\n".join(lines)
                num_lines_str = f"{1 + 2 * num_objects} lines"
            if response_format:
                format_template_str = response_format
                num_lines_str = "requested sample, subgoals, and trajectory JSON"

            if clearance_violation:
                print(f"[Ollama] Rejecting attempt {attempt + 1} due to surface clearance violation. Reprompting with constraint reminder...")
                last_reprompt_feedback = (
                    f"[IMPORTANT CORRECTION]: Previous proposed sample location {disp} was REJECTED because it is too close to a surface:\n"
                    f"  - {clearance_violation}\n"
                    f"The end-effector sample MUST have at least {min_sample_clearance:.3g}m ({min_sample_clearance * 1000:.1f}mm) clearance away from ALL object and ramp surfaces, "
                    f"measured from the center of the spherical end-effector.\n"
                    f"Please choose a different sample location {sample_fmt} that maintains at least {min_sample_clearance:.3g}m clearance from every surface."
                )
            elif limit_violation:
                print(f"[Ollama] Rejecting attempt {attempt + 1} due to workspace limit violation. Reprompting with constraint reminder...")
                last_reprompt_feedback = (
                    f"[IMPORTANT CORRECTION]: Previous proposed sample location {disp} was REJECTED because it violated workspace limits:\n"
                    f"  - {limit_violation}\n"
                    f"Please choose a different sample location {sample_fmt} that strictly obeys all workspace and radius limits:\n"
                    f"{format_limits_summary(workspace_limits, robot_radius_limits)}"
                )
            elif format_violation:
                print(f"[Ollama] Rejecting attempt {attempt + 1} due to format error: {format_violation}. Retrying with format correction...")
                last_reprompt_feedback = (
                    f"[IMPORTANT FORMAT REMINDER]: {format_violation}\n"
                    f"Output ONLY the {num_lines_str} in the exact format required:\n"
                    f"{format_template_str}\n"
                    f"with no markdown, explanations, or commentary."
                )
            else:
                print(f"[Ollama] Output did not match required format. Retrying with format correction...")
                last_reprompt_feedback = (
                    f"[IMPORTANT FORMAT REMINDER]: Previous attempt failed to parse.\n"
                    f"Output ONLY the {num_lines_str} in the exact format required:\n"
                    f"{format_template_str}\n"
                    f"with no markdown, explanations, or commentary."
                )
        else:
            if clearance_violation:
                print(f"[Ollama Error] Exceeded max reprompts ({max_reprompts}). Last attempt rejected due to object clearance: {clearance_violation}")
            elif limit_violation:
                print(f"[Ollama Error] Exceeded max reprompts ({max_reprompts}). Last attempt rejected due to workspace limits: {limit_violation}")
            elif format_violation:
                print(f"[Ollama Error] Exceeded max reprompts ({max_reprompts}). Last attempt rejected due to format error: {format_violation}")
            else:
                print(f"[Ollama Error] Exceeded max reprompts ({max_reprompts}). Output did not match required format.")
            return None

    return None
