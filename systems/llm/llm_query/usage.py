"""Log response reasoning, token usage, and estimated costs."""

import csv
import os.path as op
import os
import re
import threading
import time

from .models import estimate_prompt_cost
from .transport import extract_response_content


class TokenLogger:
    """Tracks and logs per-prompt and session-cumulative token usage and dollar costs to console and CSV."""

    def __init__(self, log_file=None):
        self.log_file = log_file if log_file else None
        self.session_prompt_tokens = 0
        self.session_cached_tokens = 0
        self.session_completion_tokens = 0
        self.session_reasoning_tokens = 0
        self.session_total_tokens = 0
        self.session_cost_usd = 0.0
        self.query_count = 0
        self._lock = threading.Lock()

        if self.log_file:
            log_dir = op.dirname(self.log_file)
            if log_dir and not op.exists(log_dir):
                os.makedirs(log_dir, exist_ok=True)
            if not op.exists(self.log_file) or os.path.getsize(self.log_file) == 0:
                try:
                    with open(self.log_file, "w", newline="") as f:
                        writer = csv.writer(f)
                        writer.writerow([
                            "timestamp", "event_index", "attempt", "provider", "model",
                            "service_tier", "reasoning_effort", "prompt_tokens", "cached_tokens",
                            "completion_tokens", "reasoning_tokens", "total_tokens",
                            "wall_time_sec", "cost_usd", "success"
                        ])
                except Exception as e:
                    print(f"[TokenLogger Warning] Could not initialize CSV file {self.log_file}: {e}")

    def log_attempt(
        self,
        event_idx,
        attempt,
        provider,
        model,
        reasoning_effort,
        prompt_tokens,
        completion_tokens,
        reasoning_tokens,
        total_tokens,
        wall_time_sec,
        success,
        cached_tokens=0,
        service_tier="standard",
        cache_write_tokens=0,
        cost_usd=None,
    ):
        """Logs one attempt. cost_usd overrides the table estimate (Anthropic
        fallbacks can bill several models in one attempt)."""
        with self._lock:
            self.query_count += 1
            self.session_prompt_tokens += prompt_tokens
            self.session_cached_tokens += cached_tokens
            self.session_completion_tokens += completion_tokens
            self.session_reasoning_tokens += reasoning_tokens
            self.session_total_tokens += total_tokens

            if cost_usd is None:
                cost_usd = estimate_prompt_cost(
                    provider, model, prompt_tokens, completion_tokens,
                    cached_tokens=cached_tokens, service_tier=service_tier,
                    cache_write_tokens=cache_write_tokens,
                )
            self.session_cost_usd += cost_usd

            tok_speed = f"{completion_tokens / wall_time_sec:.1f} tok/s" if wall_time_sec > 0 and completion_tokens > 0 else "N/A"
            reason_info = f" (Reasoning: {reasoning_tokens:,})" if reasoning_tokens > 0 else ""
            cached_info = f" (Cached: {cached_tokens:,}, Uncached: {max(0, prompt_tokens - cached_tokens):,})" if cached_tokens > 0 else ""
            if cache_write_tokens > 0:
                cached_info += f" (Cache writes: {cache_write_tokens:,})"
            tier_info = f" | Tier: {service_tier}" if service_tier else ""
            cost_str = f"${cost_usd:.5f}" if cost_usd > 0 else "Free / Local"
            session_cost_str = f" (${self.session_cost_usd:.4f} total)" if self.session_cost_usd > 0 else ""

            print("-" * 60)
            print(f"[Token Log] Event #{event_idx} | Attempt {attempt} ({provider.upper()}: {model}{tier_info}):")
            print(f"  - Prompt Tokens:       {prompt_tokens:,}{cached_info}")
            print(f"  - Completion Tokens:   {completion_tokens:,}{reason_info} @ {tok_speed}")
            print(f"  - Attempt Total:       {total_tokens:,} tokens in {wall_time_sec:.2f}s | Cost: {cost_str}")
            cached_session_info = f" [{self.session_cached_tokens:,} cached]" if self.session_cached_tokens > 0 else ""
            print(f"  - Cumulative Session:  {self.session_total_tokens:,} tokens{session_cost_str} "
                  f"({self.session_prompt_tokens:,} prompt{cached_session_info}, {self.session_completion_tokens:,} completion "
                  f"across {self.query_count} query attempt(s))")
            print("-" * 60)

            if self.log_file:
                try:
                    now_str = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime())
                    with open(self.log_file, "a", newline="") as f:
                        writer = csv.writer(f)
                        writer.writerow([
                            now_str, event_idx, attempt, provider, model,
                            service_tier, reasoning_effort, prompt_tokens, cached_tokens,
                            completion_tokens, reasoning_tokens, total_tokens,
                            f"{wall_time_sec:.3f}", f"{cost_usd:.6f}", success
                        ])
                except Exception as e:
                    print(f"[TokenLogger Warning] Failed to write to {self.log_file}: {e}")

            return cost_usd


def extract_reasoning_trace(resp_data):
    """Extract only provider-exposed reasoning text, never encrypted reasoning."""
    texts = []

    def add(text):
        if isinstance(text, str) and text.strip() and text.strip() not in texts:
            texts.append(text.strip())

    if resp_data.get("type") == "message" and isinstance(resp_data.get("content"), list):
        # Anthropic Messages API: summarized thinking blocks.
        for block in resp_data["content"]:
            if isinstance(block, dict) and block.get("type") == "thinking":
                add(block.get("thinking"))
    for item in resp_data.get("output", []) or []:
        if isinstance(item, dict) and item.get("type") == "reasoning":
            for part in (item.get("summary", []) or []) + (item.get("content", []) or []):
                if isinstance(part, dict):
                    add(part.get("text"))
    messages = [resp_data.get("message", {})]
    messages.extend(choice.get("message", {}) for choice in resp_data.get("choices", []) or [])
    for message in messages:
        for key in ("thinking", "reasoning_content", "reasoning"):
            add(message.get(key))
        content = message.get("content", "")
        if isinstance(content, str):
            for trace in re.findall(r"<think>(.*?)</think>", content, flags=re.DOTALL):
                add(trace)
    for trace in re.findall(r"<think>(.*?)</think>", extract_response_content(resp_data), flags=re.DOTALL):
        add(trace)
    return "\n\n".join(texts)


class ReasoningTraceLogger:
    """Append every response attempt to a text file cleared at script startup."""

    def __init__(self, filename):
        self.filename = filename
        self._lock = threading.Lock()
        with open(filename, "w", encoding="utf-8"):
            pass

    def log_response(self, resp_data, provider, model, event_idx, attempt):
        trace = extract_reasoning_trace(resp_data)
        content = extract_response_content(resp_data)
        if provider == "ollama":
            content = resp_data.get("message", {}).get("content", "")
        timestamp = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime())
        with self._lock, open(self.filename, "a", encoding="utf-8") as stream:
            stream.write(f"{'=' * 60}\n{timestamp} | {provider} | {model} | Event {event_idx} | Attempt {attempt}\n")
            stream.write(f"Response ID: {resp_data.get('id', 'N/A')}\n\n")
            if provider == "openai":
                stream.write("Reasoning summary (OpenAI does not expose raw internal reasoning):\n")
            elif provider == "anthropic":
                stream.write("Reasoning summary (Anthropic returns summarized thinking, not the raw chain of thought):\n")
            else:
                stream.write("Reasoning (provider-exposed text):\n")
            stream.write((trace or "[No reasoning text or summary returned by the provider.]") + "\n\n")
            stream.write("Model response:\n" + content + "\n\n")
