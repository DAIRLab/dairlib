#!/usr/bin/env python3
"""Benchmark and timing test script for querying LLM models.

Queries specified models (e.g., GPT-6.1 sol, GPT-6-Luna, GPT-5-Luna, GPT-5.6-Luna)
across three target prompts:
  1. " Output the string 'yes' "
  2. Dummy JSON file of 20 states (dimension 25) with a decision on whether to stop the controller
  3. Content of model_prompt_base.txt

Measures:
  - Latency (mean, median, std dev, min, max, p90, p95)
  - Token counts (prompt, completion, reasoning)
  - Generation speed (tokens/sec)
  - Estimated API cost (USD)
  - Success / failure rate and error categorization
"""

import argparse
import csv
import json
import math
import os
import os.path as op
import re
import sys
import time
import urllib.error
import urllib.request
from typing import Any, Dict, List, Optional, Tuple

# Base repository paths
SCRIPT_DIR = op.abspath(op.dirname(__file__))
DAIRLIB_DIR = op.abspath(op.join(SCRIPT_DIR, "..", ".."))

# Default models requested by the user
DEFAULT_MODELS = [
    "gpt-6.1-sol",
    "gpt-6-luna",
    "gpt-5-luna",
    "gpt-5.6-luna",
]

# Model remapping dictionary for known account permissions / model availability
MODEL_FALLBACK_MAP = {
    "gpt-6.1-sol": "gpt-6-sol",  # if 403 Forbidden
    "gpt-6.1": "gpt-6-sol",
    "gpt-5-luna": "gpt-5.6-luna",  # if 404 Not Found
}

# Pricing table ($ per 1M tokens) matching query_LLM.py
MODEL_PRICING = {
    "gpt-6.1-sol": {"standard": (2.00, 0.20, 10.00), "fast": (4.00, 0.40, 20.00)},
    "gpt-6-luna": {"standard": (0.10, 0.01, 0.50), "fast": (0.20, 0.02, 1.00)},
    "gpt-6-sol": {"standard": (2.00, 0.20, 10.00), "fast": (4.00, 0.40, 20.00)},
    "gpt-6-astra": {"standard": (10.00, 1.00, 50.00), "fast": (20.00, 2.00, 100.00)},
    "gpt-5.6-luna": {"standard": (0.20, 0.02, 1.20), "fast": (0.40, 0.04, 2.40)},
    "gpt-5.6-terra": {"standard": (2.00, 0.20, 12.00), "fast": (4.00, 0.40, 24.00)},
    "gpt-5.6-sol": {"standard": (4.00, 0.40, 20.00), "fast": (8.00, 0.80, 40.00)},
}


# ==============================================================================
# Helper Functions: Key Resolution & Environment Loading
# ==============================================================================

def load_env_file(filepath: Optional[str] = None) -> None:
    """Loads environment variables from a .env file if available."""
    candidates = [
        filepath,
        op.join(DAIRLIB_DIR, ".env"),
        op.join(SCRIPT_DIR, ".env"),
    ]
    for cfile in candidates:
        if cfile and op.exists(cfile):
            try:
                with open(cfile, "r") as f:
                    for line in f:
                        line = line.strip()
                        if line and not line.startswith("#") and "=" in line:
                            key, val = line.split("=", 1)
                            key = key.strip()
                            val = val.strip().strip("'\"")
                            if key and key not in os.environ:
                                os.environ[key] = val
            except Exception:
                pass


def resolve_api_key(api_key: Optional[str] = None, api_key_file: Optional[str] = None) -> str:
    """Finds OpenAI API key from arguments, environment, or key files."""
    if api_key and api_key.strip():
        return api_key.strip()

    if api_key_file and op.exists(api_key_file):
        with open(api_key_file, "r") as f:
            k = f.read().strip()
            if k:
                return k

    load_env_file()
    env_key = os.environ.get("OPENAI_API_KEY", "").strip()
    if env_key:
        return env_key

    candidate_files = [
        op.join(DAIRLIB_DIR, ".env"),
        op.join(SCRIPT_DIR, ".env"),
        op.join(SCRIPT_DIR, "openai_key.txt"),
        op.join(DAIRLIB_DIR, "openai_key.txt"),
        op.join(DAIRLIB_DIR, ".openai_key"),
        op.expanduser("~/.openai/api_key"),
        op.expanduser("~/.config/openai/api_key"),
    ]
    for cfile in candidate_files:
        if op.exists(cfile):
            try:
                with open(cfile, "r") as f:
                    for line in f:
                        line = line.strip()
                        if line.startswith("OPENAI_API_KEY="):
                            k = line.split("=", 1)[1].strip().strip("'\"")
                            if k:
                                return k
                        elif not line.startswith("#") and "=" not in line and line:
                            return line
            except Exception:
                pass

    raise ValueError(
        "OpenAI API Key not found! Please set OPENAI_API_KEY in environment or .env, "
        "or pass --api-key <key>."
    )


def normalize_model_name(model_str: str) -> str:
    """Normalizes informal model strings into exact API model IDs."""
    if not model_str:
        return ""
    raw = model_str.strip()
    cleaned = re.sub(r"[\s_]+", "-", raw.lower())

    # Map user input variations
    if cleaned in ["gpt-6.1-sol", "gpt-6.1", "gpt6.1-sol", "gpt6.1", "gpt-6-1-sol"]:
        return "gpt-6.1-sol"
    if cleaned in ["gpt-6-luna", "gpt6-luna"]:
        return "gpt-6-luna"
    if cleaned in ["gpt-6-sol", "gpt6-sol"]:
        return "gpt-6-sol"
    if cleaned in ["gpt-5-luna", "gpt5-luna"]:
        return "gpt-5-luna"
    if cleaned in ["gpt-5.6-luna", "gpt5.6-luna", "gpt-5-6-luna"]:
        return "gpt-5.6-luna"
    if cleaned in ["gpt-5.6-terra", "gpt5.6-terra"]:
        return "gpt-5.6-terra"
    if cleaned in ["gpt-5.6-sol", "gpt5.6-sol"]:
        return "gpt-5.6-sol"
    return cleaned


def is_reasoning_model(model_name: str) -> bool:
    """Determines whether a model uses reasoning tokens."""
    m = model_name.lower()
    return any(k in m for k in ["o1", "o3", "o4", "reasoning", "luna", "gpt-6", "sol", "astra"])


def estimate_query_cost(
    model: str,
    prompt_tokens: int,
    completion_tokens: int,
    cached_tokens: int = 0,
    service_tier: str = "standard",
) -> float:
    """Calculates approximate USD cost based on token counts and service tier."""
    norm_model = normalize_model_name(model)
    tier = "fast" if service_tier and service_tier.lower() in ["fast", "priority"] else "standard"
    tier_mult = 2.0 if tier == "fast" else 1.0

    cached_tokens = max(0, min(cached_tokens, prompt_tokens))
    uncached_tokens = max(0, prompt_tokens - cached_tokens)

    for key, price_dict in MODEL_PRICING.items():
        if key in norm_model:
            in_price, cached_price, out_price = price_dict.get(tier, price_dict["standard"])
            return (uncached_tokens * in_price + cached_tokens * cached_price + completion_tokens * out_price) / 1e6

    # Default fallback rate using gpt-6-luna pricing
    in_price = 0.10 * tier_mult
    cached_price = 0.01 * tier_mult
    out_price = 0.50 * tier_mult
    return (uncached_tokens * in_price + cached_tokens * cached_price + completion_tokens * out_price) / 1e6


# ==============================================================================
# Helper Functions: Prompts & Dummy Data Generation
# ==============================================================================

def generate_dummy_states_json(
    filepath: str,
    num_states: int = 20,
    state_dim: int = 25,
) -> Dict[str, Any]:
    """Generates a dummy JSON file representing 20 robotic states of dimension 25.
    
    Structure of each 25-dim state:
      [0:3]   End-effector position (x, y, z)
      [3:7]   Target object orientation quaternion (qw, qx, qy, qz)
      [7:10]  Target object position (x, y, z)
      [10:13] End-effector linear velocity (vx, vy, vz)
      [13:16] Object angular velocity (wx, wy, wz)
      [16:19] Object linear velocity (vx, vy, vz)
      [19:22] Contact normal force estimates (fx, fy, fz)
      [22:25] Goal tracking errors (err_x, err_y, err_dist)
    """
    assert state_dim == 25, f"Expected state dimension 25, got {state_dim}"
    assert num_states == 20, f"Expected 20 states, got {num_states}"

    states = []
    # Simulate a realistic contact pushing scenario over 20 discrete time steps
    for t in range(num_states):
        # Progressively pushing object towards goal [0.60, 0.0, 0.02]
        ee_pos = [
            round(0.40 + 0.008 * t, 4),
            round(0.015 * math.sin(0.25 * t), 4),
            0.0200,
        ]
        obj_quat = [1.0, 0.0, 0.0, 0.0]
        obj_pos = [
            round(0.46 + 0.007 * t, 4),
            round(0.010 * math.sin(0.25 * t), 4),
            0.0200,
        ]
        ee_vel = [round(0.04 + 0.001 * t, 4), round(0.005 * math.cos(0.25 * t), 4), 0.0]
        obj_ang_vel = [0.0, 0.0, round(0.005 * math.sin(0.1 * t), 4)]
        obj_lin_vel = [round(0.035 + 0.001 * t, 4), round(0.004 * math.cos(0.25 * t), 4), 0.0]
        contact_force = [round(1.5 + 0.1 * math.sin(0.5 * t), 3), round(0.2 * math.cos(0.5 * t), 3), 0.0]
        tracking_err = [
            round(0.60 - obj_pos[0], 4),
            round(0.0 - obj_pos[1], 4),
            round(math.sqrt((0.60 - obj_pos[0]) ** 2 + (0.0 - obj_pos[1]) ** 2), 4),
        ]

        state_vector = (
            ee_pos          # 3
            + obj_quat      # 4
            + obj_pos       # 3
            + ee_vel        # 3
            + obj_ang_vel   # 3
            + obj_lin_vel   # 3
            + contact_force # 3
            + tracking_err  # 3
        )                   # Total = 25 dimensions

        states.append({
            "step": t,
            "timestamp_sec": round(t * 0.05, 3),
            "state_vector": state_vector,
            "ee_pos_xyz": ee_pos,
            "obj_pos_xyz": obj_pos,
            "tracking_error_m": tracking_err[2],
        })

    data = {
        "metadata": {
            "controller": "Sampling C3 MPC Supervisor",
            "num_states": num_states,
            "state_dimension": state_dim,
            "sampling_frequency_hz": 20.0,
            "target_goal_xyz": [0.60, 0.0, 0.02],
            "goal_tolerance_m": 0.015,
            "state_labels": [
                "ee_x", "ee_y", "ee_z",
                "obj_qw", "obj_qx", "obj_qy", "obj_qz",
                "obj_x", "obj_y", "obj_z",
                "ee_vx", "ee_vy", "ee_vz",
                "obj_wx", "obj_wy", "obj_wz",
                "obj_vx", "obj_vy", "obj_vz",
                "contact_fx", "contact_fy", "contact_fz",
                "err_x", "err_y", "err_dist"
            ],
        },
        "trajectory": states,
    }

    # Ensure parent directory exists and write JSON
    out_dir = op.dirname(filepath)
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    with open(filepath, "w") as f:
        json.dump(data, f, indent=2)

    return data


def build_prompts(
    prompt_base_path: str,
    dummy_json_path: str,
    raw_prompt_base: bool = False,
) -> Dict[str, str]:
    """Prepares the three benchmark prompts."""
    # 1. Simple short string prompt
    prompt_1 = " Output the string 'yes' "

    # 2. Controller state monitoring & stop decision prompt
    dummy_data = generate_dummy_states_json(dummy_json_path, num_states=20, state_dim=25)
    compact_json_str = json.dumps(dummy_data, indent=1)
    prompt_2 = (
        "You are an automated safety and termination supervisor for a contact-implicit MPC (C3) controller.\n"
        "Below is a JSON dataset containing 20 sequential state observations (dimension 25 each) recorded at 20 Hz:\n\n"
        f"```json\n{compact_json_str}\n```\n\n"
        "Decide whether to STOP or CONTINUE the controller based on this trajectory.\n"
        "Termination criteria:\n"
        "1. STOP if the tracking error has converged below the 0.015m goal tolerance, or if the controller is stalled/diverging.\n"
        "2. CONTINUE if steady progress towards the goal is still actively underway.\n\n"
        "Respond in the following format:\n"
        "DECISION: [STOP or CONTINUE]\n"
        "REASON: [1-2 sentences explaining your decision based on the state trajectory]"
    )

    # 3. Model prompt base content
    if not op.exists(prompt_base_path):
        raise FileNotFoundError(f"model_prompt_base.txt not found at: {prompt_base_path}")

    with open(prompt_base_path, "r") as f:
        base_text = f.read()

    if not raw_prompt_base:
        # Populate template placeholders with realistic initial poses & goals
        replacements = {
            "{object 0}": "H_shape_texture",
            "{object 1}": "N_shape_video",
            "{object 0 orientation}": "[1.0000, 0.0000, 0.0000, 0.0000]",
            "{object 0 position}": "[0.4500, 0.0500, 0.0200]",
            "{object 1 orientation}": "[1.0000, 0.0000, 0.0000, 0.0000]",
            "{object 1 position}": "[0.5500, -0.0500, 0.0200]",
            "{object 0 final orientation goal}": "[1.0000, 0.0000, 0.0000, 0.0000]",
            "{object 0 final position goal}": "[0.5500, -0.0500, 0.0200]",
            "{object 1 final orientation goal}": "[1.0000, 0.0000, 0.0000, 0.0000]",
            "{object 1 final position goal}": "[0.4500, 0.0500, 0.0200]",
        }
        for placeholder, val in replacements.items():
            base_text = base_text.replace(placeholder, val)

    prompt_3 = base_text

    return {
        "Prompt 1 (Output 'yes')": prompt_1,
        "Prompt 2 (20 States Dim 25 Stop Controller)": prompt_2,
        "Prompt 3 (model_prompt_base.txt)": prompt_3,
    }


# ==============================================================================
# Helper Functions: OpenAI API Execution & Parsing
# ==============================================================================

def extract_api_response_content(resp_data: Dict[str, Any]) -> str:
    """Extracts text content from OpenAI Responses API or Chat Completions API response."""
    if not resp_data or not isinstance(resp_data, dict):
        return ""

    # Chat Completions response
    choices = resp_data.get("choices", [])
    if isinstance(choices, list) and choices:
        msg = choices[0].get("message", {})
        if msg.get("content"):
            return str(msg["content"]).strip()

    # Responses API response
    output_items = resp_data.get("output", [])
    if isinstance(output_items, list):
        for item in output_items:
            if isinstance(item, dict) and item.get("type") == "message":
                content_parts = item.get("content", [])
                if isinstance(content_parts, list):
                    texts = [p.get("text", "") for p in content_parts if isinstance(p, dict) and p.get("text")]
                    if texts:
                        return "".join(texts).strip()
                elif isinstance(content_parts, str):
                    return content_parts.strip()

    if resp_data.get("output_text"):
        return str(resp_data["output_text"]).strip()
    if resp_data.get("text"):
        return str(resp_data["text"]).strip()

    return ""


def send_openai_query(
    api_key: str,
    model: str,
    prompt_text: str,
    api_base: str = "https://api.openai.com/v1",
    api_mode: str = "chat",  # "chat", "responses", or "auto"
    reasoning_effort: Optional[str] = "low",
    service_tier: Optional[str] = None,
    max_tokens: int = 2048,
    timeout: float = 120.0,
) -> Dict[str, Any]:
    """Sends a single prompt to OpenAI API and records latency and usage."""
    base = api_base.rstrip("/")
    headers = {
        "Content-Type": "application/json",
        "Authorization": f"Bearer {api_key}",
    }

    norm_model = normalize_model_name(model)
    reasoning = is_reasoning_model(norm_model)

    endpoint = f"{base}/chat/completions" if api_mode == "chat" else f"{base}/responses"

    payload: Dict[str, Any] = {"model": norm_model}

    if service_tier and service_tier.lower() in ["fast", "priority", "flex", "auto", "default"]:
        payload["service_tier"] = service_tier.lower()

    if api_mode == "responses":
        payload["input"] = [{"role": "user", "content": prompt_text}]
        if reasoning:
            reasoning_cfg: Dict[str, Any] = {"context": "all_turns"}
            if reasoning_effort and reasoning_effort.lower() != "none":
                reasoning_cfg["effort"] = reasoning_effort.lower()
            payload["reasoning"] = reasoning_cfg
        else:
            payload["temperature"] = 0.2
        if max_tokens > 0:
            payload["max_output_tokens"] = max_tokens
    else:
        # Chat completions
        role = "user"
        payload["messages"] = [{"role": role, "content": prompt_text}]
        if reasoning:
            if max_tokens > 0:
                payload["max_completion_tokens"] = max_tokens
            if reasoning_effort and reasoning_effort.lower() != "none":
                payload["reasoning_effort"] = reasoning_effort.lower()
        else:
            payload["temperature"] = 0.2
            if max_tokens > 0:
                payload["max_tokens"] = max_tokens

    t_start = time.perf_counter()
    req = urllib.request.Request(
        endpoint,
        data=json.dumps(payload).encode("utf-8"),
        headers=headers,
    )

    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            raw_body = resp.read().decode("utf-8")
            elapsed = time.perf_counter() - t_start
            resp_data = json.loads(raw_body)

        content = extract_api_response_content(resp_data)
        usage = resp_data.get("usage", {})
        prompt_tokens = usage.get("prompt_tokens", usage.get("input_tokens", 0))
        completion_tokens = usage.get("completion_tokens", usage.get("output_tokens", 0))
        total_tokens = usage.get("total_tokens", prompt_tokens + completion_tokens)
        
        prompt_details = usage.get("prompt_tokens_details") or usage.get("input_tokens_details") or {}
        cached_tokens = prompt_details.get("cached_tokens", 0)
        
        comp_details = usage.get("completion_tokens_details") or usage.get("output_tokens_details") or {}
        reasoning_tokens = comp_details.get("reasoning_tokens", 0)

        cost_usd = estimate_query_cost(
            norm_model, prompt_tokens, completion_tokens, cached_tokens=cached_tokens, service_tier=service_tier or "standard"
        )
        tok_speed = completion_tokens / elapsed if elapsed > 0 and completion_tokens > 0 else 0.0

        return {
            "success": True,
            "elapsed_sec": elapsed,
            "status_code": 200,
            "error_msg": None,
            "content": content,
            "prompt_tokens": prompt_tokens,
            "completion_tokens": completion_tokens,
            "cached_tokens": cached_tokens,
            "reasoning_tokens": reasoning_tokens,
            "total_tokens": total_tokens,
            "tokens_per_sec": tok_speed,
            "cost_usd": cost_usd,
        }

    except urllib.error.HTTPError as e:
        elapsed = time.perf_counter() - t_start
        err_msg = e.read().decode("utf-8", errors="ignore")
        return {
            "success": False,
            "elapsed_sec": elapsed,
            "status_code": e.code,
            "error_msg": f"HTTP {e.code} ({e.reason}): {err_msg}",
            "content": "",
            "prompt_tokens": 0,
            "completion_tokens": 0,
            "cached_tokens": 0,
            "reasoning_tokens": 0,
            "total_tokens": 0,
            "tokens_per_sec": 0.0,
            "cost_usd": 0.0,
        }
    except Exception as e:
        elapsed = time.perf_counter() - t_start
        return {
            "success": False,
            "elapsed_sec": elapsed,
            "status_code": -1,
            "error_msg": str(e),
            "content": "",
            "prompt_tokens": 0,
            "completion_tokens": 0,
            "cached_tokens": 0,
            "reasoning_tokens": 0,
            "total_tokens": 0,
            "tokens_per_sec": 0.0,
            "cost_usd": 0.0,
        }


# ==============================================================================
# Statistics & Output Formatting
# ==============================================================================

def calculate_stats(values: List[float]) -> Dict[str, float]:
    """Calculates summary statistics for a list of floats."""
    if not values:
        return {
            "count": 0,
            "mean": 0.0,
            "std": 0.0,
            "median": 0.0,
            "min": 0.0,
            "max": 0.0,
            "p90": 0.0,
            "p95": 0.0,
        }
    sorted_vals = sorted(values)
    n = len(sorted_vals)
    mean_val = sum(sorted_vals) / n
    variance = sum((x - mean_val) ** 2 for x in sorted_vals) / n if n > 1 else 0.0
    std_val = math.sqrt(variance)

    def percentile(p: float) -> float:
        k = (n - 1) * p
        f = math.floor(k)
        c = math.ceil(k)
        if f == c:
            return sorted_vals[int(k)]
        return sorted_vals[int(f)] * (c - k) + sorted_vals[int(c)] * (k - f)

    median_val = percentile(0.50)
    p90_val = percentile(0.90)
    p95_val = percentile(0.95)

    return {
        "count": n,
        "mean": mean_val,
        "std": std_val,
        "median": median_val,
        "min": sorted_vals[0],
        "max": sorted_vals[-1],
        "p90": p90_val,
        "p95": p95_val,
    }


def print_ascii_summary_table(aggregated_results: List[Dict[str, Any]]) -> None:
    """Prints a formatted ASCII summary table of the benchmark results."""
    headers = [
        "Model",
        "Prompt",
        "Success",
        "Mean (s)",
        "Std (s)",
        "Median (s)",
        "Min (s)",
        "Max (s)",
        "P95 (s)",
        "Avg Tok/s",
        "Total Cost ($)",
    ]

    col_widths = [16, 26, 9, 10, 9, 11, 9, 9, 9, 11, 14]

    def format_row(cols: List[str]) -> str:
        return "| " + " | ".join(c.ljust(col_widths[i]) for i, c in enumerate(cols)) + " |"

    sep_line = "+-" + "-+-".join("-" * w for w in col_widths) + "-+"

    print("\n" + "=" * len(sep_line))
    print("BENCHMARK TIMING SUMMARY REPORT".center(len(sep_line)))
    print("=" * len(sep_line))
    print(sep_line)
    print(format_row(headers))
    print(sep_line)

    for item in aggregated_results:
        stats = item["stats"]
        succ_str = f"{item['success_count']}/{item['total_runs']}"
        if item["success_count"] > 0:
            mean_str = f"{stats['mean']:.3f}"
            std_str = f"{stats['std']:.3f}"
            med_str = f"{stats['median']:.3f}"
            min_str = f"{stats['min']:.3f}"
            max_str = f"{stats['max']:.3f}"
            p95_str = f"{stats['p95']:.3f}"
            speed_str = f"{item['avg_tokens_per_sec']:.1f}"
            cost_str = f"${item['total_cost_usd']:.5f}"
        else:
            mean_str = "FAILED"
            std_str = "-"
            med_str = "-"
            min_str = "-"
            max_str = "-"
            p95_str = "-"
            speed_str = "-"
            cost_str = "$0.00"

        prompt_short = item["prompt_name"]
        if len(prompt_short) > col_widths[1]:
            prompt_short = prompt_short[: col_widths[1] - 3] + "..."

        row = [
            item["model"],
            prompt_short,
            succ_str,
            mean_str,
            std_str,
            med_str,
            min_str,
            max_str,
            p95_str,
            speed_str,
            cost_str,
        ]
        print(format_row(row))

    print(sep_line)
    print()


# ==============================================================================
# Main Runner Function
# ==============================================================================

def run_benchmark(
    models: List[str],
    num_runs: int = 10,
    prompts_to_run: Optional[List[int]] = None,
    api_key: Optional[str] = None,
    api_base: str = "https://api.openai.com/v1",
    api_mode: str = "chat",
    reasoning_effort: Optional[str] = "low",
    service_tier: Optional[str] = None,
    max_tokens: int = 2048,
    timeout: float = 120.0,
    remap_unavailable: bool = False,
    prompt_base_path: Optional[str] = None,
    dummy_json_path: Optional[str] = None,
    raw_prompt_base: bool = False,
    skip_on_auth_error: bool = True,
    output_json: Optional[str] = None,
    output_csv: Optional[str] = None,
    verbose: bool = False,
) -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]]]:
    """Executes the benchmark across models and prompts."""
    resolved_key = resolve_api_key(api_key=api_key)
    masked_key = (
        resolved_key[:7] + "..." + resolved_key[-4:]
        if len(resolved_key) > 12
        else "***"
    )

    if prompt_base_path is None:
        prompt_base_path = op.join(SCRIPT_DIR, "model_prompt_base.txt")
    if dummy_json_path is None:
        dummy_json_path = op.join(SCRIPT_DIR, "dummy_states_20x25.json")

    all_prompts = build_prompts(
        prompt_base_path=prompt_base_path,
        dummy_json_path=dummy_json_path,
        raw_prompt_base=raw_prompt_base,
    )

    # Filter prompts based on selected indices (1-indexed)
    prompt_items = list(all_prompts.items())
    if prompts_to_run:
        filtered_prompts = []
        for p_idx in prompts_to_run:
            if 1 <= p_idx <= len(prompt_items):
                filtered_prompts.append(prompt_items[p_idx - 1])
        prompt_items = filtered_prompts

    # Normalize and optionally remap models
    target_models = []
    for m in models:
        norm = normalize_model_name(m)
        if remap_unavailable and norm in MODEL_FALLBACK_MAP:
            mapped = MODEL_FALLBACK_MAP[norm]
            print(f"[Remap] Replacing '{norm}' with available equivalent '{mapped}'")
            target_models.append(mapped)
        else:
            target_models.append(norm)

    print("=" * 80)
    print("STARTING LLM MODEL TIMING BENCHMARK")
    print(f"API Base:         {api_base}")
    print(f"API Key:          {masked_key}")
    print(f"Models ({len(target_models)}):      {', '.join(target_models)}")
    print(f"Runs per Prompt:  {num_runs}")
    print(f"Prompts ({len(prompt_items)}):     {', '.join(k for k, _ in prompt_items)}")
    print(f"Reasoning Effort: {reasoning_effort}")
    print(f"Service Tier:     {service_tier if service_tier else 'standard'}")
    print(f"API Mode:         {api_mode}")
    print(f"Dummy JSON:       {dummy_json_path}")
    print(f"Model Prompt:     {prompt_base_path}")
    print("=" * 80 + "\n")

    raw_run_records: List[Dict[str, Any]] = []
    aggregated_results: List[Dict[str, Any]] = []
    auth_failed_models = set()
    interrupted = False

    try:
        # Prompt-first execution: run every model on Prompt 1, then Prompt 2, etc.
        for p_idx, (p_name, p_text) in enumerate(prompt_items, start=1):
            print("\n" + "#" * 80)
            print(f"STAGE {p_idx}/{len(prompt_items)}: Benchmarking All Models on '{p_name}'")
            print("#" * 80)

            for model_name in target_models:
                if model_name in auth_failed_models and skip_on_auth_error:
                    print(f"\n[{model_name}] Skipping '{p_name}' (model unavailable or unauthorized from earlier test).")
                    aggregated_results.append({
                        "model": model_name,
                        "prompt_name": p_name,
                        "total_runs": num_runs,
                        "success_count": 0,
                        "failure_count": num_runs,
                        "latencies": [],
                        "stats": calculate_stats([]),
                        "avg_tokens_per_sec": 0.0,
                        "total_cost_usd": 0.0,
                        "error_summary": "Skipped due to authentication/existence failure",
                    })
                    continue

                print(f"\n>>> Model [{model_name}] on '{p_name}' ({num_runs} iterations)...")
                latencies: List[float] = []
                tokens_per_sec_list: List[float] = []
                prompt_tok_list: List[int] = []
                comp_tok_list: List[int] = []
                reasoning_tok_list: List[int] = []
                costs_list: List[float] = []
                success_count = 0
                failure_count = 0
                last_err = ""

                for run_i in range(1, num_runs + 1):
                    res = send_openai_query(
                        api_key=resolved_key,
                        model=model_name,
                        prompt_text=p_text,
                        api_base=api_base,
                        api_mode=api_mode,
                        reasoning_effort=reasoning_effort,
                        service_tier=service_tier,
                        max_tokens=max_tokens,
                        timeout=timeout,
                    )

                    record = {
                        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime()),
                        "model": model_name,
                        "prompt_name": p_name,
                        "run_index": run_i,
                        "success": res["success"],
                        "status_code": res["status_code"],
                        "elapsed_sec": round(res["elapsed_sec"], 4),
                        "prompt_tokens": res["prompt_tokens"],
                        "completion_tokens": res["completion_tokens"],
                        "cached_tokens": res["cached_tokens"],
                        "reasoning_tokens": res["reasoning_tokens"],
                        "total_tokens": res["total_tokens"],
                        "tokens_per_sec": round(res["tokens_per_sec"], 2),
                        "cost_usd": round(res["cost_usd"], 6),
                        "error_msg": res["error_msg"],
                    }
                    raw_run_records.append(record)

                    if res["success"]:
                        success_count += 1
                        latencies.append(res["elapsed_sec"])
                        tokens_per_sec_list.append(res["tokens_per_sec"])
                        prompt_tok_list.append(res["prompt_tokens"])
                        comp_tok_list.append(res["completion_tokens"])
                        reasoning_tok_list.append(res["reasoning_tokens"])
                        costs_list.append(res["cost_usd"])

                        reason_str = f", {res['reasoning_tokens']} reason tok" if res["reasoning_tokens"] > 0 else ""
                        print(
                            f"  [{model_name}] Run {run_i:02d}/{num_runs:02d}: "
                            f"{res['elapsed_sec']:.3f}s | "
                            f"{res['prompt_tokens']} prompt, {res['completion_tokens']} comp ({res['tokens_per_sec']:.1f} tok/s{reason_str}) | "
                            f"${res['cost_usd']:.5f}"
                        )
                        if verbose:
                            preview = res["content"].strip().replace("\n", " ")
                            if len(preview) > 100:
                                preview = preview[:100] + "..."
                            print(f"      Response: \"{preview}\"")
                    else:
                        failure_count += 1
                        last_err = res["error_msg"] or "Unknown error"
                        print(f"  [{model_name}] Run {run_i:02d}/{num_runs:02d}: FAILED ({res['elapsed_sec']:.3f}s) -> {last_err}")

                        # Check for fatal model authorization / 404 errors
                        if res["status_code"] in [401, 403, 404]:
                            auth_failed_models.add(model_name)
                            if skip_on_auth_error:
                                print(
                                    f"  [Notice] Model '{model_name}' encountered HTTP {res['status_code']} "
                                    f"({'Forbidden/Unauthorized' if res['status_code'] in (401, 403) else 'Model Not Found'}). "
                                    "Skipping remaining iterations for this model across current and future prompts."
                                )
                                # Fill remaining runs with failure records
                                for rem_i in range(run_i + 1, num_runs + 1):
                                    rem_rec = dict(record)
                                    rem_rec["run_index"] = rem_i
                                    raw_run_records.append(rem_rec)
                                    failure_count += 1
                                break

                    # Sleep briefly between iterations to prevent aggressive rate limiting
                    if run_i < num_runs:
                        time.sleep(0.1)

                stats = calculate_stats(latencies)
                avg_speed = sum(tokens_per_sec_list) / len(tokens_per_sec_list) if tokens_per_sec_list else 0.0
                total_cost = sum(costs_list)

                aggregated_results.append({
                    "model": model_name,
                    "prompt_name": p_name,
                    "total_runs": num_runs,
                    "success_count": success_count,
                    "failure_count": failure_count,
                    "latencies": latencies,
                    "stats": stats,
                    "avg_tokens_per_sec": avg_speed,
                    "total_cost_usd": total_cost,
                    "avg_prompt_tokens": sum(prompt_tok_list) / len(prompt_tok_list) if prompt_tok_list else 0,
                    "avg_completion_tokens": sum(comp_tok_list) / len(comp_tok_list) if comp_tok_list else 0,
                    "avg_reasoning_tokens": sum(reasoning_tok_list) / len(reasoning_tok_list) if reasoning_tok_list else 0,
                    "error_summary": last_err if failure_count > 0 else None,
                })

    except KeyboardInterrupt:
        interrupted = True
        print("\n\n" + "!" * 80)
        print("[Interrupted] Benchmark stopped by user (Ctrl+C). Generating partial summary report...")
        print("!" * 80)

    # Print summary table
    print_ascii_summary_table(aggregated_results)
    if interrupted:
        print("[Notice] Summary reflects partial benchmark results up to when execution was interrupted.\n")

    # Save to CSV if requested
    if output_csv:
        try:
            csv_dir = op.dirname(output_csv)
            if csv_dir:
                os.makedirs(csv_dir, exist_ok=True)
            with open(output_csv, "w", newline="") as f:
                writer = csv.DictWriter(
                    f,
                    fieldnames=[
                        "timestamp",
                        "model",
                        "prompt_name",
                        "run_index",
                        "success",
                        "status_code",
                        "elapsed_sec",
                        "prompt_tokens",
                        "completion_tokens",
                        "cached_tokens",
                        "reasoning_tokens",
                        "total_tokens",
                        "tokens_per_sec",
                        "cost_usd",
                        "error_msg",
                    ],
                )
                writer.writeheader()
                for row in raw_run_records:
                    writer.writerow(row)
            print(f"[Results] Detailed per-run log saved to CSV: {output_csv}")
        except Exception as e:
            print(f"[Warning] Failed to write CSV file: {e}")

    # Save to JSON if requested
    if output_json:
        try:
            json_dir = op.dirname(output_json)
            if json_dir:
                os.makedirs(json_dir, exist_ok=True)
            payload_out = {
                "benchmark_metadata": {
                    "timestamp": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime()),
                    "num_runs": num_runs,
                    "models": target_models,
                    "service_tier": service_tier,
                    "reasoning_effort": reasoning_effort,
                    "interrupted": interrupted,
                },
                "summary": aggregated_results,
                "raw_runs": raw_run_records,
            }
            with open(output_json, "w") as f:
                json.dump(payload_out, f, indent=2)
            print(f"[Results] Full JSON summary saved to: {output_json}")
        except Exception as e:
            print(f"[Warning] Failed to write JSON file: {e}")

    return aggregated_results, raw_run_records


# ==============================================================================
# CLI Argument Parser
# ==============================================================================

def main():
    parser = argparse.ArgumentParser(
        description="Benchmark query latency across OpenAI models (GPT-6.1 sol, GPT-6-Luna, GPT-5-Luna, GPT-5.6-Luna) on 3 prompts."
    )
    parser.add_argument(
        "--models",
        nargs="+",
        default=DEFAULT_MODELS,
        help=f"List of models to benchmark (default: {' '.join(DEFAULT_MODELS)})",
    )
    parser.add_argument(
        "-n", "--runs",
        type=int,
        default=10,
        help="Number of iterations to run each prompt per model (default: 10)",
    )
    parser.add_argument(
        "--prompts",
        type=int,
        nargs="+",
        default=[1, 2, 3],
        help="Prompt numbers to run (1, 2, 3; default: 1 2 3)",
    )
    parser.add_argument(
        "--api-key",
        type=str,
        default=None,
        help="OpenAI API key (if omitted, loaded from .env or OPENAI_API_KEY env var)",
    )
    parser.add_argument(
        "--api-base",
        type=str,
        default="https://api.openai.com/v1",
        help="OpenAI API base URL (default: https://api.openai.com/v1)",
    )
    parser.add_argument(
        "--api-mode",
        choices=["chat", "responses"],
        default="chat",
        help="API endpoint style: 'chat' (/chat/completions) or 'responses' (/responses). Default: chat",
    )
    parser.add_argument(
        "--reasoning-effort",
        choices=["low", "medium", "high", "none"],
        default="low",
        help="Reasoning effort for reasoning models (default: low for fast benchmark comparison)",
    )
    parser.add_argument(
        "--service-tier",
        choices=["standard", "fast", "flex", "auto", "default"],
        default=None,
        help="OpenAI service tier (default: standard)",
    )
    parser.add_argument(
        "--max-tokens",
        type=int,
        default=2048,
        help="Maximum output/completion tokens (default: 2048)",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=120.0,
        help="HTTP request timeout in seconds (default: 120)",
    )
    parser.add_argument(
        "--remap-unavailable",
        action="store_true",
        help="Automatically remap unavailable/forbidden models to valid counterparts (e.g. gpt-6.1-sol -> gpt-6-sol)",
    )
    parser.add_argument(
        "--no-skip-on-auth-error",
        action="store_true",
        help="Do not skip remaining iterations if a model returns 401/403/404 (will attempt all 10 runs regardless)",
    )
    parser.add_argument(
        "--prompt-base-path",
        type=str,
        default=op.join(SCRIPT_DIR, "model_prompt_base.txt"),
        help="Path to model_prompt_base.txt template",
    )
    parser.add_argument(
        "--dummy-json-path",
        type=str,
        default=op.join(SCRIPT_DIR, "dummy_states_20x25.json"),
        help="Path where dummy states JSON file is saved and read",
    )
    parser.add_argument(
        "--raw-prompt-base",
        action="store_true",
        help="Pass model_prompt_base.txt raw without replacing object placeholders",
    )
    parser.add_argument(
        "--output-csv",
        type=str,
        default=op.join(SCRIPT_DIR, "benchmark_results.csv"),
        help="Path to output CSV log file (default: benchmark_results.csv)",
    )
    parser.add_argument(
        "--output-json",
        type=str,
        default=op.join(SCRIPT_DIR, "benchmark_results.json"),
        help="Path to output JSON summary report (default: benchmark_results.json)",
    )
    parser.add_argument(
        "--verbose", "-v",
        action="store_true",
        help="Print preview of model responses for each run",
    )

    args = parser.parse_args()

    run_benchmark(
        models=args.models,
        num_runs=args.runs,
        prompts_to_run=args.prompts,
        api_key=args.api_key,
        api_base=args.api_base,
        api_mode=args.api_mode,
        reasoning_effort=args.reasoning_effort,
        service_tier=args.service_tier,
        max_tokens=args.max_tokens,
        timeout=args.timeout,
        remap_unavailable=args.remap_unavailable,
        prompt_base_path=args.prompt_base_path,
        dummy_json_path=args.dummy_json_path,
        raw_prompt_base=args.raw_prompt_base,
        skip_on_auth_error=not args.no_skip_on_auth_error,
        output_json=args.output_json,
        output_csv=args.output_csv,
        verbose=args.verbose,
    )


if __name__ == "__main__":
    main()
