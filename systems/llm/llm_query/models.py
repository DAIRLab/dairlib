"""Model names, credentials, reasoning settings and pricing."""

import os.path as op
import os
import re

from .project import DAIRLIB_DIR

DEFAULT_OUTPUT_TOKENS = 20_000


def load_env_file(env_path=None):
    """Loads key-value pairs from a .env file into os.environ if not already set."""
    candidate_paths = [env_path] if env_path else [
        op.join(DAIRLIB_DIR, ".env"),
        op.join(os.getcwd(), ".env"),
        op.join(DAIRLIB_DIR, "examples", "sampling_c3", ".env"),
    ]
    for p in candidate_paths:
        if p and op.exists(p):
            try:
                with open(p, "r") as f:
                    for line in f:
                        line = line.strip()
                        if not line or line.startswith("#") or "=" not in line:
                            continue
                        key, val = line.split("=", 1)
                        key = key.strip()
                        val = val.strip().strip("'\"")
                        if key and key not in os.environ:
                            os.environ[key] = val
            except Exception:
                pass


def resolve_openai_api_key(api_key=None, api_key_file=None):
    """Resolves OpenAI API key from arguments, .env files, environment, or common key files."""
    if api_key and api_key.strip():
        return api_key.strip()

    if api_key_file and op.exists(api_key_file):
        with open(api_key_file, "r") as f:
            k = f.read().strip()
            if k:
                return k

    # Load from .env if present
    load_env_file()

    env_key = os.environ.get("OPENAI_API_KEY", "").strip()
    if env_key:
        return env_key

    # Check common fallback locations
    candidate_files = [
        op.join(DAIRLIB_DIR, ".env"),
        op.join(DAIRLIB_DIR, "examples", "sampling_c3", ".env"),
        op.join(DAIRLIB_DIR, "examples", "sampling_c3", "openai_key.txt"),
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

    return None


# Current OpenAI API Pricing (USD per 1,000,000 tokens):
# Standard and Fast mode pricing (Fast mode has a 2x rate multiplier).
# Cached prompt tokens receive a 90% discount (billed at 10% of the input rate;
# GPT-6.2 Astra/Sol and gpt-6.1-terra: 95%, billed at 5%).
# GPT-6.2 rates verified against https://developers.openai.com/api/docs/pricing
# on 2026-11-19 (standard short-context and Fast processing).
OPENAI_MODEL_PRICING = {
    "gpt-6.2-astra": {
        "standard": (8.00, 0.40, 40.00),
        "fast": (16.00, 0.80, 80.00),
    },
    "gpt-6.2-sol": {
        "standard": (2.00, 0.10, 10.00),
        "fast": (4.00, 0.20, 20.00),
    },
    "gpt-6.1-sol": {
        "standard": (2.00, 0.20, 10.00),
        "fast": (4.00, 0.40, 20.00),
    },
    "gpt-6.1-terra": {
        "standard": (1.00, 0.05, 5.00),
        "fast": (2.00, 0.10, 10.00),
    },
    "gpt-6-luna": {
        "standard": (0.10, 0.01, 0.50),
        "fast": (0.20, 0.02, 1.00),
    },
    "gpt-6-sol": {
        "standard": (2.00, 0.20, 10.00),
        "fast": (4.00, 0.40, 20.00),
    },
    "gpt-6-astra": {
        "standard": (10.00, 1.00, 50.00),
        "fast": (20.00, 2.00, 100.00),
    },
    "gpt-5.6-luna": {
        "standard": (0.20, 0.02, 1.20),
        "fast": (0.40, 0.04, 2.40),
    },
    "gpt-5.6-terra": {
        "standard": (2.00, 0.20, 12.00),
        "fast": (4.00, 0.40, 24.00),
    },
    "gpt-5.6-sol": {
        "standard": (4.00, 0.40, 20.00),
        "fast": (8.00, 0.80, 40.00),
    },
}


def normalize_model_name(model_str):
    """Normalizes model names and aliases (e.g., 'gpt 6.1 sol' -> 'gpt-6.1-sol')."""
    if not model_str:
        return model_str
    raw = model_str.strip()
    cleaned = re.sub(r'[\s_]+', '-', raw.lower())
    # Handle gpt-6.2 aliases, including space/underscore-separated CLI names.
    for family in ("astra", "sol"):
        if cleaned in (f"gpt-6.2-{family}", f"gpt-6-2-{family}",
                       f"gpt6.2-{family}", f"gpt6-2-{family}"):
            return f"gpt-6.2-{family}"
    if cleaned in ("gpt-6.2", "gpt-6-2", "gpt6.2", "gpt6-2"):
        return "gpt-6.2-sol"
    # Handle gpt-6.1 aliases
    if cleaned in ["gpt-6.1-sol", "gpt-6.1", "gpt-6-1-sol", "gpt-6-1", "gpt6.1-sol", "gpt6.1", "gpt6-1-sol"]:
        return "gpt-6.1-sol"
    if cleaned in ["gpt-6.1-terra", "gpt-6-1-terra", "gpt6.1-terra", "gpt6-1-terra"]:
        return "gpt-6.1-terra"
    # Handle gpt-6 aliases
    if cleaned in ["gpt-6-sol", "gpt6-sol"]:
        return "gpt-6-sol"
    if cleaned in ["gpt-6-luna", "gpt6-luna"]:
        return "gpt-6-luna"
    if cleaned in ["gpt-6-astra", "gpt6-astra"]:
        return "gpt-6-astra"
    # Handle gpt-5.6 aliases
    if cleaned in ["gpt-5.6-sol", "gpt5.6-sol"]:
        return "gpt-5.6-sol"
    if cleaned in ["gpt-5.6-luna", "gpt5.6-luna"]:
        return "gpt-5.6-luna"
    if cleaned in ["gpt-5.6-terra", "gpt5.6-terra"]:
        return "gpt-5.6-terra"
    if cleaned.startswith("gpt-"):
        return cleaned
    return raw


# Anthropic (Claude) models: only the Opus and Fable lines are supported.
# Prices are USD per 1,000,000 tokens (input, cache read, output). Cache writes
# (5-minute TTL, used here) bill at 1.25x the input rate. Fast mode bills at 2x.
#   default_effort: effort sent when --reasoning-effort is not given (sent
#                   explicitly so it is logged).
#   thinking:       "always"   -> thinking cannot be disabled (effort only)
#                   "optional" -> adaptive by default; {"type": "disabled"} accepted
#                   "explicit" -> must send {"type": "adaptive"} to think at all
#   fast:           speed="fast" accepted without a beta header
#   fallbacks:      server-side refusal fallbacks (fallbacks="default") supported
ANTHROPIC_CACHE_WRITE_MULT = 1.25
ANTHROPIC_FAST_MULT = 2.0
ANTHROPIC_MODEL_SPECS = {
    "claude-fable-5-2": dict(price=(8.00, 0.20, 40.00), default_effort="low",
                             thinking="always", xhigh=True, fast=True, fallbacks=True, task_budget=True),
    "claude-fable-5-1": dict(price=(10.00, 0.25, 50.00), default_effort="low",
                             thinking="always", xhigh=True, fast=False, fallbacks=True, task_budget=True),
    "claude-fable-5": dict(price=(10.00, 1.00, 50.00), default_effort="low",
                           thinking="always", xhigh=True, fast=False, fallbacks=False, task_budget=True),
    "claude-opus-5-5": dict(price=(4.00, 0.20, 20.00), default_effort="low",
                            thinking="always", xhigh=True, fast=True, fallbacks=True, task_budget=True),
    "claude-opus-5": dict(price=(5.00, 0.50, 25.00), default_effort="low",
                          thinking="optional", xhigh=True, fast=False, fallbacks=True, task_budget=True),
    "claude-opus-4-8": dict(price=(5.00, 0.50, 25.00), default_effort="low",
                            thinking="explicit", xhigh=True, fast=False, fallbacks=False, task_budget=True),
    "claude-opus-4-7": dict(price=(5.00, 0.50, 25.00), default_effort="low",
                            thinking="explicit", xhigh=True, fast=False, fallbacks=False, task_budget=True),
    "claude-opus-4-6": dict(price=(5.00, 0.50, 25.00), default_effort="low",
                            thinking="explicit", xhigh=False, fast=False, fallbacks=False, task_budget=False),
}
ANTHROPIC_DEFAULT_MODEL = "claude-opus-5-5"
ANTHROPIC_FALLBACK_BETA = "server-side-fallback-2026-07-01"
# Task budget (beta): an advisory token budget the model sees as a countdown and
# paces itself against, unlike max_tokens (a hard cap the model is not told).
# Set to this fraction of max_tokens; the API minimum is 20,000 tokens.
ANTHROPIC_TASK_BUDGET_BETA = "task-budgets-2026-03-13"
ANTHROPIC_TASK_BUDGET_FRACTION = 0.8
ANTHROPIC_TASK_BUDGET_MIN = 20000


def anthropic_task_budget(model, max_tokens):
    """Returns (task budget total or None, reason when None)."""
    if not ANTHROPIC_MODEL_SPECS[model].get("task_budget"):
        return None, f"not supported on {model}"
    total = int(ANTHROPIC_TASK_BUDGET_FRACTION * max_tokens)
    if total < ANTHROPIC_TASK_BUDGET_MIN:
        return None, (f"{ANTHROPIC_TASK_BUDGET_FRACTION:.0%} of max_tokens={max_tokens} is below the "
                      f"API minimum of {ANTHROPIC_TASK_BUDGET_MIN:,}; use max_tokens >= "
                      f"{int(ANTHROPIC_TASK_BUDGET_MIN / ANTHROPIC_TASK_BUDGET_FRACTION):,}")
    return total, None


def normalize_anthropic_model(model_str):
    """Maps aliases ('opus', 'opus 5.5', 'fable-5.2', 'claude-fable-5-1') to an Anthropic model ID.

    Raises ValueError for anything outside the Opus and Fable lines.
    """
    if not model_str or not model_str.strip():
        return ANTHROPIC_DEFAULT_MODEL
    cleaned = re.sub(r"[\s_.]+", "-", model_str.strip().lower())
    if not cleaned.startswith("claude-"):
        cleaned = "claude-" + cleaned
    if cleaned == "claude-opus":
        return ANTHROPIC_DEFAULT_MODEL
    if cleaned == "claude-fable":
        return "claude-fable-5-2"
    if cleaned in ANTHROPIC_MODEL_SPECS:
        return cleaned
    raise ValueError(
        f"Unsupported Anthropic model '{model_str}'. Supported (Opus and Fable lines only): "
        + ", ".join(ANTHROPIC_MODEL_SPECS)
    )


GOOGLE_DEFAULT_MODEL = "gemini-4-hydrogen"
# Antigravity (agy) serves each Gemini model as per-effort variants,
# e.g. gemini-4-hydrogen-medium (list them with `agy models`).
GOOGLE_EFFORT_SUFFIXES = ("low", "medium", "high", "xhigh")
_GOOGLE_EFFORT_MAP = {"none": "low", "low": "low", "medium": "medium",
                      "high": "high", "xhigh": "xhigh", "max": "xhigh"}


def normalize_google_model(model_str, reasoning_effort=None):
    """Maps a Gemini model name to the Antigravity CLI variant for an effort.

    'gemini-4-hydrogen' (or 'gemini', 'hydrogen') + effort 'high' ->
    'gemini-4-hydrogen-high'. A name that already ends in an effort suffix is
    kept as is. Efforts map none -> low and max -> xhigh; None -> medium.
    """
    cleaned = re.sub(r"[\s_.]+", "-", (model_str or "").strip().lower())
    if cleaned in ("", "gemini", "hydrogen", "gemini-4", "gemini-hydrogen"):
        cleaned = GOOGLE_DEFAULT_MODEL
    if cleaned.rsplit("-", 1)[-1] in GOOGLE_EFFORT_SUFFIXES:
        return cleaned
    effort = _GOOGLE_EFFORT_MAP.get(str(reasoning_effort or "medium").lower(), "medium")
    return f"{cleaned}-{effort}"


def resolve_anthropic_api_key(api_key=None):
    """Resolves the Anthropic API key from the argument, the environment, or .env files.

    Returns None when no key is found; the SDK then falls back to its own
    credential chain (ANTHROPIC_AUTH_TOKEN, `ant auth login` profiles).
    """
    if api_key and api_key.strip():
        return api_key.strip()
    load_env_file()
    env_key = os.environ.get("ANTHROPIC_API_KEY", "").strip()
    return env_key or None


def anthropic_reasoning_config(model, reasoning_effort=None, summarize=True):
    """Returns (thinking, effort) request fields for an Anthropic model.

    reasoning_effort=None uses the model's default. "none" disables thinking
    where the model allows it; Fable and Opus 5.5 always think, so "none"
    becomes "low" there. "xhigh" becomes "high" on Opus 4.6.
    """
    spec = ANTHROPIC_MODEL_SPECS[model]
    effort = (reasoning_effort or spec["default_effort"]).lower()
    if effort == "none":
        if spec["thinking"] == "always":
            print(f"[Anthropic Warning] {model} cannot disable thinking; using reasoning effort 'low' instead of 'none'.")
            effort = "low"
        elif model == "claude-opus-4-6":
            return None, None  # Omitting thinking runs without it on Opus 4.6.
        else:
            return {"type": "disabled"}, None
    if effort == "xhigh" and not spec["xhigh"]:
        print(f"[Anthropic Warning] {model} does not support 'xhigh' effort; using 'high'.")
        effort = "high"
    thinking = {"type": "adaptive"}
    # Summaries are the default display on Opus 4.6; later models omit thinking
    # text unless asked for it.
    if summarize and model != "claude-opus-4-6":
        thinking["display"] = "summarized"
    return thinking, effort


def _anthropic_usage_breakdown(usage, requested_model):
    """Returns per-attempt usage rows (model, input, cache_read, cache_write, output).

    With server-side fallbacks, usage.iterations is the billing source of truth
    (one entry per model that ran); the top-level usage covers only the attempt
    that produced the returned message.
    """
    rows = []
    for it in (getattr(usage, "iterations", None) or []):
        if getattr(it, "type", None) not in ("message", "fallback_message"):
            continue
        rows.append((
            getattr(it, "model", None) or requested_model,
            it.input_tokens or 0,
            it.cache_read_input_tokens or 0,
            it.cache_creation_input_tokens or 0,
            it.output_tokens or 0,
        ))
    if not rows:
        rows.append((
            requested_model,
            usage.input_tokens or 0,
            usage.cache_read_input_tokens or 0,
            usage.cache_creation_input_tokens or 0,
            usage.output_tokens or 0,
        ))
    return rows


def estimate_anthropic_cost(model, input_tokens, cache_read_tokens, cache_write_tokens,
                            output_tokens, fast=False):
    """Cost in USD of one Anthropic attempt. input_tokens excludes cache reads and writes."""
    spec = ANTHROPIC_MODEL_SPECS.get(model)
    if spec is None:
        # A fallback may route to a model outside the table; price it at the
        # requested model's rates rather than report it as free.
        print(f"[Anthropic Warning] No pricing for '{model}'; estimating at {ANTHROPIC_DEFAULT_MODEL} rates.")
        spec = ANTHROPIC_MODEL_SPECS[ANTHROPIC_DEFAULT_MODEL]
    in_price, cache_read_price, out_price = spec["price"]
    mult = ANTHROPIC_FAST_MULT if fast else 1.0
    return mult * (
        input_tokens * in_price
        + cache_read_tokens * cache_read_price
        + cache_write_tokens * in_price * ANTHROPIC_CACHE_WRITE_MULT
        + output_tokens * out_price
    ) / 1e6


def estimate_prompt_cost(provider, model, prompt_tokens, completion_tokens, cached_tokens=0,
                         service_tier="standard", cache_write_tokens=0):
    """Computes estimated cost in USD for a query attempt based on model pricing, cached prompt tokens, and service tier.

    For Anthropic, prompt_tokens is the total input (uncached + cache reads +
    cache writes), cached_tokens the cache reads, cache_write_tokens the writes.
    """
    if provider and provider.lower() == "anthropic":
        cached_tokens = max(0, min(cached_tokens, prompt_tokens))
        cache_write_tokens = max(0, min(cache_write_tokens, prompt_tokens - cached_tokens))
        uncached = prompt_tokens - cached_tokens - cache_write_tokens
        return estimate_anthropic_cost(
            model, uncached, cached_tokens, cache_write_tokens, completion_tokens,
            fast=bool(service_tier and service_tier.lower() == "fast"),
        )
    if not provider or provider.lower() != "openai":
        return 0.0
    model_normalized = normalize_model_name(model).lower().strip().replace(" ", "-")
    tier_key = "fast" if service_tier and service_tier.lower() in ["fast", "priority"] else "standard"
    tier_mult = 2.0 if tier_key == "fast" else 1.0

    # Ensure cached tokens do not exceed total prompt tokens
    cached_tokens = max(0, min(cached_tokens, prompt_tokens))
    uncached_tokens = max(0, prompt_tokens - cached_tokens)

    for known_model, pricing in OPENAI_MODEL_PRICING.items():
        if known_model in model_normalized:
            if isinstance(pricing, dict):
                in_price, cached_price, out_price = pricing.get(tier_key, pricing.get("standard"))
            elif len(pricing) == 3:
                in_price, cached_price, out_price = pricing[0] * tier_mult, pricing[1] * tier_mult, pricing[2] * tier_mult
            else:
                in_price, out_price = pricing[0] * tier_mult, pricing[1] * tier_mult
                cached_price = in_price * 0.10
            return (uncached_tokens * in_price + cached_tokens * cached_price + completion_tokens * out_price) / 1e6

    # Default fallback rate if unknown model (using gpt-6-luna baseline)
    in_price = 0.10 * tier_mult
    cached_price = 0.01 * tier_mult
    out_price = 0.50 * tier_mult
    return (uncached_tokens * in_price + cached_tokens * cached_price + completion_tokens * out_price) / 1e6
