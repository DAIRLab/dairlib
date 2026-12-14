#!/usr/bin/env python3
"""Run the shared LLM query client for C3."""

import sys
from pathlib import Path

# Edit these defaults here or override them on the command line.
# "openai", "anthropic", or "google" (Gemini via the Antigravity CLI, agy)
DEFAULT_PROVIDER = "openai"
DEFAULT_OPENAI_MODEL = "gpt-6.3-astra"
DEFAULT_ANTHROPIC_MODEL = "claude-opus-5-5"
# Effort suffix (-low/-medium/-high/-xhigh) comes from the reasoning effort unless given.
DEFAULT_GOOGLE_MODEL = "gemini-4-carbon"
DEFAULT_REASONING_EFFORT = "medium"  # none, low, medium, high, xhigh, or max
DEFAULT_MAX_TOKENS = 20000  # Output tokens, including reasoning.

# Direct scripts and the Trifinger adapter also load this file by path.
repo_root = str(Path(__file__).absolute().parents[2])
if repo_root not in sys.path:
    sys.path.append(repo_root)

from systems.llm.llm_query.api import *  # noqa: F403 - legacy adapter imports
from systems.llm.llm_query.cli import run
from systems.llm.llm_query.controller import LLMQueryController
from systems.llm.llm_query.lcm_io import _end_effector_count
from systems.llm.llm_query.transport import _codex_catalog_path, _responses_content_to_chat


def main(controller_cls=LLMQueryController, configure_parser=None):
    run(
        controller_cls,
        configure_parser,
        default_provider=DEFAULT_PROVIDER,
        default_models={
            "openai": DEFAULT_OPENAI_MODEL,
            "anthropic": DEFAULT_ANTHROPIC_MODEL,
            "google": DEFAULT_GOOGLE_MODEL,
        },
        default_reasoning_effort=DEFAULT_REASONING_EFFORT,
        default_max_tokens=DEFAULT_MAX_TOKENS,
    )


if __name__ == "__main__":
    main()
