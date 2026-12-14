"""Command-line options and controller startup."""

import argparse
import os.path as op
import os

from .models import DEFAULT_OUTPUT_TOKENS
from .project import DAIRLIB_DIR
from .transport import AGY_CLI_ENV, CLAUDE_CLI_ENV, CODEX_CLI_ENV, LLM_BACKENDS


def run(controller_cls, configure_parser, *, default_provider, default_models,
        default_reasoning_effort=None, default_max_tokens=DEFAULT_OUTPUT_TOKENS):
    parser = argparse.ArgumentParser(
        description="Query LLM (OpenAI, Anthropic, Google, or Ollama) to guide LLM_c3_controller in repositioning mode."
    )
    parser.add_argument("--num-end-effectors", type=int, default=1,
                        help="Number of ordered Cartesian XYZ end-effectors (default: 1)")
    parser.add_argument("--demo-dir", default=None,
                        help="Example directory containing parameters and prompt templates")
    parser.add_argument(
        "--provider",
        type=str,
        choices=["openai", "anthropic", "google", "ollama"],
        default=default_provider,
        help=f"LLM provider (default: {default_provider})",
    )
    parser.add_argument(
        "--llm-backend", "--llm_backend",
        type=str,
        choices=list(LLM_BACKENDS),
        default="auto",
        help="How to reach the model: 'auto' (default: OpenAI models via the Codex CLI, Anthropic "
             "models via the Claude CLI except Fable, which is not in the Claude CLI by default and "
             "uses the Anthropic API; Google models always via the Antigravity CLI, agy), 'cli' (same, but "
             "error for Fable), or 'api' (HTTP APIs; not for Google). "
             f"Executables come from PATH or ${CODEX_CLI_ENV} / ${CLAUDE_CLI_ENV} / ${AGY_CLI_ENV}.",
    )
    parser.add_argument(
        "--anthropic-api-key",
        type=str,
        default=None,
        help="Anthropic API key (default: ANTHROPIC_API_KEY from the environment or .env)",
    )
    parser.add_argument(
        "--anthropic-fallbacks",
        type=str,
        choices=["default", "none"],
        default="default",
        help="Server-side refusal fallbacks for Claude Fable 5.2/5.1 and Opus 5.5/5: 'default' "
             "(re-run a declined request on a fallback model, chosen by refusal category) or 'none'",
    )
    parser.add_argument(
        "--api-key", "--openai-api-key",
        type=str,
        default=os.environ.get("OPENAI_API_KEY", None),
        help="OpenAI API key (default: reads from OPENAI_API_KEY environment variable)",
    )
    parser.add_argument(
        "--api-key-file",
        type=str,
        default=None,
        help="Path to file containing OpenAI API key",
    )
    parser.add_argument(
        "--api-base", "--base-url",
        type=str,
        default="https://api.openai.com/v1",
        help="OpenAI API base URL (default: https://api.openai.com/v1)",
    )
    parser.add_argument(
        "--model",
        type=str,
        default=None,
        help="LLM model name (e.g. 'gpt-6.1-sol', 'gpt-6-sol', 'gpt-6-luna' for openai; 'claude-opus-5-5' (default), "
             "'claude-fable-5-2', or aliases 'opus', 'fable', 'opus-5', 'fable-5.1' for anthropic; 'gemini-4-hydrogen' "
             "(default; --reasoning-effort picks the -low/-medium/-high/-xhigh variant) or a full variant such as "
             "'gemini-4-hydrogen-high' for google (see `agy models`); 'deepseek-r1:32b' for ollama)",
    )
    reasoning_efforts = ("none", "low", "medium", "high", "xhigh", "max")
    parser.add_argument(
        "--reasoning-effort", "--reasoning_effort",
        type=str,
        default=default_reasoning_effort,
        choices=reasoning_efforts,
        help=f"Reasoning effort (default: {default_reasoning_effort or 'low'}). Fable and Opus 5.5 "
             "always think, so 'none' becomes 'low' there.",
    )
    parser.add_argument(
        "--demo-name", "--demo_name",
        type=str,
        default="anything",
        help="Sub-example directory under examples/sampling_c3 (default: anything)",
    )
    parser.add_argument(
        "--lcm-url",
        type=str,
        default="udpm://239.255.76.67:7667?ttl=0",
        help="LCM URL (default: udpm://239.255.76.67:7667?ttl=0)",
    )
    parser.add_argument(
        "--ollama-url",
        type=str,
        default="http://localhost:11434",
        help="Ollama server URL (default: http://localhost:11434)",
    )
    parser.add_argument(
        "--prompt-type", "--prompt_type",
        type=str,
        default=None,
        choices=["anything", "jacktoy", "3d_printer", "block_ramp", "T_in_hole", "wuji"],
        help="Prompt template type: anything (planar multi-object), jacktoy (3D tumbling jack), 3d_printer (3D cone-on-ramp), block_ramp (3D cube up a stepped ramp), or T_in_hole (planar peg insertion). Inferred from --demo-name by default.",
    )
    parser.add_argument(
        "--prompt-base-file", "--prompt_base_file",
        type=str,
        default=None,
        help="Path to initial/base prompt template file (default: resolved based on --prompt-type / --demo-name)",
    )
    parser.add_argument(
        "--prompt-update-file", "--prompt_update_file",
        type=str,
        default=None,
        help="Path to subsequent update prompt template file (default: resolved based on --prompt-type / --demo-name)",
    )
    parser.add_argument(
        "--ramp-position", "--ramp_position",
        type=float,
        nargs=3,
        default=None,
        help="Ramp world position [x, y, z] for 3d_printer (default: [0.5391, -0.1534, -0.0290])",
    )
    parser.add_argument(
        "--ramp-orientation", "--ramp_orientation",
        type=float,
        nargs=4,
        default=None,
        help="Ramp world orientation quaternion [qw, qx, qy, qz] for 3d_printer (default: [0.7071, 0.0, 0.0, -0.7071])",
    )
    parser.add_argument(
        "--prompt-file",
        type=str,
        default=None,
        help="Path to prompt template file (fallback/legacy; default: model_prompt_base.txt)",
    )
    parser.add_argument(
        "--context-limit-tokens", "--context_limit_tokens",
        type=int,
        default=260000,
        help="Context window token limit before resetting conversation context (default: 260000)",
    )
    parser.add_argument(
        "--service-tier", "--service_tier",
        type=str,
        default="default",
        choices=["fast", "priority", "standard", "auto", "default", "flex"],
        help="OpenAI API service tier: 'standard' (default, standard pricing), 'fast' (low-latency 2x pricing), 'default', 'auto', 'flex', or 'priority'. "
             "For anthropic only 'fast' has an effect (fast mode at 2x pricing on Opus 5.5 and Fable 5.2).",
    )
    parser.add_argument(
        "--publish-rate",
        type=float,
        default=10.0,
        help="Broadcasting rate for LLM sample and subgoal in Hz (default: 10.0)",
    )
    parser.add_argument(
        "--num-ctx",
        type=int,
        default=32768,
        help="Context window size for Ollama (default: 32768)",
    )
    parser.add_argument(
        "--num-gpu",
        type=int,
        default=None,
        help="Number of layers to offload to GPU (default: None, automatically managed by Ollama to maximize GPU without OOM)",
    )
    parser.add_argument(
        "--max-obj-lines",
        type=int,
        default=100,
        help="Maximum unique vertices of OBJ geometry to include in context to minimize tokens (default: 50)",
    )
    parser.add_argument(
        "--first-max-tokens",
        type=int,
        default=default_max_tokens,
        help="Maximum output tokens, thinking included, for the first prompt in a context "
             "(default: %(default)s; use -1 for unlimited)",
    )
    parser.add_argument(
        "--max-tokens",
        type=int,
        default=default_max_tokens,
        help="Maximum output tokens, thinking included, for every later prompt in the context "
             "(default: %(default)s; use -1 for unlimited)",
    )
    parser.add_argument(
        "--max-reprompts",
        type=int,
        default=5,
        help="Maximum reprompt attempts if output format doesn't match (default: 5)",
    )
    parser.add_argument(
        "--request-timeout", "--request_timeout",
        type=float,
        default=600.0,
        help="OpenAI HTTP read timeout in seconds; a timed-out request is retried once (default: 600)",
    )
    parser.add_argument(
        "--token-log-file",
        type=str,
        default=op.join(DAIRLIB_DIR, "examples", "sampling_c3", "llm_tokens.csv"),
        help="Path to CSV file to log per-prompt token usage (default: examples/sampling_c3/llm_tokens.csv; pass '' to disable file logging)",
    )
    parser.add_argument(
        "--sampling-params-file",
        type=str,
        default=None,
        help="Path to sampling_params.yaml; z_height is used only by the planar anything demo (default: examples/sampling_c3/<demo_name>/parameters/sampling_params.yaml)",
    )
    parser.add_argument(
        "--c3plus-options-file", "--c3-options-file",
        type=str,
        default=None,
        help="Path to sampling_c3plus_options.yaml or sampling_c3_options.yaml to read workspace and radius limits (default: examples/sampling_c3/<demo_name>/parameters/sampling_c3plus_options.yaml)",
    )
    parser.add_argument(
        "--workspace-buffer", "--workspace_buffer",
        type=float,
        default=0.01,
        help="Inward safety buffer in meters applied to workspace and radius limits (default: 0.01 = 1cm)",
    )
    parser.add_argument(
        "--min-sample-clearance", "--min_sample_clearance",
        type=float,
        default=None,
        help="Minimum clearance in meters between end-effector sample and any object or ramp surface (default: inferred from the prompt, otherwise 0.03)",
    )
    parser.add_argument(
        "--hardware",
        action="store_true",
        help="Use hardware LCM channels instead of simulation channels",
    )
    parser.add_argument("--debug-channel", type=str, default=None, help="Override debug channel")
    parser.add_argument("--actual-channel", type=str, default=None, help="Override actual state channel")
    parser.add_argument("--final-target-channel", type=str, default=None, help="Override final target channel")
    parser.add_argument("--sample-channel", type=str, default=None, help="Override sample channel")
    parser.add_argument("--subgoal-channel", type=str, default=None, help="Override subgoal channel")
    parser.add_argument("--query-timing-channel", type=str, default=None,
                        help="Channel for per-query timing records (default: LLM_QUERY_TIMING)")
    parser.add_argument("--reasoning-trace-file", type=str, default=None,
                        help="Reasoning trace path (default: <demo dir>/<script's trace file name>); "
                             "it is cleared on startup")
    parser.add_argument("--max-repositions", type=int, default=None,
                        help="End the experiment (no further queries) after this many completed "
                             "repositions; failed or timed-out queries do not count (0: unlimited; "
                             "default: 15 for block_ramp and trifinger jack, else 20)")
    parser.add_argument("--stop-position-tolerance", type=float, default=None,
                        help="End the experiment once every object is within this 3D position error (m) "
                             "and the orientation tolerance of its final goal (default: per demo, e.g. "
                             "block_ramp 0.02, trifinger jack 0.0133; negative disables)")
    parser.add_argument("--stop-orientation-tolerance", type=float, default=None,
                        help="Orientation part of the stop tolerance (rad; default: per demo, 0.1)")

    if configure_parser is not None:
        configure_parser(parser)

    args = parser.parse_args()
    if args.reasoning_effort is not None and args.reasoning_effort not in reasoning_efforts:
        parser.error(f"invalid default reasoning effort {args.reasoning_effort!r}; "
                     f"choose from {', '.join(reasoning_efforts)}")
    if args.model is None:
        args.model = default_models.get(args.provider)

    controller = controller_cls(args)
    controller.run()
