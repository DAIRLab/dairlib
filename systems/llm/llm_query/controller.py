"""LCM-driven query controller and experiment lifecycle."""

import copy
import json
import os.path as op
import re
import threading
import time

import lcm
import numpy as np
import yaml

try:
    import anthropic
except ImportError:
    anthropic = None

from .geometry import (
    format_object_files_context_str,
    load_environment_files_context,
    load_environment_meshes,
    load_object_files_context,
    load_object_meshes,
)
from .lcm_io import (
    create_sample_message,
    create_subgoal_message,
    dairlib,
    _end_effector_count,
    LCMBroadcaster,
    parse_state_vector,
)
from .models import (
    ANTHROPIC_MODEL_SPECS,
    DEFAULT_OUTPUT_TOKENS,
    normalize_anthropic_model,
    normalize_google_model,
    normalize_model_name,
    resolve_anthropic_api_key,
    resolve_openai_api_key,
)
from .project import DAIRLIB_DIR
from .prompts import (
    DEFAULT_PROMPT_SKELETON,
    DEFAULT_RAMP_ORIENTATION,
    DEFAULT_RAMP_POSITION,
    populate_ee_pose,
    populate_ramp_pose,
    prepare_anything_prompt,
    SPATIAL_PROMPT_TYPES,
)
from .providers import (
    query_anthropic_with_reprompt,
    query_google_with_reprompt,
    query_ollama_with_reprompt,
    query_openai_with_reprompt,
)
from .responses import (
    apply_limits_buffer,
    extract_clearance_from_prompt,
    extract_limits_from_prompt,
    format_limits_summary,
    parse_llm_response,
)
from .transport import (
    AGY_CLI_ENV,
    CLAUDE_CLI_ENV,
    _cli_executable,
    CODEX_CLI_ENV,
    LLMCLIError,
    resolve_llm_backend,
)
from .usage import ReasoningTraceLogger, TokenLogger


class LLMQueryController:
    """Monitor LCM traffic and query the configured model during repositioning."""

    num_end_effectors = 1
    # Experiment-termination defaults (set per instance in __init__).
    max_repositions = 0
    completed_repositions = 0
    experiment_stop_reason = None
    stop_tolerance = None
    _final_goal_poses = None
    reasoning_trace_filename = "query_LLM_reasoning_trace.txt"

    def __init__(self, args):
        self.args = args
        self.demo_name = args.demo_name
        self.lcm_url = args.lcm_url
        self.num_end_effectors = _end_effector_count(getattr(args, "num_end_effectors", 1))

        # Load parameters
        demo_dir = getattr(args, "demo_dir", None) or op.join(DAIRLIB_DIR, "examples", "sampling_c3", self.demo_name)
        self.demo_dir = op.abspath(demo_dir)
        params_dir = op.join(demo_dir, "parameters")
        if not op.exists(params_dir):
            raise FileNotFoundError(f"Parameters directory not found: {params_dir}")
        self.reasoning_trace_logger = ReasoningTraceLogger(
            getattr(args, "reasoning_trace_file", None)
            or op.join(demo_dir, self.reasoning_trace_filename)
        )
        print(f"[Config] Reasoning trace reset: {self.reasoning_trace_logger.filename}")

        # 1. Load LCM Channels
        channels_file = "lcm_channels_hardware.yaml" if args.hardware else "lcm_channels_simulation.yaml"
        channels_path = op.join(params_dir, channels_file)
        channels_cfg = {}
        if op.exists(channels_path):
            with open(channels_path, "r") as f:
                channels_cfg = yaml.safe_load(f)

        self.debug_channel = args.debug_channel or channels_cfg.get("sampling_c3_debug_channel", "SAMPLING_C3_DEBUG")
        self.actual_channel = args.actual_channel or channels_cfg.get("c3_actual_state_channel", "C3_ACTUAL")
        self.final_target_channel = args.final_target_channel or channels_cfg.get("c3_final_target_state_channel", "C3_FINAL_TARGET")
        self.sample_channel = args.sample_channel or channels_cfg.get("LLM_sample", "LLM_SAMPLE")
        self.subgoal_channel = args.subgoal_channel or channels_cfg.get("LLM_subgoal", "LLM_SUBGOAL")
        # Per-query timing for log analysis (examples/sampling_c3/extract_llm_metrics.py).
        # Not a C++ channel-schema key, so it is not read from the YAML.
        self.query_timing_channel = getattr(args, "query_timing_channel", None) or "LLM_QUERY_TIMING"
        self.object_state_channels = list(channels_cfg.get("object_state_channels") or [])

        # 2. Locate sampling parameters.  z_height is only a planar-anything
        # fallback, never an override for an LLM-selected 3D sample height.
        self.sampling_params_path = (
            getattr(args, "sampling_params_file", None)
            or op.join(params_dir, "sampling_params.yaml")
        )
        self.z_height = None

        # 2b. Load Workspace & Robot Radius Limits
        self.workspace_buffer = getattr(args, "workspace_buffer", 0.01)
        c3plus_opt_path = getattr(args, "c3plus_options_file", None)
        if not c3plus_opt_path:
            c3plus_candidate = op.join(params_dir, "sampling_c3plus_options.yaml")
            c3_candidate = op.join(params_dir, "sampling_c3_options.yaml")
            if op.exists(c3plus_candidate):
                c3plus_opt_path = c3plus_candidate
            elif op.exists(c3_candidate):
                c3plus_opt_path = c3_candidate
            else:
                c3plus_opt_path = c3plus_candidate
        self.c3plus_options_path = c3plus_opt_path

        # 3. Load Simulation Parameters (Object models)
        sim_params_path = op.join(params_dir, "sim_params.yaml")
        max_obj_lines = getattr(args, "max_obj_lines", 250)
        self.object_contexts = load_object_files_context(
            sim_params_path, max_obj_lines=max_obj_lines,
            include_collision_meshes=(
                self.demo_name == "T_in_hole"
                or getattr(self, "include_collision_meshes", False)
            ),
            require_all_models=self.demo_name == "anything",
        )
        if self.num_end_effectors > 1:
            self.response_format = (
                f"Return sample locations: [[x,y,z], ...] with exactly {self.num_end_effectors} "
                "ordered world XYZ blocks, followed by object i goal orientation: [w,x,y,z] "
                "and object i goal position: [x,y,z] for every configured object. "
                "All sample locations must satisfy the supplied per-fingertip workspaces."
            )
        self.num_objects = len(self.object_contexts)
        print(f"[Config] Found {self.num_objects} object model(s) in sim_params:")
        for ctx in self.object_contexts:
            print(f"  Object {ctx['object_index']}: {ctx['object_name']} (SDF: {ctx['sdf_path']}, OBJ: {ctx['obj_path']})")

        self.object_meshes = load_object_meshes(self.object_contexts)
        self.env_contexts = load_environment_files_context(self.demo_name)
        if self.env_contexts:
            for env in self.env_contexts:
                print(f"[Config] Found fixed environment '{env['env_name']}': {env.get('urdf_path', env.get('sdf_path'))}, {len(env['objs'])} OBJ mesh(es)")

        # 4. Fallback goal parameters
        goal_params_path = op.join(params_dir, "goal_params.yaml")
        self.fallback_goals = None
        if op.exists(goal_params_path):
            with open(goal_params_path, "r") as f:
                goal_cfg = yaml.safe_load(f)
                self.fallback_goals = {
                    "positions": goal_cfg.get("fixed_target_positions", []),
                    "orientations": goal_cfg.get("fixed_target_orientations", []),
                    "ramp_position": goal_cfg.get("ramp_position"),
                    "ramp_orientation": goal_cfg.get("ramp_orientation"),
                }

        # Ramp pose configuration (for 3d_printer)
        ramp_pos_arg = getattr(args, "ramp_position", None)
        ramp_quat_arg = getattr(args, "ramp_orientation", None)
        # block_ramp's welded ramp SDF carries its own world pose.
        welded_ramp = next((env for env in self.env_contexts
                            if env["env_name"] == "ramp" and "position_xyz" in env), {})
        self.ramp_position = (
            ramp_pos_arg
            or (self.fallback_goals and self.fallback_goals.get("ramp_position"))
            or welded_ramp.get("position_xyz")
            or DEFAULT_RAMP_POSITION
        )
        self.ramp_orientation = (
            ramp_quat_arg
            or (self.fallback_goals and self.fallback_goals.get("ramp_orientation"))
            or welded_ramp.get("quaternion_wxyz")
            or DEFAULT_RAMP_ORIENTATION
        )
        self.env_meshes = load_environment_meshes(
            self.env_contexts,
            ramp_position=self.ramp_position,
            ramp_orientation=self.ramp_orientation,
        )

        # 5. Load Prompt Templates (Base and Update)
        self.prompt_type = getattr(args, "prompt_type", None)
        if not self.prompt_type:
            if "jack" in self.demo_name.lower():
                self.prompt_type = "jacktoy"
            elif self.demo_name == "3d_printer":
                self.prompt_type = "3d_printer"
            elif self.demo_name in ("T_in_hole", "wuji", "block_ramp"):
                self.prompt_type = self.demo_name
            else:
                self.prompt_type = "anything"
        print(f"[Config] Prompt template type: '{self.prompt_type}' (demo: '{self.demo_name}')")
        if self.prompt_type in ("anything", "T_in_hole"):
            self.z_height = self.load_sampling_z_height()
            print(f"[Config] Using planar sample z_height: {self.z_height:.4f} (from {self.sampling_params_path})")
        else:
            print("[Config] 3D sample height is provided by the LLM; sampling_params.z_height is not used.")

        prompt_base_path = getattr(args, "prompt_base_file", None)
        if not prompt_base_path or not op.exists(prompt_base_path):
            if self.prompt_type in ("T_in_hole", "wuji", "block_ramp") or getattr(args, "demo_dir", None):
                candidates = [op.join(demo_dir, "model_prompt_base.txt")]
            elif self.prompt_type == "jacktoy":
                candidates = [
                    op.join(DAIRLIB_DIR, "examples", "sampling_c3", "jacktoy", "model_prompt_base.txt"),
                    op.join(DAIRLIB_DIR, "examples", "sampling_c3", "model_prompt_base_jacktoy.txt"),
                    getattr(args, "prompt_file", None),
                    op.join(DAIRLIB_DIR, "examples", "sampling_c3", "model_prompt_base.txt"),
                ]
            elif self.prompt_type == "3d_printer":
                candidates = [
                    op.join(DAIRLIB_DIR, "examples", "sampling_c3", "3d_printer", "model_prompt_base.txt"),
                    getattr(args, "prompt_file", None),
                ]
            else:
                candidates = [
                    op.join(DAIRLIB_DIR, "examples", "sampling_c3", "anything", "model_prompt_base.txt"),
                    op.join(DAIRLIB_DIR, "examples", "sampling_c3", "model_prompt_base.txt"),
                    getattr(args, "prompt_file", None),
                    op.join(DAIRLIB_DIR, "examples", "sampling_c3", "model_prompt.txt"),
                ]
            for c in candidates:
                if c and op.exists(c):
                    prompt_base_path = c
                    break

        if prompt_base_path and op.exists(prompt_base_path):
            with open(prompt_base_path, "r") as f:
                self.prompt_base_template = f.read()
            print(f"[Config] Loaded base prompt template from: {prompt_base_path}")
        else:
            self.prompt_base_template = DEFAULT_PROMPT_SKELETON
            print(f"[Config] Using default base prompt skeleton.")

        prompt_update_path = getattr(args, "prompt_update_file", None)
        if not prompt_update_path or not op.exists(prompt_update_path):
            if self.prompt_type in ("T_in_hole", "wuji", "block_ramp") or getattr(args, "demo_dir", None):
                candidates = [op.join(demo_dir, "model_prompt_update.txt")]
            elif self.prompt_type == "jacktoy":
                candidates = [
                    op.join(DAIRLIB_DIR, "examples", "sampling_c3", "jacktoy", "model_prompt_update.txt"),
                    op.join(DAIRLIB_DIR, "examples", "sampling_c3", "model_prompt_update_jacktoy.txt"),
                    op.join(DAIRLIB_DIR, "examples", "sampling_c3", "model_prompt_update.txt"),
                ]
            elif self.prompt_type == "3d_printer":
                candidates = [
                    op.join(DAIRLIB_DIR, "examples", "sampling_c3", "3d_printer", "model_prompt_update.txt"),
                ]
            else:
                candidates = [
                    op.join(DAIRLIB_DIR, "examples", "sampling_c3", "anything", "model_prompt_update.txt"),
                    op.join(DAIRLIB_DIR, "examples", "sampling_c3", "model_prompt_update.txt"),
                ]
            for c in candidates:
                if c and op.exists(c):
                    prompt_update_path = c
                    break

        if prompt_update_path and op.exists(prompt_update_path):
            with open(prompt_update_path, "r") as f:
                self.prompt_update_template = f.read()
            print(f"[Config] Loaded update prompt template from: {prompt_update_path}")
        else:
            self.prompt_update_template = self.prompt_base_template
            print(f"[Config] Using base prompt template for updates.")

        if self.prompt_type == "anything":
            # Object models/count and template structure stay fixed until restart.
            # build_prompt still fills every object's latest measured/goal pose.
            self.prompt_base_template = prepare_anything_prompt(self.prompt_base_template, self.num_objects)
            self.prompt_update_template = prepare_anything_prompt(self.prompt_update_template, self.num_objects)

        # Load Workspace & Radius Limits from the controller parameter file.
        self.workspace_limits, self.robot_radius_limits = self.load_c3_limits()
        source_desc = f"{self.c3plus_options_path} (inward buffer: {self.workspace_buffer * 100:.1f} cm)"
        print(f"[Config] Loaded workspace & radius limits from: {source_desc}")
        if self.workspace_limits:
            print(f"  workspace_limits: {self.workspace_limits}")
        if self.robot_radius_limits:
            print(f"  robot_radius_limits: {self.robot_radius_limits}")

        # Load Clearance Check Threshold (prioritizing the prompt template, e.g. 0.03)
        self.min_sample_clearance = self.load_sample_clearance()
        prompt_has_clearance = extract_clearance_from_prompt(self.prompt_base_template) is not None
        clearance_source = "prompt template" if prompt_has_clearance else "default/configured"
        print(
            f"[Config] Clearance check: min {self.min_sample_clearance * 1000:.1f}mm ({self.min_sample_clearance:.4f}m) "
            f"from {clearance_source} across {len(self.object_meshes)} object mesh(es) and {len(self.env_meshes)} environment mesh(es)."
        )

        # Context Window Management & Service Tier
        self.conversation_history = []
        self.last_response_id = None
        self.context_token_count = 0
        self.context_start_session_tokens = 0
        self.active_context_tokens = 0
        self.context_limit_tokens = getattr(args, "context_limit_tokens", 260000)
        self.service_tier = getattr(args, "service_tier", "standard")
        print(f"[Config] Context limit: {self.context_limit_tokens:,} tokens "
              f"(not applied to Anthropic models or CLI backends) | Service tier: {self.service_tier}")

        # 6. LLM Provider & Model Setup
        self.provider = getattr(args, "provider", "openai").lower()
        # None means "provider/model default": low for every provider and model.
        requested_effort = getattr(args, "reasoning_effort", None)
        self.reasoning_effort = requested_effort or "low"
        # Model and backend first: OpenAI -> Codex CLI, Anthropic -> Claude
        # CLI except Fable -> API, unless --llm-backend api.
        requested_backend = getattr(args, "llm_backend", "auto") or "auto"
        try:
            if self.provider == "anthropic":
                self.model = normalize_anthropic_model(args.model)
                self.reasoning_effort = (
                    requested_effort or ANTHROPIC_MODEL_SPECS[self.model]["default_effort"]
                )
            elif self.provider == "openai":
                self.model = normalize_model_name(args.model if args.model else "gpt-6.2-sol")
            elif self.provider == "google":
                # The agy model id carries the effort (gemini-4-hydrogen-medium).
                self.model = normalize_google_model(args.model, requested_effort or "medium")
                self.reasoning_effort = self.model.rsplit("-", 1)[-1]
            else:
                self.model = args.model if args.model else "deepseek-r1:32b"
            self.llm_backend = resolve_llm_backend(self.provider, self.model, requested_backend)
        except ValueError as e:
            raise SystemExit(f"[Error] {e}")
        if self.provider == "anthropic" and self.llm_backend == "cli":
            self.api_key = None
            self.api_base = None
            self.anthropic_fallbacks = "none"
            self.anthropic_client = None
            print(f"[Config] LLM Provider: Anthropic via Claude CLI (model: {self.model}, reasoning_effort: "
                  f"{self.reasoning_effort}{' (model default)' if not requested_effort else ''}; "
                  "API-only options (fast mode, refusal fallbacks, task budget) are off)")
        elif self.provider == "anthropic":
            if anthropic is None:
                raise SystemExit("[Error] --provider anthropic requires the 'anthropic' package: pip install anthropic")
            self.api_key = resolve_anthropic_api_key(getattr(args, "anthropic_api_key", None))
            self.api_base = None
            self.anthropic_fallbacks = getattr(args, "anthropic_fallbacks", "default")
            client_kwargs = {"timeout": getattr(args, "request_timeout", 600.0)}
            if self.api_key:
                client_kwargs["api_key"] = self.api_key
            self.anthropic_client = anthropic.Anthropic(**client_kwargs)
            spec = ANTHROPIC_MODEL_SPECS[self.model]
            fb = self.anthropic_fallbacks if spec["fallbacks"] else "n/a for this model"
            print(f"[Config] LLM Provider: Anthropic (model: {self.model}, reasoning_effort: {self.reasoning_effort}"
                  f"{' (model default)' if not requested_effort else ''}, service_tier: {self.service_tier}, "
                  f"refusal fallbacks: {fb})")
            if self.api_key:
                masked = self.api_key[:10] + "..." + self.api_key[-4:] if len(self.api_key) > 16 else "***"
                print(f"[Config] Anthropic API Key: {masked}")
            else:
                print("[WARNING] No ANTHROPIC_API_KEY found in the environment or .env; "
                      "relying on the SDK's credential chain (e.g. `ant auth login`).")
        elif self.provider == "google":
            self.api_key = None
            self.api_base = None
            print(f"[Config] LLM Provider: Google via Antigravity CLI (model: {self.model}, "
                  f"reasoning_effort: {self.reasoning_effort}; no output-token limit flag, fast mode, "
                  "or image input)")
        elif self.provider == "openai" and self.llm_backend == "cli":
            self.api_key = None
            self.api_base = None
            print(f"[Config] LLM Provider: OpenAI via Codex CLI (model: {self.model}, "
                  f"service_tier: {self.service_tier}, reasoning_effort: {self.reasoning_effort})")
        elif self.provider == "openai":
            self.api_key = resolve_openai_api_key(
                getattr(args, "api_key", None), getattr(args, "api_key_file", None)
            )
            self.api_base = getattr(args, "api_base", "https://api.openai.com/v1")
            print(f"[Config] LLM Provider: OpenAI (model: {self.model}, service_tier: {self.service_tier}, reasoning_effort: {self.reasoning_effort}, API base: {self.api_base})")
            if self.api_key:
                masked = self.api_key[:7] + "..." + self.api_key[-4:] if len(self.api_key) > 12 else "***"
                print(f"[Config] OpenAI API Key: {masked}")
            else:
                print("\n" + "=" * 60)
                print("[WARNING] No OpenAI API key provided or found in environment!")
                print("  Set it via: export OPENAI_API_KEY='sk-...'")
                print("  Or pass:    --api-key 'sk-...'")
                print("=" * 60 + "\n")
        else:
            self.api_key = None
            self.api_base = None
            print(f"[Config] LLM Provider: Ollama (model: {self.model}, URL: {args.ollama_url})")
        if self.llm_backend == "cli":
            cli_name, cli_env = {"anthropic": ("claude", CLAUDE_CLI_ENV),
                                 "google": ("agy", AGY_CLI_ENV)}.get(
                self.provider, ("codex", CODEX_CLI_ENV))
            try:
                print(f"[Config] {cli_name} CLI: {_cli_executable(cli_env, cli_name)}")
            except LLMCLIError as e:
                # Not fatal here (mocked/offline runs never query); a real
                # query raises the same error.
                print(f"\n[WARNING] {e}\n")

        # Broadcaster
        self.broadcaster = LCMBroadcaster(
            self.lcm_url,
            self.sample_channel,
            self.subgoal_channel,
            rate_hz=args.publish_rate,
        )

        # 7. Token Logger
        self.token_log_file = getattr(args, "token_log_file", None)
        if self.token_log_file is None:
            self.token_log_file = op.join(DAIRLIB_DIR, "examples", "sampling_c3", "llm_tokens.csv")
        self.token_logger = TokenLogger(self.token_log_file if self.token_log_file else None)
        self.event_count = 0
        if self.token_log_file:
            print(f"[Config] Token Usage Logging to: {self.token_log_file}")

        # State storage
        self.lc = lcm.LCM(self.lcm_url) if self.lcm_url else lcm.LCM()
        self.latest_actual_msg = None
        self.latest_final_target_msg = None
        self.latest_debug_msg = None

        self._lock = threading.Lock()
        self._running = False
        self._reposition_trigger_event = threading.Event()
        self.handled_repositioning = False
        self.prev_is_c3 = None

        # Experiment termination: no further queries once the object first
        # reaches the stop tolerance of the final goal, or once
        # max_repositions repositions have completed (the controller entered
        # C3 mode / PD playback; failed or timed-out queries do not count).
        self.max_repositions = getattr(args, "max_repositions", None)
        if self.max_repositions is None:
            self.max_repositions = self.default_max_repositions()
        self.completed_repositions = 0
        self.experiment_stop_reason = None
        self._final_goal_poses = None
        self._latest_object_poses = {}
        self.stop_tolerance = self.default_stop_tolerance()
        pos_tol = getattr(args, "stop_position_tolerance", None)
        rot_tol = getattr(args, "stop_orientation_tolerance", None)
        if pos_tol is not None or rot_tol is not None:
            base_tol = self.stop_tolerance or {"position": float("inf"), "orientation": float("inf")}
            self.stop_tolerance = {
                "position": base_tol["position"] if pos_tol is None else pos_tol,
                "orientation": base_tol["orientation"] if rot_tol is None else rot_tol,
            }
            if self.stop_tolerance["position"] < 0 or self.stop_tolerance["orientation"] < 0:
                self.stop_tolerance = None
        if self.stop_tolerance:
            print(f"[Config] Stop querying once every object is within "
                  f"{self.stop_tolerance['position']:.4f} m / {self.stop_tolerance['orientation']:.3f} rad "
                  f"of its final goal (object channels: {self.object_state_channels})")
        print(f"[Config] Reposition limit: "
              f"{self.max_repositions if self.max_repositions else 'unlimited'}")

    def default_max_repositions(self):
        """Completed repositions after which the experiment ends (0: no limit)."""
        return 15 if getattr(self, "demo_name", None) == "block_ramp" else 20

    def default_stop_tolerance(self):
        """Tight goal tolerance (3D position m, orientation rad) that ends an
        experiment, or None. block_ramp: 2 cm / 0.1 rad."""
        if getattr(self, "demo_name", None) == "block_ramp":
            return {"position": 0.02, "orientation": 0.1}
        return None

    def reposition_budget_status(self, prompt):
        """A line with the repositions used so far, appended to prompts that
        state a reposition budget (a line starting with "Budget:")."""
        if not getattr(self, "max_repositions", 0) or "\nBudget:" not in "\n" + prompt:
            return ""
        with self._lock:
            used = self.completed_repositions
        remaining = max(0, self.max_repositions - used)
        return (f"\n\nRepositions used so far: {used} of {self.max_repositions} "
                f"({remaining} remaining, including this proposal).")

    def context_reset_due(self):
        """Token-based context reset. Anthropic models and the CLI backends
        (codex / claude CLI, any provider) keep their context: the CLI manages
        its own conversation window."""
        if getattr(self, "provider", None) == "anthropic":
            return False
        if getattr(self, "llm_backend", None) == "cli":
            return False
        return (self.context_token_count >= self.context_limit_tokens
                or self.active_context_tokens >= self.context_limit_tokens)

    def stop_experiment(self, reason, detail=""):
        """Ends the experiment: no further LLM queries or new proposals."""
        with self._lock:
            if self.experiment_stop_reason is not None:
                return
            self.experiment_stop_reason = reason
            self.handled_repositioning = True
            self._reposition_trigger_event.clear()
            completed = self.completed_repositions
        print("\n" + "=" * 60)
        print(f"[Experiment] STOPPED ({reason}): {detail}. No further LLM queries.")
        print("=" * 60 + "\n")
        self._publish_query_timing(
            self.QUERY_TIMING_STOP,
            stop_reason={"tolerance": 1, "reposition_limit": 2}.get(reason, 0),
            completed_repositions=completed)

    def _on_query_timing(self, channel, data):
        msg = dairlib.lcmt_c3_state.decode(data)
        values = dict(zip(msg.state_names, msg.state))
        if int(round(values.get("phase", -1))) != self.QUERY_TIMING_STOP:
            return
        with self._lock:
            if self.experiment_stop_reason is not None:
                return  # includes this client's own record
            self.experiment_stop_reason = "external"
            self.handled_repositioning = True
            self._reposition_trigger_event.clear()
        self.broadcaster.stop()
        print("\n[Experiment] STOPPED by an external stop record "
              f"(reason code {values.get('stop_reason')}). No further LLM queries.\n")

    def _on_object_state(self, channel, data):
        if self.experiment_stop_reason is not None or not self.stop_tolerance:
            return
        msg = dairlib.lcmt_object_state.decode(data)
        if len(msg.position) != 7:
            return
        with self._lock:
            self._latest_object_poses[channel] = (np.asarray(msg.position[:4]), np.asarray(msg.position[4:7]))
            goals = self._final_goal_poses
            poses = [self._latest_object_poses.get(ch) for ch in self.object_state_channels]
        if goals is None or any(p is None for p in poses) or len(goals) < len(poses):
            return
        worst_pos = worst_rot = 0.0
        for (q, p), (q_goal, p_goal) in zip(poses, goals):
            worst_pos = max(worst_pos, float(np.linalg.norm(p - p_goal)))
            dot = abs(float(np.dot(q / np.linalg.norm(q), q_goal / np.linalg.norm(q_goal))))
            worst_rot = max(worst_rot, 2.0 * float(np.arccos(min(1.0, dot))))
        if worst_pos <= self.stop_tolerance["position"] and worst_rot <= self.stop_tolerance["orientation"]:
            self.broadcaster.stop()
            self.stop_experiment(
                "tolerance", f"object within {worst_pos:.4f} m / {worst_rot:.3f} rad of the final goal")

    def load_sampling_z_height(self):
        """Loads z_height from sampling_params.yaml, defaulting to 0.002 if missing."""
        z = 0.002
        if self.sampling_params_path and op.exists(self.sampling_params_path):
            try:
                with open(self.sampling_params_path, "r") as f:
                    samp_cfg = yaml.safe_load(f)
                    if samp_cfg and "z_height" in samp_cfg:
                        z = float(samp_cfg["z_height"])
            except Exception as e:
                print(f"[Warning] Error reading {self.sampling_params_path}: {e}")
        return z

    def load_c3_limits(self, prompt_text=None):
        """Loads controller limits from its active C3 parameter file.

        The parameter file governs the controller's feasible workspace, so it
        must take precedence over descriptive prompt text.  Prompt extraction
        is retained only as a compatibility fallback when no parameter-file
        limit is available.
        """
        workspace_limits = None
        robot_radius_limits = None
        if self.c3plus_options_path and op.exists(self.c3plus_options_path):
            try:
                with open(self.c3plus_options_path, "r") as f:
                    cfg = yaml.safe_load(f)
                    if cfg:
                        workspace_limits = cfg.get("workspace_limits", None)
                        robot_radius_limits = cfg.get("robot_radius_limits", None)
            except Exception as e:
                print(f"[Warning] Error reading limits from {self.c3plus_options_path}: {e}")

        # Keep legacy/custom prompts usable when a demo has no controller
        # limits in YAML, but never let a prompt override those limits.
        if workspace_limits is None and robot_radius_limits is None:
            text = prompt_text
            if not text and hasattr(self, "prompt_base_template"):
                text = self.prompt_base_template
            if text:
                workspace_limits, robot_radius_limits = extract_limits_from_prompt(text)

        buffer = getattr(self, "workspace_buffer", 0.01)
        if buffer:
            workspace_limits, robot_radius_limits = apply_limits_buffer(
                workspace_limits, robot_radius_limits, buffer=buffer
            )
        return workspace_limits, robot_radius_limits

    def load_sample_clearance(self, prompt_text=None):
        """Loads minimum sample clearance from prompt text if specified (e.g. 0.03),
        or from --min-sample-clearance CLI arg if explicitly provided,
        or defaults to 0.03 (1 cm clearance for the 0.0195 m end-effector ball)."""
        text = prompt_text
        if not text and hasattr(self, "prompt_base_template"):
            text = self.prompt_base_template

        if text:
            val = extract_clearance_from_prompt(text)
            if val is not None:
                return val

        arg_val = getattr(self.args, "min_sample_clearance", None)
        if arg_val is not None:
            return float(arg_val)

        return 0.03

    def parse_response(self, text, num_objects=None, prompt_type=None):
        if not text:
            return None
        if num_objects is None:
            num_objects = getattr(self, "num_objects", 2)
        prompt_type = prompt_type or getattr(self, "prompt_type", None)
        if prompt_type == "anything":
            # Accept the parser's zero- and one-based labels, but reject extra
            # objects rather than silently discarding their returned subgoals.
            label_text = re.sub(r"[*`]", "", text)
            labels = {int(i) for i in re.findall(
                r"\b(?:object|obj)[\s_]*(\d+)(?:\s*\([^)]*\))?[\s_]*"
                r"(?:goal[\s_]*)?(?:orientation|position)\b", label_text, re.IGNORECASE)}
            if labels and labels not in (set(range(num_objects)), set(range(1, num_objects + 1))):
                return None
        parsed = parse_llm_response(text, num_objects=num_objects, prompt_type=prompt_type,
                                    num_end_effectors=getattr(self, "num_end_effectors", 1))
        if parsed is not None and prompt_type == "anything" and (
            len(parsed["objects_quat"]) != num_objects or len(parsed["objects_pos"]) != num_objects
        ):
            return None
        return parsed

    def parse_controller_state(self, state):
        return parse_state_vector(state, num_end_effectors=self.num_end_effectors)

    def create_clear_sample_message(self):
        return create_sample_message(np.zeros(3 * self.num_end_effectors),
                                     num_end_effectors=self.num_end_effectors)

    def publish_llm_messages(self, parsed_llm, sample_msg, subgoal_msg):
        self.broadcaster.start_broadcasting(sample_msg, subgoal_msg)

    def _on_debug(self, channel, data):
        msg = dairlib.lcmt_sampling_c3_debug.decode(data)
        stop_broadcaster = False
        reposition_limit_reached = False
        with self._lock:
            self.latest_debug_msg = msg
            if self.experiment_stop_reason is not None:
                self.prev_is_c3 = msg.is_c3_mode
                return
            # A reposition is complete when the controller enters C3 mode
            # (PD: playback), i.e. every end effector reached its sample.
            if msg.is_c3_mode and self.prev_is_c3 is not True:
                self.completed_repositions += 1
                print(f"[LCM] Reposition {self.completed_repositions} complete"
                      + (f" (limit {self.max_repositions})" if self.max_repositions else ""))
            # 6: the reposition timed out; 7: a C3 stage ended because its solve
            # failed (the hand froze). Both need a new proposal.
            timed_out = not msg.is_c3_mode and msg.mode_switch_reason in (6, 7)
            new_timeout = timed_out and not getattr(self, "_reposition_timeout_active", False)
            self._reposition_timeout_active = timed_out
            if new_timeout:
                print("[LCM] " + ("Reposition timed out" if msg.mode_switch_reason == 6
                                  else "C3 solve failed; the hand froze")
                      + "; requesting a new LLM proposal.")
                self.handled_repositioning = False
                stop_broadcaster = True
            is_c3 = msg.is_c3_mode
            prev_c3 = self.prev_is_c3
            self.prev_is_c3 = is_c3

            if is_c3:
                # Controller is running in C3 mode; reset handled flag so next reposition triggers.
                # Do NOT stop broadcasting here: continue broadcasting sample and subgoal during C3 mode.
                if self.handled_repositioning:
                    print("[LCM] Controller transitioned to C3 mode.")
                    self.handled_repositioning = False
                    self._reposition_trigger_event.clear()
            else:
                # Controller is in repositioning mode
                # Mode transitions and timeout episodes request a fresh proposal.
                if prev_c3 is True:
                    print("\n" + "=" * 60)
                    print("[LCM] Controller transitioned from C3 mode -> REPOSITIONING MODE!")
                    print("=" * 60)
                    stop_broadcaster = True

                if (not self.handled_repositioning and self.max_repositions
                        and self.completed_repositions >= self.max_repositions):
                    reposition_limit_reached = True
                    stop_broadcaster = True
                elif not self.handled_repositioning:
                    if prev_c3 is not True:
                        print("\n" + "=" * 60)
                        print("[LCM] Controller ENTERED REPOSITIONING MODE!")
                        print("=" * 60)
                    self.handled_repositioning = True
                    self._reposition_trigger_event.set()
                    if prev_c3 is True:
                        stop_broadcaster = True

        if stop_broadcaster and self.broadcaster.is_broadcasting:
            print("[LCM] Stopping broadcaster because a new repositioning proposal is required.")
            self.broadcaster.stop()
        if reposition_limit_reached:
            self.stop_experiment("reposition_limit",
                                 f"{self.completed_repositions} repositions completed")

    def _on_actual(self, channel, data):
        msg = dairlib.lcmt_c3_state.decode(data)
        with self._lock:
            self.latest_actual_msg = msg

    def _on_final_target(self, channel, data):
        msg = dairlib.lcmt_c3_state.decode(data)
        goals = None
        try:
            parsed = self.parse_controller_state(msg.state)
            goals = [(np.asarray(o["quaternion_wxyz"]), np.asarray(o["position_xyz"]))
                     for o in parsed.get("objects", [])] or None
        except Exception:
            pass
        with self._lock:
            self.latest_final_target_msg = msg
            if goals is not None:
                self._final_goal_poses = goals

    def reset_context(self, reason=""):
        """Resets the conversation context window and token count."""
        with self._lock:
            if reason:
                print("\n" + "=" * 60)
                print(f"[Context Reset] {reason}. Resetting conversation context window.")
                print("=" * 60 + "\n")
            else:
                print("\n[Context Reset] Resetting conversation context window.\n")
            self.conversation_history = []
            self.last_response_id = None
            self.context_token_count = 0
            self.active_context_tokens = 0
            if hasattr(self, "token_logger") and self.token_logger:
                self.context_start_session_tokens = self.token_logger.session_total_tokens

    def is_first_prompt_in_context(self):
        """Returns whether the next request starts a fresh context window."""
        return not self.conversation_history and self.last_response_id is None

    def response_parser_for_request(self, actual_state):
        """Adapters can bind geometry validation to this request's observation."""
        return self.parse_response

    # build_prompt writes object poses with 4 decimals ("{:.4f}").
    PROMPT_POSE_DECIMALS = 4

    def request_object_poses(self, actual_parsed):
        """The object poses the sample clearance check uses for this request.

        Samples are checked against the state given to the LLM, i.e. the
        measurement embedded in the prompt (noisy, when pose noise is on) at
        the precision it was printed, never the current object state: LCM
        keeps receiving while the LLM answers (and across reprompts), and a
        newer measurement would reject a sample the LLM could not have known
        was too close. A deep copy, so later updates cannot reach it.
        """
        def printed(values):
            return [float(f"{v:.{self.PROMPT_POSE_DECIMALS}f}") for v in values]

        poses = copy.deepcopy((actual_parsed or {}).get("objects", []))
        for pose in poses:
            for key in ("position_xyz", "quaternion_wxyz"):
                if key in pose:
                    pose[key] = printed(pose[key])
        return poses

    def build_system_context(self, include_obj=True):
        """Geometry for the first message, with an extension point for robots."""
        return format_object_files_context_str(
            self.object_contexts, include_obj=include_obj,
            env_contexts=getattr(self, "env_contexts", None))

    def build_prompt(self, template_or_actual, actual_or_final=None, final_parsed=None):
        """Populates the prompt template with current object poses and final goals."""
        if isinstance(template_or_actual, str):
            prompt = template_or_actual
            actual_parsed = actual_or_final
        else:
            prompt = self.prompt_base_template
            actual_parsed = template_or_actual
            final_parsed = actual_or_final

        # Populate object names and poses
        for i in range(self.num_objects):
            obj_name = self.object_contexts[i]["object_name"]
            prompt = prompt.replace(f"{{object {i}}}", obj_name)

            # Default poses
            if getattr(self, "prompt_type", None) == "3d_printer":
                default_q_act = [0.5, 0.5, -0.5, 0.5]
                default_p_act = [0.3551, 0.1829, 0.0210]
                default_q_goal = [0.5, -0.5, 0.5, 0.5]
                default_p_goal = [0.4778, -0.1088, 0.0781]
            elif getattr(self, "prompt_type", None) == "block_ramp":
                default_q_act = [1.0, 0.0, 0.0, 0.0]
                default_p_act = [0.355, 0.20, 0.011]
                default_q_goal = [1.0, 0.0, 0.0, 0.0]
                default_p_goal = [0.48, -0.28, 0.1789]
            else:
                default_q_act = [1.0, 0.0, 0.0, 0.0]
                default_p_act = [0.5, 0.0, 0.0]
                default_q_goal = [1.0, 0.0, 0.0, 0.0]
                default_p_goal = [0.5, 0.0, 0.0]

            # Current pose
            actual_objects = (actual_parsed or {}).get("objects", [])
            if i < len(actual_objects):
                q_act = actual_objects[i]["quaternion_wxyz"]
                p_act = actual_objects[i]["position_xyz"]
            else:
                q_act = default_q_act
                p_act = default_p_act

            prompt = prompt.replace(
                f"{{object {i} orientation}}",
                f"[{q_act[0]:.4f}, {q_act[1]:.4f}, {q_act[2]:.4f}, {q_act[3]:.4f}]"
            )
            prompt = prompt.replace(
                f"{{object {i} position}}",
                f"[{p_act[0]:.4f}, {p_act[1]:.4f}, {p_act[2]:.4f}]"
            )

            # Final goal pose
            if final_parsed and i < len(final_parsed.get("objects", [])):
                q_goal = final_parsed["objects"][i]["quaternion_wxyz"]
                p_goal = final_parsed["objects"][i]["position_xyz"]
            elif self.fallback_goals and i < len(self.fallback_goals.get("positions", [])):
                p_goal = self.fallback_goals["positions"][i]
                q_goal = self.fallback_goals["orientations"][i] if i < len(self.fallback_goals.get("orientations", [])) else default_q_goal
            else:
                q_goal = default_q_goal
                p_goal = default_p_goal

            prompt = prompt.replace(
                f"{{object {i} final orientation goal}}",
                f"[{q_goal[0]:.4f}, {q_goal[1]:.4f}, {q_goal[2]:.4f}, {q_goal[3]:.4f}]"
            )
            prompt = prompt.replace(
                f"{{object {i} final position goal}}",
                f"[{p_goal[0]:.4f}, {p_goal[1]:.4f}, {p_goal[2]:.4f}]"
            )

        # Populate Jacktoy-specific placeholders
        jack_objs = actual_parsed.get("objects", []) if actual_parsed else []
        if len(jack_objs) > 0:
            q_jack_act = jack_objs[0]["quaternion_wxyz"]
            p_jack_act = jack_objs[0]["position_xyz"]
        else:
            q_jack_act = [1.0, 0.0, 0.0, 0.0]
            p_jack_act = [0.4, 0.3, 0.03]

        if final_parsed and len(final_parsed.get("objects", [])) > 0:
            q_jack_goal = final_parsed["objects"][0]["quaternion_wxyz"]
            p_jack_goal = final_parsed["objects"][0]["position_xyz"]
        elif self.fallback_goals and len(self.fallback_goals.get("positions", [])) > 0:
            p_jack_goal = self.fallback_goals["positions"][0]
            q_jack_goal = self.fallback_goals["orientations"][0] if len(self.fallback_goals.get("orientations", [])) > 0 else [1.0, 0.0, 0.0, 0.0]
        else:
            q_jack_goal = [1.0, 0.0, 0.0, 0.0]
            p_jack_goal = [0.45, 0.2, 0.032]

        prompt = prompt.replace(
            "{jack orientation}",
            f"[{q_jack_act[0]:.4f}, {q_jack_act[1]:.4f}, {q_jack_act[2]:.4f}, {q_jack_act[3]:.4f}]"
        )
        prompt = prompt.replace(
            "{jack position}",
            f"[{p_jack_act[0]:.4f}, {p_jack_act[1]:.4f}, {p_jack_act[2]:.4f}]"
        )
        prompt = prompt.replace(
            "{jack final orientation goal}",
            f"[{q_jack_goal[0]:.4f}, {q_jack_goal[1]:.4f}, {q_jack_goal[2]:.4f}, {q_jack_goal[3]:.4f}]"
        )
        prompt = prompt.replace(
            "{jack final position goal}",
            f"[{p_jack_goal[0]:.4f}, {p_jack_goal[1]:.4f}, {p_jack_goal[2]:.4f}]"
        )
        prompt = prompt.replace(
            "jack final position goal}",
            f"[{p_jack_goal[0]:.4f}, {p_jack_goal[1]:.4f}, {p_jack_goal[2]:.4f}]"
        )

        # Populate Cone-specific placeholders (for 3d_printer if prompt uses named placeholders)
        cone_objs = actual_parsed.get("objects", []) if actual_parsed else []
        if len(cone_objs) > 0:
            q_cone_act = cone_objs[0]["quaternion_wxyz"]
            p_cone_act = cone_objs[0]["position_xyz"]
        else:
            q_cone_act = [0.5, 0.5, -0.5, 0.5]
            p_cone_act = [0.3551, 0.1829, 0.0210]

        if final_parsed and len(final_parsed.get("objects", [])) > 0:
            q_cone_goal = final_parsed["objects"][0]["quaternion_wxyz"]
            p_cone_goal = final_parsed["objects"][0]["position_xyz"]
        elif self.fallback_goals and len(self.fallback_goals.get("positions", [])) > 0:
            p_cone_goal = self.fallback_goals["positions"][0]
            q_cone_goal = self.fallback_goals["orientations"][0] if len(self.fallback_goals.get("orientations", [])) > 0 else [0.5, -0.5, 0.5, 0.5]
        else:
            q_cone_goal = [0.5, -0.5, 0.5, 0.5]
            p_cone_goal = [0.4778, -0.1088, 0.0781]

        prompt = prompt.replace(
            "{cone orientation}",
            f"[{q_cone_act[0]:.4f}, {q_cone_act[1]:.4f}, {q_cone_act[2]:.4f}, {q_cone_act[3]:.4f}]"
        )
        prompt = prompt.replace(
            "{cone position}",
            f"[{p_cone_act[0]:.4f}, {p_cone_act[1]:.4f}, {p_cone_act[2]:.4f}]"
        )
        prompt = prompt.replace(
            "{cone final orientation goal}",
            f"[{q_cone_goal[0]:.4f}, {q_cone_goal[1]:.4f}, {q_cone_goal[2]:.4f}, {q_cone_goal[3]:.4f}]"
        )
        prompt = prompt.replace(
            "{cone final position goal}",
            f"[{p_cone_goal[0]:.4f}, {p_cone_goal[1]:.4f}, {p_cone_goal[2]:.4f}]"
        )

        # Populate Ramp pose placeholders (for 3d_printer)
        prompt = populate_ramp_pose(
            prompt,
            ramp_position=getattr(self, "ramp_position", None),
            ramp_orientation=getattr(self, "ramp_orientation", None),
        )

        # Populate End-Effector position placeholders
        ee_pos = actual_parsed.get("ee_position") if actual_parsed else None
        prompt = populate_ee_pose(prompt, ee_position=ee_pos)

        if getattr(self, "demo_name", None) == "T_in_hole":
            hole = next(env for env in self.env_contexts if env["env_name"] == "T_hole")
            prompt = prompt.replace("{hole position}", json.dumps(hole["position_xyz"]))
            prompt = prompt.replace("{hole orientation}", json.dumps(hole["quaternion_wxyz"]))
            prompt = prompt.replace("{end-effector z height}", f"{self.load_sampling_z_height():g}")
            prompt = prompt.replace("{workspace limits}", format_limits_summary(self.workspace_limits, self.robot_radius_limits))

        if getattr(self, "num_end_effectors", 1) > 1:
            prompt += "\n\n" + self.response_format
        return prompt

    # Phases of LLM_QUERY_TIMING messages (lcmt_c3_state with named values;
    # utime is the wall-clock publish time in microseconds).
    # Phase 3 marks the end of the experiment (stop_reason 1: object within
    # the stop tolerance, 2: reposition limit).
    QUERY_TIMING_START, QUERY_TIMING_END, QUERY_TIMING_RESPONSE_SENT, QUERY_TIMING_STOP = 0, 1, 2, 3
    # End records also carry the query's API cost and tokens (all attempts,
    # including reprompts; TokenLogger's estimate).
    QUERY_TIMING_FIELDS = ("query_index", "phase", "success", "api_query_s",
                           "prompt_build_s", "event_total_s", "stop_reason",
                           "completed_repositions", "cost_usd", "prompt_tokens",
                           "completion_tokens", "total_tokens")

    def _publish_query_timing(self, phase, utime=None, **values):
        """Publishes one LLM_QUERY_TIMING record; never interrupts a query."""
        try:
            values = dict(values, query_index=getattr(self, "_query_timing_index", 0), phase=phase)
            msg = dairlib.lcmt_c3_state()
            msg.utime = int(time.time() * 1e6) if utime is None else int(utime)
            msg.state_names = list(self.QUERY_TIMING_FIELDS)
            msg.state = [float(values.get(name, float("nan"))) for name in msg.state_names]
            msg.num_states = len(msg.state)
            self.lc.publish(getattr(self, "query_timing_channel", "LLM_QUERY_TIMING"), msg.encode())
        except Exception as e:  # timing is diagnostic only
            print(f"[Warning] Could not publish query timing: {e}")

    def handle_repositioning_event(self):
        """Runs one LLM query, bracketed by LLM_QUERY_TIMING start/end records."""
        if self.experiment_stop_reason is not None:
            print(f"[Query] Experiment stopped ({self.experiment_stop_reason}); not querying.")
            return
        self._query_timing_index = getattr(self, "_query_timing_index", 0) + 1
        self._query_timing = {"success": 0}
        t_start = time.time()
        usage_fields = ("session_cost_usd", "session_prompt_tokens",
                        "session_completion_tokens", "session_total_tokens")
        token_logger = getattr(self, "token_logger", None)
        usage0 = [getattr(token_logger, f, 0) for f in usage_fields]
        self._publish_query_timing(self.QUERY_TIMING_START, utime=t_start * 1e6)
        try:
            return self._handle_repositioning_event()
        finally:
            t_end = time.time()
            usage = [getattr(token_logger, f, 0) - u0 for f, u0 in zip(usage_fields, usage0)]
            self._publish_query_timing(
                self.QUERY_TIMING_END, utime=t_end * 1e6, event_total_s=t_end - t_start,
                cost_usd=usage[0], prompt_tokens=usage[1], completion_tokens=usage[2],
                total_tokens=usage[3], **self._query_timing)

    def _handle_repositioning_event(self):
        """Executes the LLM querying and message broadcasting pipeline."""
        t_event_start = time.time()

        # 1. Stop any active broadcast immediately and clear sample target on controller
        self.broadcaster.stop()
        clear_sample_msg = self.create_clear_sample_message()
        self.lc.publish(self.sample_channel, clear_sample_msg.encode())

        # 2. Extract current object poses
        print("[Query] Waiting briefly for latest state messages...")
        time.sleep(0.1)

        with self._lock:
            act_msg = self.latest_actual_msg
            fin_msg = self.latest_final_target_msg

        if act_msg is None:
            print("[Warning] No C3_ACTUAL message received yet. Waiting up to 1.0s...")
            t_wait = time.time()
            while (time.time() - t_wait) < 1.0:
                time.sleep(0.02)
                with self._lock:
                    act_msg = self.latest_actual_msg
                if act_msg is not None:
                    break

        if act_msg is None:
            print("[Error] Cannot proceed without C3_ACTUAL state.")
            with self._lock:
                self.handled_repositioning = False
            return

        actual_parsed = self.parse_controller_state(act_msg.state)
        print(f"[Query] Extracted current poses for {len(actual_parsed.get('objects', []))} object(s):")
        for obj in actual_parsed.get("objects", []):
            idx = obj["object_index"]
            q = obj["quaternion_wxyz"]
            p = obj["position_xyz"]
            print(f"  Object {idx} pos=[{p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}], quat=[{q[0]:.4f}, {q[1]:.4f}, {q[2]:.4f}, {q[3]:.4f}]")

        # Extract final target
        final_parsed = self.parse_controller_state(fin_msg.state) if fin_msg is not None else None
        if final_parsed:
            print(f"[Query] Extracted final target goals for {len(final_parsed.get('objects', []))} object(s):")
            for obj in final_parsed.get("objects", []):
                idx = obj["object_index"]
                q = obj["quaternion_wxyz"]
                p = obj["position_xyz"]
                print(f"  Object {idx} target pos=[{p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}], quat=[{q[0]:.4f}, {q[1]:.4f}, {q[2]:.4f}, {q[3]:.4f}]")
        else:
            print("[Query] Final target channel message not yet received; using fallback configuration.")

        # 3. Context Window Management: check context limits & pick prompt template
        if hasattr(self, "token_logger") and self.token_logger:
            self.context_token_count = self.token_logger.session_total_tokens - self.context_start_session_tokens

        if self.context_reset_due():
            self.reset_context(
                f"Context accumulated {self.context_token_count:,} tokens (>= {self.context_limit_tokens:,} limit)"
            )

        is_first_prompt = self.is_first_prompt_in_context()
        selected_template = self.prompt_base_template if is_first_prompt else self.prompt_update_template
        prompt_type = "model_prompt_base" if is_first_prompt else "model_prompt_update"
        is_base = (prompt_type == "model_prompt_base")
        resp_chain_str = f", previous_response_id: {self.last_response_id[:16]}..." if self.last_response_id else ", initial prompt"
        print(f"[Context] Repositioning event #{self.event_count + 1}: prompt type = {prompt_type} "
              f"(active history: {len(self.conversation_history)} msgs, current context tokens: {self.context_token_count:,}{resp_chain_str}, "
              f"OBJ files: {'included' if is_base else 'retained from first prompt'})")

        self.event_count += 1
        t_prompt_build_start = time.time()
        context_str = self.build_system_context(include_obj=is_base)
        task_prompt = self.build_prompt(selected_template, actual_parsed, final_parsed)
        task_prompt += self.reposition_budget_status(task_prompt)
        # The provider's surface checks and any adapter's path checks must
        # share the request observation (the state in this prompt), never a
        # later LCM/simulation state.
        response_parser = self.response_parser_for_request(actual_parsed)
        request_object_poses = self.request_object_poses(actual_parsed)
        t_prompt_build = time.time() - t_prompt_build_start
        self._query_timing["prompt_build_s"] = t_prompt_build

        # 4. Query LLM with reprompting and context retention
        t_query_start = time.time()
        # The first prompt in a context (the base prompt) gets its own output
        # limit; every later prompt in the context uses --max-tokens.
        first_max_tokens = getattr(self.args, "first_max_tokens", None)
        max_tokens = (first_max_tokens if is_base and first_max_tokens
                      else getattr(self.args, "max_tokens", DEFAULT_OUTPUT_TOKENS))
        print(f"[Context] Output token limit for this prompt: {max_tokens} "
              f"({'first prompt in context' if is_base else 'later prompt in context'})")
        # Reload limits and clearance dynamically.  Only the planar anything
        # demo reads sampling z_height; 3D samples retain the LLM-provided z.
        self.workspace_limits, self.robot_radius_limits = self.load_c3_limits(prompt_text=selected_template)
        self.min_sample_clearance = self.load_sample_clearance(prompt_text=selected_template)
        if self.prompt_type in ("anything", "T_in_hole"):
            self.z_height = self.load_sampling_z_height()
        if self.provider in ("anthropic", "google"):
            query_fn = (query_google_with_reprompt if self.provider == "google"
                        else query_anthropic_with_reprompt)
            parsed_llm = query_fn(
                client=getattr(self, "anthropic_client", None),
                model=self.model,
                system_context=context_str,
                user_prompt=task_prompt,
                conversation_history=self.conversation_history,
                service_tier=self.service_tier,
                num_objects=self.num_objects,
                max_reprompts=self.args.max_reprompts,
                max_tokens=max_tokens,
                reasoning_effort=self.reasoning_effort,
                fallbacks=getattr(self, "anthropic_fallbacks", "default"),
                backend=getattr(self, "llm_backend", "api"),
                session_id=self.last_response_id,
                request_timeout=getattr(self.args, "request_timeout", 600),
                event_idx=self.event_count,
                token_logger=self.token_logger,
                workspace_limits=self.workspace_limits,
                robot_radius_limits=self.robot_radius_limits,
                z_height=self.z_height,
                include_obj=is_base,
                object_poses=request_object_poses,
                object_meshes=self.object_meshes,
                env_meshes=getattr(self, "env_meshes", None),
                min_sample_clearance=self.min_sample_clearance,
                prompt_type=self.prompt_type,
                state_from_images_only=getattr(self, "state_from_images_only", False),
                response_parser=response_parser,
                response_format=getattr(self, "response_format", None),
                reasoning_trace_logger=getattr(self, "reasoning_trace_logger", None),
            )
        elif self.provider == "openai":
            if getattr(self, "llm_backend", "api") != "cli" and not self.api_key:
                self.api_key = resolve_openai_api_key(
                    getattr(self.args, "api_key", None), getattr(self.args, "api_key_file", None)
                )
                if not self.api_key:
                    print("[Error] Cannot query OpenAI without API key. Set OPENAI_API_KEY or pass --api-key.")
                    with self._lock:
                        self.handled_repositioning = False
                    return
            parsed_llm = query_openai_with_reprompt(
                api_key=self.api_key,
                model=self.model,
                system_context=context_str,
                user_prompt=task_prompt,
                conversation_history=self.conversation_history,
                last_response_id=self.last_response_id,
                service_tier=self.service_tier,
                api_base=self.api_base,
                num_objects=self.num_objects,
                max_reprompts=self.args.max_reprompts,
                max_tokens=max_tokens,
                reasoning_effort=self.reasoning_effort,
                event_idx=self.event_count,
                token_logger=self.token_logger,
                workspace_limits=self.workspace_limits,
                robot_radius_limits=self.robot_radius_limits,
                z_height=self.z_height,
                include_obj=is_base,
                object_poses=request_object_poses,
                object_meshes=self.object_meshes,
                env_meshes=getattr(self, "env_meshes", None),
                min_sample_clearance=self.min_sample_clearance,
                prompt_type=self.prompt_type,
                state_from_images_only=getattr(self, "state_from_images_only", False),
                response_parser=response_parser,
                response_format=getattr(self, "response_format", None),
                request_timeout=getattr(self.args, "request_timeout", 600),
                reasoning_trace_logger=getattr(self, "reasoning_trace_logger", None),
                backend=getattr(self, "llm_backend", "api"),
            )
        else:
            parsed_llm = query_ollama_with_reprompt(
                ollama_url=self.args.ollama_url,
                model=self.model,
                system_context=context_str,
                user_prompt=task_prompt,
                conversation_history=self.conversation_history,
                num_objects=self.num_objects,
                max_reprompts=self.args.max_reprompts,
                num_ctx=self.args.num_ctx,
                num_gpu=getattr(self.args, "num_gpu", None),
                max_tokens=max_tokens,
                event_idx=self.event_count,
                token_logger=self.token_logger,
                workspace_limits=self.workspace_limits,
                robot_radius_limits=self.robot_radius_limits,
                z_height=self.z_height,
                include_obj=is_base,
                object_poses=request_object_poses,
                object_meshes=self.object_meshes,
                env_meshes=getattr(self, "env_meshes", None),
                min_sample_clearance=self.min_sample_clearance,
                prompt_type=self.prompt_type,
                state_from_images_only=getattr(self, "state_from_images_only", False),
                response_parser=response_parser,
                response_format=getattr(self, "response_format", None),
                reasoning_trace_logger=getattr(self, "reasoning_trace_logger", None),
            )
        t_query = time.time() - t_query_start
        self._query_timing["api_query_s"] = t_query

        if parsed_llm is None:
            print("[Error] Failed to obtain valid format from LLM.")
            if hasattr(self, "token_logger") and self.token_logger:
                self.context_token_count = self.token_logger.session_total_tokens - self.context_start_session_tokens
            with self._lock:
                self.handled_repositioning = False
            return

        # Update conversation context history, last response ID, and context token count
        self.conversation_history = parsed_llm.get("updated_history", self.conversation_history)
        self.last_response_id = parsed_llm.get("response_id", self.last_response_id)

        # Track cumulative tokens in current context and active prompt tokens
        if hasattr(self, "token_logger") and self.token_logger:
            self.context_token_count = self.token_logger.session_total_tokens - self.context_start_session_tokens
        else:
            self.context_token_count += parsed_llm.get("call_total_tokens", parsed_llm.get("context_tokens", 0))

        usage = parsed_llm.get("token_usage", {})
        self.active_context_tokens = usage.get("prompt_tokens", parsed_llm.get("context_tokens", 0))

        print(f"[Context] Updated context window: {len(self.conversation_history)} messages, "
              f"active prompt: {self.active_context_tokens:,} tokens | "
              f"accumulated in context: {self.context_token_count:,} tokens (limit: {self.context_limit_tokens:,})")

        # Check if context window has reached or exceeded token limit
        if self.context_reset_due():
            self.reset_context(
                f"Context accumulated {self.context_token_count:,} tokens (>= {self.context_limit_tokens:,} limit)"
            )

        sample_xy = parsed_llm["sample_xy"]
        sample_z = parsed_llm.get("sample_z")
        objects_pos = parsed_llm["objects_pos"]
        objects_quat = parsed_llm["objects_quat"]

        # 5. Build LCM messages matching publish_llm_subgoal_and_sample.py
        # Spatial demos require the model to return z; planar demos may use the
        # sampling parameter's fixed height.
        if self.prompt_type in SPATIAL_PROMPT_TYPES:
            if sample_z is None:
                raise ValueError(
                    f"{self.prompt_type} requires a 3D sample location [x, y, z] returned by the model"
                )
            sample_3d = [sample_xy[0], sample_xy[1], sample_z]
            z_source = f"model-returned z={sample_z:.4f}"
        else:
            sample_3d = [sample_xy[0], sample_xy[1], sample_z if sample_z is not None else self.z_height]
            z_source = f"model-returned z={sample_z:.4f}" if sample_z is not None else f"sampling_params.z_height={self.z_height:.4f}"

        sample_3d = parsed_llm.get("samples_xyz", sample_3d)
        sample_msg = create_sample_message(sample_3d, num_end_effectors=self.num_end_effectors)
        subgoal_msg = create_subgoal_message(objects_pos=objects_pos, objects_quat=objects_quat,
                                             ee_pos=sample_3d if self.num_end_effectors > 1 else None, num_end_effectors=self.num_end_effectors)

        print("\n" + "=" * 50)
        print("[Query] Generated LCM Messages:")
        print(f"  Sample Target [x, y, z]: {sample_msg.state} ({z_source})")
        print(f"  Subgoal EE Pos [x, y, z]: {subgoal_msg.state[0:3]}")
        for i in range(len(objects_pos)):
            q = subgoal_msg.state[3*self.num_end_effectors + 7*i : 3*self.num_end_effectors + 7*i + 4]
            p = subgoal_msg.state[3*self.num_end_effectors + 7*i + 4 : 3*self.num_end_effectors + 7*i + 7]
            print(f"  Object {i} Goal: pos=[{p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}], quat=[{q[0]:.4f}, {q[1]:.4f}, {q[2]:.4f}, {q[3]:.4f}]")
        print("=" * 50 + "\n")

        # 6. Start broadcasting messages
        if self.experiment_stop_reason is not None:
            print(f"[Query] Experiment stopped ({self.experiment_stop_reason}) during the query; "
                  "discarding the response.")
            return
        self._query_timing["success"] = 1
        self._publish_query_timing(self.QUERY_TIMING_RESPONSE_SENT, **self._query_timing)
        self.publish_llm_messages(parsed_llm, sample_msg, subgoal_msg)

        t_event_total = time.time() - t_event_start
        print(f"[Timing] Repositioning event #{self.event_count} complete in {t_event_total:.2f}s (Prompt query: {t_query:.2f}s, Prompt build: {t_prompt_build:.3f}s)")
        session_cost_str = f" (${self.token_logger.session_cost_usd:.4f})" if self.token_logger.session_cost_usd > 0 else ""
        cached_summary = f" [{self.token_logger.session_cached_tokens:,} cached]" if self.token_logger.session_cached_tokens > 0 else ""
        print(f"[Token Summary] Cumulative Session Tokens: {self.token_logger.session_total_tokens:,}{session_cost_str} "
              f"({self.token_logger.session_prompt_tokens:,} prompt{cached_summary}, {self.token_logger.session_completion_tokens:,} completion) "
              f"across {self.token_logger.query_count} query attempt(s)\n")

    def run(self):
        """Continuously monitors LCM traffic and reacts to repositioning triggers."""
        self._running = True

        # Subscribe to channels
        print(f"\n[LCM] Subscribing to debug channel:      {self.debug_channel}")
        print(f"[LCM] Subscribing to actual channel:     {self.actual_channel}")
        print(f"[LCM] Subscribing to final goal channel: {self.final_target_channel}")
        self.lc.subscribe(self.debug_channel, self._on_debug)
        self.lc.subscribe(self.actual_channel, self._on_actual)
        self.lc.subscribe(self.final_target_channel, self._on_final_target)
        # Stop records from others (e.g. a benchmark runner) end querying too.
        self.lc.subscribe(self.query_timing_channel, self._on_query_timing)
        if self.stop_tolerance:
            for channel in self.object_state_channels:
                print(f"[LCM] Subscribing to object channel:    {channel} (stop tolerance)")
                self.lc.subscribe(channel, self._on_object_state)

        # Worker thread for handling queries so LCM loop is never blocked
        def worker():
            while self._running:
                if self._reposition_trigger_event.wait(timeout=0.1):
                    self._reposition_trigger_event.clear()
                    try:
                        self.handle_repositioning_event()
                    except Exception as e:
                        print(f"[Error] Exception in handle_repositioning_event: {e}")
                        with self._lock:
                            self.handled_repositioning = False

        worker_thread = threading.Thread(target=worker, daemon=True)
        worker_thread.start()

        print("[Runner] Monitoring LCM traffic. Press Ctrl+C to stop.\n")
        try:
            while self._running:
                self.lc.handle_timeout(100)
        except KeyboardInterrupt:
            print("\n[Runner] Interrupted by user. Shutting down...")
        finally:
            self._running = False
            self.broadcaster.stop()
            worker_thread.join(timeout=1.0)
            print("[Runner] Clean exit.")
