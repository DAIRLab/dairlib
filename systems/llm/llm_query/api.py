"""Legacy imports exposed by the shared query entry point."""

import shutil
import time
import urllib.request
import xml.etree.ElementTree as ET

import lcm
import yaml

from .geometry import (
    clean_xml_namespaces,
    compact_obj_content,
    compact_sdf_content,
    fallback_parse_obj,
    format_object_files_context_str,
    load_environment_files_context,
    load_environment_meshes,
    load_object_files_context,
    load_object_meshes,
    point_mesh_distance,
    point_segment_distance,
    pose_str_to_transform,
    quat_to_rot_matrix,
    rpy_to_rot_matrix,
    sdf_to_trimesh,
    validate_sample_clearance,
)
from .lcm_io import (
    create_sample_message,
    create_subgoal_message,
    dairlib,
    generate_state_names,
    LCMBroadcaster,
    parse_state_vector,
)
from .models import (
    ANTHROPIC_CACHE_WRITE_MULT,
    ANTHROPIC_DEFAULT_MODEL,
    ANTHROPIC_FALLBACK_BETA,
    ANTHROPIC_FAST_MULT,
    ANTHROPIC_MODEL_SPECS,
    anthropic_reasoning_config,
    anthropic_task_budget,
    ANTHROPIC_TASK_BUDGET_BETA,
    ANTHROPIC_TASK_BUDGET_FRACTION,
    ANTHROPIC_TASK_BUDGET_MIN,
    estimate_anthropic_cost,
    estimate_prompt_cost,
    load_env_file,
    normalize_anthropic_model,
    normalize_google_model,
    normalize_model_name,
    OPENAI_MODEL_PRICING,
    resolve_anthropic_api_key,
    resolve_openai_api_key,
)
from .project import DAIRLIB_DIR
from .prompts import (
    DEFAULT_EE_POSITION,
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
    extract_floats,
    extract_limits_from_prompt,
    format_limits_summary,
    parse_llm_response,
    validate_sample_limits,
)
from .transport import (
    AGY_CLI_ENV,
    agy_cli_request,
    anthropic_model_in_claude_cli,
    CLAUDE_CLI_ENV,
    claude_cli_request,
    CLI_NO_TOOLS_NOTE,
    CODEX_CLI_ENV,
    codex_cli_request,
    CODEX_LEAN_ARGS,
    extract_response_content,
    LLM_BACKENDS,
    LLM_CLI_WORKDIR,
    LLMCLIError,
    read_json_http_response,
    resolve_llm_backend,
)
from .usage import extract_reasoning_trace, ReasoningTraceLogger, TokenLogger
