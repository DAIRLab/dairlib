#!/usr/bin/env python3
"""Queries LLM (OpenAI API or local Ollama) to guide LLM_c3_controller during repositioning mode.

Workflow:
  1. Monitors the LCM channel SAMPLING_C3_DEBUG. When LLM_c3_controller enters
     repositioning mode (is_c3_mode == False), stops any active LCM broadcasting
     and extracts current object poses from C3_ACTUAL using logic similar to
     listen_c3_states.py.
  2. Reads the final goal from C3_FINAL_TARGET. Reads the object models (SDF and OBJ,
     excluding convex pieces and controller SDF) defined in sim_params.yaml.
     Constructs a prompt using model_prompt.txt with updated poses and object contexts.
  3. Queries OpenAI (default model: gpt-6-luna with medium reasoning) using an OpenAI API key and validates
     that the output matches the specified format. If not, reprompts until it does.
  4. Publishes LLM_SAMPLE and LLM_SUBGOAL LCM messages using the same format and
     logic as publish_llm_subgoal_and_sample.py, with the sample z coordinate
     matching sampling_params.yaml's z_height.
  5. Continuously monitors LCM traffic until stopped.
"""

import argparse
import copy
import json
import os
import os.path as op
import re
import signal
import sys
import threading
import time
import urllib.error
import urllib.request
import numpy as np
import yaml
import lcm
import xml.etree.ElementTree as ET

# Add bazel-bin to python path to import dairlib LCM types
DAIRLIB_DIR = op.abspath(op.dirname(op.dirname(op.dirname(__file__))))
sys.path.append(op.join(DAIRLIB_DIR, "bazel-bin", "lcmtypes"))
try:
    import dairlib
except ImportError:
    try:
        import lcmtypes.dairlib as dairlib
    except ImportError:
        raise ImportError(
            "Could not import dairlib LCM types. Please ensure you have built "
            "the lcmtypes (e.g. `bazel build //lcmtypes:lcmtypes_py`)."
        )


# ==============================================================================
# Prompt Skeleton
# ==============================================================================

DEFAULT_PROMPT_SKELETON = """Suppose I have a local contact-implicit MPC controller called C3, which is capable of short-horizon contact-rich tasks. Its primary limitation is that it uses a linear complimentarity system as its dynamics model, so it cannot fully reason about object geometries. Additionally, due to computational constraints, the MPC has a limited horizon (usually ~0.25 - 0.5 seconds), so it can exhibit greedy behaviors. FOR THE REMAINDER OF THIS TASK, you should CONSIDER THESE LIMITATIONS of C3.

Suppose I have an H_shape_texture object (object 0) and an N_shape_video object (object 1) sitting on a table with the following poses. Note that the orientation/position are defined with respect to the origin defined within the obj/sdf file:
Suppose I have a local contact-implicit MPC controller called C3, which is capable of short-horizon contact-rich tasks. Its primary limitation is that it uses a linear complimentarity system as its dynamics model, so it cannot fully reason about object geometries. Additionally, due to computational constraints, the MPC has a limited horizon (usually ~0.25 - 0.5 seconds), so it can exhibit greedy behaviors. FOR THE REMAINDER OF THIS TASK, you should CONSIDER THESE LIMITATIONS of C3.

Suppose I have an {object 0} object (object 0) and an {object 1} object (object 1) sitting on a table with the following poses. Note that the orientation/position are defined with respect to the origin defined within the obj/sdf file:
  Object 0 Pose:
    Orientation [qw, qx, qy, qz]: {object 0 orientation}
    Position    [x, y, z]:        {object 0 position}
  Object 1 Pose:
    Orientation [qw, qx, qy, qz]: {object 1 orientation}
    Position    [x, y, z]:        {object 1 position}


The final goal configurations are the following:
  Object 0 Pose:
    Orientation [qw, qx, qy, qz]: {object 0 final orientation goal}
    Position    [x, y, z]:        {object 0 final position goal}
  Object 1 Pose:
    Orientation [qw, qx, qy, qz]: {object 1 final orientation goal}
    Position    [x, y, z]:        {object 1 final position goal}

==================================================


C3 has actuation over a spherical end-effector (radius 0.02), which can freely move in the box consisting [0.075, 0.71] in x and [-0.457, 0.457] in y. C3 can reason about contact between the end-effector/object(s), end-effector/ground, object(s)/ground, and object/object. Assume the model parameters such as mass, inertia, and friction in the provided sdf.

Your job is to provide guidance to the C3 controller by giving it locations to put the end-effector and giving it intermediate subgoals. Assume that the end-effector will be moved to your chosen location, and that C3 will be run in receding horizon starting from that location and attempt to achieve this subgoal. These end-effector positions/subgoals should be selected in a way that considers the full-horizon problem, meaning that they need not be optimal for the duration of the current C3 execution. If a subgoal temporarily decreases the cost in order to allow C3 to make progress on the next replanning loop, that is fine. For example, if two objects need to slide past each other, it could be helpful to first separate them, then slide them past each other rather than forcing them into each others paths. 

Provide the following:
1. A xy position for where to place the end-effector. Ensure that such a location has at least a 0.015 clearance away from any object
2. An intermediate subgoal for each of the two objects, which will be used as C3's goal configuration. This clearance IS IN ADDITION to the end effector radius. 
ENSURE the response follows this EXACT format:
\"\"\"
sample location: [x, y]
object 0 goal orientation: [w0, x0, y0, z0]
object 0 goal position: [x0, y0, z0]
object 1 goal orientation: [w1, x1, y1, z1]
object 1 goal position: [x1, y1, z1]
\"\"\"

ENSURE that the joint limits of the end-effector are enforced. MAKE SURE to consider the limitations of C3 when selecting an end-effector location and subgoals. ENSURE YOU REASON ABOUT THE LONG-HORIZON BEHAVIOR.
"""


# ==============================================================================
# Helper Functions: State Parsing (matching listen_c3_states.py)
# ==============================================================================

def parse_state_vector(state, state_names=None):
    """Parses a 1D state vector into named structured dictionary components.
    
    LCS State layout for N objects (length 6 + 13N):
      [0:3]        EE position (x, y, z)
      [3:3+7N]     Object poses (each: 4 quat [qw, qx, qy, qz] + 3 pos [x, y, z])
      [3+7N:6+7N]  EE velocity (vx, vy, vz)
      [6+7N:6+13N] Object velocities (each: 3 ang_vel [wx, wy, wz] + 3 lin_vel [vx, vy, vz])
    """
    state = np.array(state, dtype=float)
    n = len(state)
    
    parsed = {
        "dim": n,
        "raw_vector": state.tolist(),
        "state_names": state_names,
    }
    
    if (n - 6) % 13 == 0 and n >= 19:
        num_objects = (n - 6) // 13
        ee_pos = state[0:3].tolist()
        
        objects = []
        for i in range(num_objects):
            pose_idx = 3 + 7 * i
            quat = state[pose_idx : pose_idx + 4].tolist()
            pos = state[pose_idx + 4 : pose_idx + 7].tolist()
            
            objects.append({
                "object_index": i,
                "quaternion_wxyz": quat,
                "position_xyz": pos,
            })
            
        parsed["ee_position"] = ee_pos
        parsed["objects"] = objects
        parsed["pose_vector"] = state[0 : 3 + 7 * num_objects].tolist()
        
    return parsed


def generate_state_names(num_objects):
    """Generates LCS state names matching franka_LLM_c3_controller."""
    state_names = ["end_effector_x", "end_effector_y", "end_effector_z"]
    object_pose_names = [
        "object_qw", "object_qx", "object_qy", "object_qz",
        "object_x", "object_y", "object_z"
    ]
    object_velo_names = [
        "object_wx", "object_wy", "object_wz",
        "object_vx", "object_vy", "object_vz"
    ]
    for i in range(num_objects):
        for name in object_pose_names:
            state_names.append(f"{name}_{i}")
    state_names.extend(["end_effector_vx", "end_effector_vy", "end_effector_vz"])
    for i in range(num_objects):
        for name in object_velo_names:
            state_names.append(f"{name}_{i}")
    return state_names


def create_sample_message(sample, utime=None):
    """Creates a dairlib.lcmt_c3_state message for the 3-dim sample repositioning target."""
    assert len(sample) == 3, f"Sample must be 3 elements [x, y, z], got {len(sample)}"
    msg = dairlib.lcmt_c3_state()
    msg.utime = int(time.time() * 1e6) if utime is None else utime
    msg.num_states = 3
    msg.state = [float(v) for v in sample]
    msg.state_names = ["sample_x", "sample_y", "sample_z"]
    return msg


def create_subgoal_message(
    objects_pos,
    objects_quat,
    ee_pos=None,
    ee_vel=None,
    objects_ang_vel=None,
    objects_lin_vel=None,
    utime=None,
):
    """Creates a dairlib.lcmt_c3_state message for the subgoal (6 + 13N dim)."""
    num_objects = max(len(objects_pos), len(objects_quat))

    if ee_pos is None:
        # Default EE position hovering 0.06m above object 0
        target_p = objects_pos[0]
        ee_pos = [target_p[0], target_p[1], target_p[2] + 0.06]

    if ee_vel is None:
        ee_vel = [0.0, 0.0, 0.0]

    if objects_ang_vel is None:
        objects_ang_vel = [[0.0, 0.0, 0.0] for _ in range(num_objects)]
    if objects_lin_vel is None:
        objects_lin_vel = [[0.0, 0.0, 0.0] for _ in range(num_objects)]

    state = list(ee_pos)
    for i in range(num_objects):
        state.extend(objects_quat[i])
        state.extend(objects_pos[i])
    state.extend(ee_vel)
    for i in range(num_objects):
        state.extend(objects_ang_vel[i])
        state.extend(objects_lin_vel[i])

    msg = dairlib.lcmt_c3_state()
    msg.utime = int(time.time() * 1e6) if utime is None else utime
    msg.num_states = len(state)
    msg.state = [float(v) for v in state]
    msg.state_names = generate_state_names(num_objects)
    return msg


# ==============================================================================
# Helper Functions: Object Files Discovery (sim_params.yaml)
# ==============================================================================

def compact_sdf_content(sdf_content):
    """Extracts essential physical/inertial parameters from SDF to minimize token usage.
    
    Preserves model/link name, inertial mass and inertia tensor, friction coefficient,
    and collision mesh reference while stripping verbose visual meshes, diffuse colors,
    Drake hydroelastic internal tuning parameters, and XML comments.
    """
    try:
        root = ET.fromstring(sdf_content)
        model = root.find("model")
        model_name = model.get("name", "model") if model is not None else "model"
        link = model.find("link") if model is not None else None
        link_name = link.get("name", "link") if link is not None else "link"

        inertial = link.find("inertial") if link is not None else None
        mass_elem = inertial.find("mass") if inertial is not None else None
        mass_val = mass_elem.text.strip() if mass_elem is not None and mass_elem.text else "0.0"

        inertia_elem = inertial.find("inertia") if inertial is not None else None
        inertia_dict = {}
        if inertia_elem is not None:
            for tag in ["ixx", "iyy", "izz", "ixy", "ixz", "iyz"]:
                el = inertia_elem.find(tag)
                if el is not None and el.text:
                    try:
                        v = float(el.text.strip())
                        inertia_dict[tag] = f"{v:.4e}" if abs(v) > 1e-15 else "0.0"
                    except ValueError:
                        inertia_dict[tag] = el.text.strip()
                else:
                    inertia_dict[tag] = "0.0"

        # Find friction coefficient
        mu = "0.3"
        for el in root.iter():
            if "mu_dynamic" in el.tag and el.text:
                mu = el.text.strip()
                break
            elif el.tag == "mu" and el.text:
                mu = el.text.strip()
                break

        # Find base mesh URI if present
        mesh_uri = None
        for el in root.iter("uri"):
            if el.text and "convex" not in el.text.lower():
                mesh_uri = el.text.strip()
                break
        if not mesh_uri:
            for el in root.iter("uri"):
                if el.text:
                    mesh_uri = el.text.strip()
                    break

        mesh_xml = f"\n        <geometry><mesh><uri>{mesh_uri}</uri></mesh></geometry>" if mesh_uri else ""

        compact = (
            f'<sdf version="1.7">\n'
            f'  <model name="{model_name}">\n'
            f'    <link name="{link_name}">\n'
            f'      <inertial>\n'
            f'        <mass>{mass_val}</mass>\n'
            f'        <inertia ixx="{inertia_dict.get("ixx", "0.0")}" iyy="{inertia_dict.get("iyy", "0.0")}" '
            f'izz="{inertia_dict.get("izz", "0.0")}" ixy="{inertia_dict.get("ixy", "0.0")}" '
            f'ixz="{inertia_dict.get("ixz", "0.0")}" iyz="{inertia_dict.get("iyz", "0.0")}"/>\n'
            f'      </inertial>\n'
            f'      <collision name="collision">{mesh_xml}\n'
            f'        <surface><friction><ode><mu>{mu}</mu></ode></friction></surface>\n'
            f'      </collision>\n'
            f'    </link>\n'
            f'  </model>\n'
            f'</sdf>'
        )
        return compact
    except Exception:
        # Fallback regex-based cleaning if XML parsing fails
        clean = re.sub(r"<!--.*?-->", "", sdf_content, flags=re.DOTALL)
        clean = re.sub(r"<visual.*?</visual>", "", clean, flags=re.DOTALL)
        clean = re.sub(r"<drake:compliant_hydroelastic\s*/>", "", clean)
        clean = re.sub(r"<drake:hydroelastic_modulus>.*?</drake:hydroelastic_modulus>", "", clean)
        clean = re.sub(r"<drake:mesh_resolution_hint>.*?</drake:mesh_resolution_hint>", "", clean)
        clean = re.sub(r"<drake:hunt_crossley_dissipation>.*?</drake:hunt_crossley_dissipation>", "", clean)
        clean_lines = [l.strip() for l in clean.splitlines() if l.strip()]
        return "\n".join(clean_lines)


def compact_obj_content(lines, max_vertices=50):
    """Computes bounding geometry, centroid, and unique vertices rounded to 4 decimals to save tokens.
    
    Filters out lighting vertex normals (vn), texture coordinates (vt), and duplicate vertices.
    """
    vertices = []
    face_count = 0
    for line in lines:
        if line.startswith("v "):
            parts = line.strip().split()
            if len(parts) >= 4:
                try:
                    vertices.append([float(parts[1]), float(parts[2]), float(parts[3])])
                except ValueError:
                    pass
        elif line.startswith("f "):
            face_count += 1

    if not vertices:
        return ""

    v_arr = np.array(vertices)
    min_pt = v_arr.min(axis=0)
    max_pt = v_arr.max(axis=0)
    extents = max_pt - min_pt
    centroid = (min_pt + max_pt) / 2.0

    # Deduplicate vertices with 4-decimal precision (0.1 mm precision)
    unique_verts = []
    seen = set()
    for v in vertices:
        vr = (round(v[0], 4), round(v[1], 4), round(v[2], 4))
        if vr not in seen:
            seen.add(vr)
            unique_verts.append(vr)

    out = [
        f"# 3D Bounds: x=[{min_pt[0]:.4f}, {max_pt[0]:.4f}], y=[{min_pt[1]:.4f}, {max_pt[1]:.4f}], z=[{min_pt[2]:.4f}, {max_pt[2]:.4f}]",
        f"# Dimensions: length(x)={extents[0]:.4f}, width(y)={extents[1]:.4f}, height(z)={extents[2]:.4f}",
        f"# Centroid: [{centroid[0]:.4f}, {centroid[1]:.4f}, {centroid[2]:.4f}]",
        f"# Vertices: {len(vertices)} ({len(unique_verts)} unique), Faces: {face_count}",
    ]

    capped_verts = unique_verts[:max_vertices]
    for v in capped_verts:
        out.append(f"v {v[0]:.4f} {v[1]:.4f} {v[2]:.4f}")
    if len(unique_verts) > max_vertices:
        out.append(f"# [... {len(unique_verts) - max_vertices} unique vertices omitted ...]")

    return "\n".join(out)


def load_object_files_context(sim_params_path, max_obj_lines=50):
    """Loads compact text content of SDF and OBJ files referenced in sim_params.yaml.
    
    Excludes convex collision pieces (*convex*) and controller SDFs (*controller*).
    Extracts physical model parameters from SDF and bounding geometry with deduplicated
    boundary vertices from OBJ to minimize token usage while preserving all physics information.
    Returns list of dicts with keys: 'object_name', 'sdf_path', 'sdf_content',
    'obj_path', 'obj_content'.
    """
    if not op.exists(sim_params_path):
        raise FileNotFoundError(f"sim_params file not found: {sim_params_path}")

    with open(sim_params_path, "r") as f:
        sim_params = yaml.safe_load(f)

    object_models = sim_params.get("object_models", [])
    contexts = []

    for idx, model_rel_path in enumerate(object_models):
        sdf_path = op.join(DAIRLIB_DIR, model_rel_path) if not op.isabs(model_rel_path) else model_rel_path
        if not op.exists(sdf_path):
            print(f"[Warning] SDF file not found: {sdf_path}")
            continue

        model_dir = op.dirname(sdf_path)
        obj_name = op.splitext(op.basename(sdf_path))[0]

        # Read SDF content and compact to physical parameters
        with open(sdf_path, "r", errors="ignore") as f_sdf:
            raw_sdf = f_sdf.read()
        sdf_content = compact_sdf_content(raw_sdf)

        # Locate corresponding OBJ file (not convex, not controller)
        obj_content = ""
        obj_path = None
        if op.exists(model_dir):
            for fname in sorted(os.listdir(model_dir)):
                if fname.endswith(".obj") and "convex" not in fname.lower() and "controller" not in fname.lower():
                    obj_path = op.join(model_dir, fname)
                    with open(obj_path, "r", errors="ignore") as f_obj:
                        lines = f_obj.readlines()
                    obj_content = compact_obj_content(lines, max_vertices=max_obj_lines)
                    break

        contexts.append({
            "object_index": idx,
            "object_name": obj_name,
            "sdf_path": op.relpath(sdf_path, DAIRLIB_DIR),
            "sdf_content": sdf_content,
            "obj_path": op.relpath(obj_path, DAIRLIB_DIR) if obj_path else "N/A",
            "obj_content": obj_content,
        })

    return contexts


def format_object_files_context_str(object_contexts):
    """Formats the object file contexts into a compact, token-efficient context section."""
    sections = []
    for ctx in object_contexts:
        obj_sec = [f"[Object {ctx['object_index']}: {ctx['object_name']}]"]
        if ctx.get("sdf_content"):
            obj_sec.append(f"SDF ({ctx['sdf_path']}):\n{ctx['sdf_content'].strip()}")
        if ctx.get("obj_content"):
            obj_sec.append(f"OBJ Geometry ({ctx['obj_path']}):\n{ctx['obj_content'].strip()}")
        sections.append("\n".join(obj_sec))
    return "\n\n".join(sections)



# ==============================================================================
# Helper Functions: Format Parsing & Reprompting
# ==============================================================================

def parse_llm_response(text, num_objects=2):
    """Validates and extracts sample location and object subgoals from LLM output.
    
    Expected format:
      sample location: [x, y]
      object 0 goal orientation: [w0, x0, y0, z0]
      object 0 goal position: [x0, y0, z0]
      ...
    Returns dict with keys 'sample_xy', 'objects_quat', 'objects_pos', or None.
    """
    if not text:
        return None

    # Strip out any <think> tags from reasoning models
    cleaned = re.sub(r"<think>.*?</think>", "", text, flags=re.DOTALL).strip()

    # Match sample location: [x, y]
    sample_pattern = r"(?:sample\s+location|sample)\s*:\s*\[\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*\]"
    sample_match = re.search(sample_pattern, cleaned, re.IGNORECASE)
    if not sample_match:
        return None

    try:
        sample_xy = [float(sample_match.group(1)), float(sample_match.group(2))]
    except ValueError:
        return None

    objects_quat = []
    objects_pos = []

    for i in range(num_objects):
        quat_pattern = (
            rf"object\s+{i}\s+goal\s+orientation\s*:\s*\[\s*"
            r"([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*\]"
        )
        pos_pattern = (
            rf"object\s+{i}\s+goal\s+position\s*:\s*\[\s*"
            r"([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*\]"
        )

        quat_match = re.search(quat_pattern, cleaned, re.IGNORECASE)
        pos_match = re.search(pos_pattern, cleaned, re.IGNORECASE)

        if not quat_match or not pos_match:
            return None

        try:
            quat = [float(quat_match.group(k)) for k in range(1, 5)]
            pos = [float(pos_match.group(k)) for k in range(1, 4)]
        except ValueError:
            return None

        # Normalize quaternion if valid norm
        q_norm = np.linalg.norm(quat)
        if q_norm > 1e-6:
            quat = (np.array(quat) / q_norm).tolist()

        objects_quat.append(quat)
        objects_pos.append(pos)

    return {
        "sample_xy": sample_xy,
        "objects_quat": objects_quat,
        "objects_pos": objects_pos,
    }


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


def query_openai_with_reprompt(
    api_key,
    model,
    system_context,
    user_prompt,
    api_base="https://api.openai.com/v1",
    num_objects=2,
    max_reprompts=1,
    temperature=0.2,
    max_tokens=4096,
    reasoning_effort="medium",
):
    """Queries OpenAI Chat Completions API with a fresh independent context per prompt and retries if needed."""
    endpoint = f"{api_base.rstrip('/')}/chat/completions"

    headers = {
        "Content-Type": "application/json",
        "Authorization": f"Bearer {api_key}",
    }

    is_reasoning_model = any(m in model.lower() for m in ["o1", "o3", "o4", "reasoning", "luna", "gpt-6"])
    t_query_total = time.time()

    for attempt in range(max_reprompts + 1):
        # Ensure a brand-new, independent context is used for every prompt attempt.
        # Each prompt is completely independent of the ones before it, avoiding
        # token waste from accumulating failed previous attempts and assistant outputs.
        current_prompt = user_prompt
        if attempt > 0:
            current_prompt = (
                f"{user_prompt}\n\n"
                f"[IMPORTANT FORMAT REMINDER]: Previous attempt failed to parse. "
                f"Output ONLY the {1 + 2 * num_objects} lines in the exact format required, "
                f"with no markdown, explanations, or commentary."
            )

        messages = [
            {"role": "system", "content": system_context},
            {"role": "user", "content": current_prompt},
        ]

        payload = {
            "model": model,
            "messages": messages,
        }

        if is_reasoning_model:
            adapted_messages = []
            for m in messages:
                if m["role"] == "system":
                    adapted_messages.append({"role": "developer", "content": m["content"]})
                else:
                    adapted_messages.append(m)
            payload["messages"] = adapted_messages
            if max_tokens is not None and max_tokens > 0:
                payload["max_completion_tokens"] = max_tokens
            if reasoning_effort and reasoning_effort.lower() != "none":
                payload["reasoning_effort"] = reasoning_effort.lower()
        else:
            payload["temperature"] = temperature
            if max_tokens is not None and max_tokens > 0:
                payload["max_tokens"] = max_tokens

        reason_info = f", reasoning_effort={reasoning_effort}" if is_reasoning_model and reasoning_effort else ""
        print(f"\n[OpenAI] Sending request to {model} (attempt {attempt + 1}/{max_reprompts + 1}{reason_info}, independent context)...")
        t0 = time.time()

        req = urllib.request.Request(
            endpoint,
            data=json.dumps(payload).encode("utf-8"),
            headers=headers,
        )

        try:
            with urllib.request.urlopen(req, timeout=120) as resp:
                resp_data = json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as e:
            err_body = e.read().decode("utf-8", errors="ignore")
            print(f"[OpenAI Error] HTTP Error {e.code} ({e.reason}): {err_body}")
            if e.code == 401:
                print("[OpenAI Error] Invalid or unauthorized API key! Please check your OPENAI_API_KEY.")
                raise
            # If model doesn't support system message or temperature, adapt messages:
            if not is_reasoning_model and ("system" in err_body.lower() or "developer" in err_body.lower() or "temperature" in err_body.lower()):
                print("[OpenAI] Retrying with developer role adaptation...")
                adapted_messages = []
                for m in messages:
                    if m["role"] == "system":
                        adapted_messages.append({"role": "developer", "content": m["content"]})
                    else:
                        adapted_messages.append(m)
                payload["messages"] = adapted_messages
                payload.pop("temperature", None)
                payload.pop("max_tokens", None)
                if max_tokens is not None and max_tokens > 0:
                    payload["max_completion_tokens"] = max_tokens
                if is_reasoning_model and reasoning_effort and reasoning_effort.lower() != "none":
                    payload["reasoning_effort"] = reasoning_effort.lower()
                req = urllib.request.Request(
                    endpoint,
                    data=json.dumps(payload).encode("utf-8"),
                    headers=headers,
                )
                try:
                    with urllib.request.urlopen(req, timeout=120) as resp:
                        resp_data = json.loads(resp.read().decode("utf-8"))
                except Exception as retry_err:
                    print(f"[OpenAI Error] Retry failed: {retry_err}")
                    raise
            else:
                raise
        except urllib.error.URLError as e:
            print(f"[OpenAI Error] Could not connect to OpenAI at {endpoint}: {e}")
            raise

        elapsed = time.time() - t0
        choice = resp_data.get("choices", [{}])[0]
        content = choice.get("message", {}).get("content", "").strip()

        usage = resp_data.get("usage", {})
        prompt_tokens = usage.get("prompt_tokens", 0)
        completion_tokens = usage.get("completion_tokens", 0)
        total_tokens = usage.get("total_tokens", 0)
        tok_speed = f"{completion_tokens / elapsed:.1f} tok/s" if elapsed > 0 and completion_tokens > 0 else "N/A"

        print(f"\n[Timing] Attempt {attempt + 1} Prompt & Generation took {elapsed:.2f}s (wall-clock):")
        print(f"  - Prompt Tokens:       {prompt_tokens}")
        print(f"  - Completion Tokens:   {completion_tokens} @ {tok_speed}")
        print(f"  - Total Tokens:        {total_tokens}")
        print("--------------------------------------------------")
        print("[OpenAI] Response Content:")
        print("--------------------------------------------------")
        print(content)
        print("--------------------------------------------------")

        parsed = parse_llm_response(content, num_objects=num_objects)
        if parsed is not None:
            t_total_prompt = time.time() - t_query_total
            print(f"[Timing] Total prompt time: {t_total_prompt:.2f}s (verified valid output on attempt {attempt + 1})")
            print("[OpenAI] Successfully verified output format!")
            return parsed

        if attempt < max_reprompts:
            print(f"[OpenAI] Output did not match required format. Retrying with fresh, independent prompt context...")
        else:
            print(f"[OpenAI Error] Exceeded max reprompts ({max_reprompts}).")
            return None

    return None


def query_ollama_with_reprompt(
    ollama_url,
    model,
    system_context,
    user_prompt,
    num_objects=2,
    max_reprompts=5,
    num_ctx=None,
    num_gpu=None,
    max_tokens=4096,
):
    """Queries Ollama chat API with a fresh independent context per prompt and retries if needed."""
    endpoint = f"{ollama_url.rstrip('/')}/api/chat"

    t_query_total = time.time()
    for attempt in range(max_reprompts + 1):
        # Ensure a brand-new, independent context is used for every prompt attempt.
        # Each prompt is completely independent of the ones before it, avoiding
        # token waste from accumulating failed previous attempts and assistant outputs.
        current_prompt = user_prompt
        if attempt > 0:
            current_prompt = (
                f"{user_prompt}\n\n"
                f"[IMPORTANT FORMAT REMINDER]: Previous attempt failed to parse. "
                f"Output ONLY the {1 + 2 * num_objects} lines in the exact format required, "
                f"with no markdown, explanations, or commentary."
            )

        messages = [
            {"role": "system", "content": system_context},
            {"role": "user", "content": current_prompt},
        ]

        options = {}
        if num_ctx is not None:
            options["num_ctx"] = num_ctx
        if num_gpu is not None:
            options["num_gpu"] = num_gpu
        if max_tokens is not None and max_tokens > 0:
            options["num_predict"] = max_tokens

        payload = {
            "model": model,
            "messages": messages,
            "stream": False,
            "options": options,
        }

        gpu_info = f", num_gpu={num_gpu}" if num_gpu is not None else ", GPU: auto"
        print(f"\n[Ollama] Sending request to {model} (attempt {attempt + 1}/{max_reprompts + 1}, independent context, num_ctx={num_ctx}{gpu_info})...")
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
        content = resp_data.get("message", {}).get("content", "").strip()

        # Extract timing metrics from Ollama response
        total_dur = resp_data.get("total_duration", 0) / 1e9
        load_dur = resp_data.get("load_duration", 0) / 1e9
        prompt_eval_dur = resp_data.get("prompt_eval_duration", 0) / 1e9
        prompt_eval_cnt = resp_data.get("prompt_eval_count", 0)
        eval_dur = resp_data.get("eval_duration", 0) / 1e9
        eval_cnt = resp_data.get("eval_count", 0)

        prompt_speed = f"{prompt_eval_cnt / prompt_eval_dur:.1f} tok/s" if prompt_eval_dur > 0 else "N/A"
        eval_speed = f"{eval_cnt / eval_dur:.1f} tok/s" if eval_dur > 0 else "N/A"

        print(f"\n[Timing] Attempt {attempt + 1} Prompt & Generation took {elapsed:.2f}s (wall-clock):")
        if total_dur > 0:
            print(f"  - Prompt Evaluation:   {prompt_eval_dur:.2f}s ({prompt_eval_cnt} tokens @ {prompt_speed})")
            print(f"  - Response Generation: {eval_dur:.2f}s ({eval_cnt} tokens @ {eval_speed})")
            if load_dur > 0.05:
                print(f"  - Model Load Time:     {load_dur:.2f}s")
            print(f"  - Ollama Total Time:   {total_dur:.2f}s")
        print("--------------------------------------------------")
        print("[Ollama] Response Content:")
        print("--------------------------------------------------")
        print(content)
        print("--------------------------------------------------")

        parsed = parse_llm_response(content, num_objects=num_objects)
        if parsed is not None:
            t_total_prompt = time.time() - t_query_total
            print(f"[Timing] Total prompt time: {t_total_prompt:.2f}s (verified valid output on attempt {attempt + 1})")
            print("[Ollama] Successfully verified output format!")
            return parsed

        if attempt < max_reprompts:
            print(f"[Ollama] Output did not match required format. Retrying with fresh, independent prompt context...")
        else:
            print(f"[Ollama Error] Exceeded max reprompts ({max_reprompts}).")
            return None

    return None


# ==============================================================================
# LCM Broadcaster Thread (matching publish_llm_subgoal_and_sample.py)
# ==============================================================================

class LCMBroadcaster:
    """Streams LCM sample and subgoal messages at a fixed rate until stopped."""

    def __init__(self, lcm_url, sample_channel, subgoal_channel, rate_hz=10.0):
        self.lcm_url = lcm_url
        self.sample_channel = sample_channel
        self.subgoal_channel = subgoal_channel
        self.rate_hz = rate_hz

        self.lc = lcm.LCM(lcm_url) if lcm_url else lcm.LCM()
        self.sample_msg = None
        self.subgoal_msg = None

        self._thread = None
        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._is_broadcasting = False

    @property
    def is_broadcasting(self):
        return self._is_broadcasting

    def start_broadcasting(self, sample_msg, subgoal_msg):
        """Starts streaming the messages at rate_hz in a background thread."""
        self.stop()
        with self._lock:
            self.sample_msg = copy.deepcopy(sample_msg)
            self.subgoal_msg = copy.deepcopy(subgoal_msg)
            self._stop_event.clear()
            self._is_broadcasting = True
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()
        print(f"[Broadcaster] Started broadcasting on {self.sample_channel} and {self.subgoal_channel} at {self.rate_hz} Hz.")

    def stop(self):
        """Stops broadcasting."""
        if not self._is_broadcasting:
            return
        print("[Broadcaster] Stopping active LCM broadcast...")
        self._stop_event.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None
        self._is_broadcasting = False
        print("[Broadcaster] Broadcast stopped.")

    def _run(self):
        period = 1.0 / self.rate_hz if self.rate_hz > 0 else 0.1
        count = 0
        while not self._stop_event.is_set():
            now = int(time.time() * 1e6)
            with self._lock:
                if self.sample_msg and self.subgoal_msg:
                    self.sample_msg.utime = now
                    self.subgoal_msg.utime = now
                    self.lc.publish(self.sample_channel, self.sample_msg.encode())
                    self.lc.publish(self.subgoal_channel, self.subgoal_msg.encode())
            count += 1
            if count % int(max(1, self.rate_hz * 2)) == 0:
                print(f"[Broadcaster] Published {count} sample/subgoal message pairs...")
            time.sleep(period)


# ==============================================================================
# Main Controller & Traffic Monitor
# ==============================================================================

class LLMQueryController:
    """Monitors LCM traffic and triggers Ollama queries upon repositioning."""

    def __init__(self, args):
        self.args = args
        self.demo_name = args.demo_name
        self.lcm_url = args.lcm_url

        # Load parameters
        demo_dir = op.join(DAIRLIB_DIR, "examples", "sampling_c3", self.demo_name)
        params_dir = op.join(demo_dir, "parameters")
        if not op.exists(params_dir):
            raise FileNotFoundError(f"Parameters directory not found: {params_dir}")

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

        # 2. Load Sampling Parameters (z_height)
        sampling_params_path = op.join(params_dir, "sampling_params.yaml")
        self.z_height = 0.002
        if op.exists(sampling_params_path):
            with open(sampling_params_path, "r") as f:
                samp_cfg = yaml.safe_load(f)
                self.z_height = float(samp_cfg.get("z_height", 0.002))
        print(f"[Config] Using sample z_height: {self.z_height:.4f}")

        # 3. Load Simulation Parameters (Object models)
        sim_params_path = op.join(params_dir, "sim_params.yaml")
        max_obj_lines = getattr(args, "max_obj_lines", 250)
        self.object_contexts = load_object_files_context(sim_params_path, max_obj_lines=max_obj_lines)
        self.num_objects = len(self.object_contexts)
        print(f"[Config] Found {self.num_objects} object model(s) in sim_params:")
        for ctx in self.object_contexts:
            print(f"  Object {ctx['object_index']}: {ctx['object_name']} (SDF: {ctx['sdf_path']}, OBJ: {ctx['obj_path']})")

        # 4. Fallback goal parameters
        goal_params_path = op.join(params_dir, "goal_params.yaml")
        self.fallback_goals = None
        if op.exists(goal_params_path):
            with open(goal_params_path, "r") as f:
                goal_cfg = yaml.safe_load(f)
                self.fallback_goals = {
                    "positions": goal_cfg.get("fixed_target_positions", []),
                    "orientations": goal_cfg.get("fixed_target_orientations", []),
                }

        # 5. Load Prompt Template
        prompt_file = args.prompt_file
        if not op.exists(prompt_file):
            prompt_file = op.join(DAIRLIB_DIR, "examples", "sampling_c3", "model_prompt.txt")
        if op.exists(prompt_file):
            with open(prompt_file, "r") as f:
                self.prompt_template = f.read()
            print(f"[Config] Loaded prompt template from: {prompt_file}")
        else:
            self.prompt_template = DEFAULT_PROMPT_SKELETON
            print(f"[Config] Using default prompt skeleton.")

        # 6. LLM Provider & Model Setup
        self.provider = getattr(args, "provider", "openai").lower()
        self.reasoning_effort = getattr(args, "reasoning_effort", "medium")
        if self.provider == "openai":
            self.api_key = resolve_openai_api_key(
                getattr(args, "api_key", None), getattr(args, "api_key_file", None)
            )
            self.api_base = getattr(args, "api_base", "https://api.openai.com/v1")
            self.model = args.model if args.model else "gpt-6-luna"
            print(f"[Config] LLM Provider: OpenAI (model: {self.model}, reasoning_effort: {self.reasoning_effort}, API base: {self.api_base})")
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
            self.model = args.model if args.model else "deepseek-r1:32b"
            print(f"[Config] LLM Provider: Ollama (model: {self.model}, URL: {args.ollama_url})")

        # Broadcaster
        self.broadcaster = LCMBroadcaster(
            self.lcm_url,
            self.sample_channel,
            self.subgoal_channel,
            rate_hz=args.publish_rate,
        )

        # State storage
        self.lc = lcm.LCM(self.lcm_url) if self.lcm_url else lcm.LCM()
        self.latest_actual_msg = None
        self.latest_final_target_msg = None
        self.latest_debug_msg = None

        self._lock = threading.Lock()
        self._running = False
        self._reposition_trigger_event = threading.Event()
        self.handled_repositioning = False

    def _on_debug(self, channel, data):
        msg = dairlib.lcmt_sampling_c3_debug.decode(data)
        with self._lock:
            self.latest_debug_msg = msg
            is_c3 = msg.is_c3_mode

        if is_c3:
            # Controller is running in C3 mode; reset handled flag so next reposition triggers
            if self.handled_repositioning:
                print("[LCM] Controller transitioned to C3 mode.")
                self.handled_repositioning = False
        else:
            # Controller is in repositioning mode
            if not self.handled_repositioning:
                print("\n" + "=" * 60)
                print("[LCM] Controller ENTERED REPOSITIONING MODE!")
                print("=" * 60)
                self.handled_repositioning = True
                self._reposition_trigger_event.set()

    def _on_actual(self, channel, data):
        msg = dairlib.lcmt_c3_state.decode(data)
        with self._lock:
            self.latest_actual_msg = msg

    def _on_final_target(self, channel, data):
        msg = dairlib.lcmt_c3_state.decode(data)
        with self._lock:
            self.latest_final_target_msg = msg

    def build_prompt(self, actual_parsed, final_parsed):
        """Populates the prompt template with current object poses and final goals."""
        prompt = self.prompt_template

        # Populate object names and poses
        for i in range(self.num_objects):
            obj_name = self.object_contexts[i]["object_name"]
            prompt = prompt.replace(f"{{object {i}}}", obj_name)

            # Current pose
            if i < len(actual_parsed["objects"]):
                q_act = actual_parsed["objects"][i]["quaternion_wxyz"]
                p_act = actual_parsed["objects"][i]["position_xyz"]
            else:
                q_act = [1.0, 0.0, 0.0, 0.0]
                p_act = [0.5, 0.0, 0.0]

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
                q_goal = self.fallback_goals["orientations"][i] if i < len(self.fallback_goals.get("orientations", [])) else [1.0, 0.0, 0.0, 0.0]
            else:
                q_goal = [1.0, 0.0, 0.0, 0.0]
                p_goal = [0.5, 0.0, 0.0]

            prompt = prompt.replace(
                f"{{object {i} final orientation goal}}",
                f"[{q_goal[0]:.4f}, {q_goal[1]:.4f}, {q_goal[2]:.4f}, {q_goal[3]:.4f}]"
            )
            prompt = prompt.replace(
                f"{{object {i} final position goal}}",
                f"[{p_goal[0]:.4f}, {p_goal[1]:.4f}, {p_goal[2]:.4f}]"
            )

        return prompt

    def handle_repositioning_event(self):
        """Executes the LLM querying and message broadcasting pipeline."""
        t_event_start = time.time()

        # 1. Stop any active broadcast immediately
        self.broadcaster.stop()

        # 2. Extract current object poses
        print("[Query] Waiting briefly for latest state messages...")
        time.sleep(0.1)

        with self._lock:
            act_msg = self.latest_actual_msg
            fin_msg = self.latest_final_target_msg

        if act_msg is None:
            print("[Warning] No C3_ACTUAL message received yet. Waiting up to 1.0s...")
            t_wait = time.time()
            while self.latest_actual_msg is None and (time.time() - t_wait) < 1.0:
                self.lc.handle_timeout(100)
            with self._lock:
                act_msg = self.latest_actual_msg

        if act_msg is None:
            print("[Error] Cannot proceed without C3_ACTUAL state.")
            return

        actual_parsed = parse_state_vector(act_msg.state)
        print(f"[Query] Extracted current poses for {len(actual_parsed.get('objects', []))} object(s):")
        for obj in actual_parsed.get("objects", []):
            idx = obj["object_index"]
            q = obj["quaternion_wxyz"]
            p = obj["position_xyz"]
            print(f"  Object {idx} pos=[{p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}], quat=[{q[0]:.4f}, {q[1]:.4f}, {q[2]:.4f}, {q[3]:.4f}]")

        # Extract final target
        final_parsed = parse_state_vector(fin_msg.state) if fin_msg is not None else None
        if final_parsed:
            print(f"[Query] Extracted final target goals for {len(final_parsed.get('objects', []))} object(s):")
            for obj in final_parsed.get("objects", []):
                idx = obj["object_index"]
                q = obj["quaternion_wxyz"]
                p = obj["position_xyz"]
                print(f"  Object {idx} target pos=[{p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}], quat=[{q[0]:.4f}, {q[1]:.4f}, {q[2]:.4f}, {q[3]:.4f}]")
        else:
            print("[Query] Final target channel message not yet received; using fallback configuration.")

        # 3. Construct prompt & object files context
        t_prompt_build_start = time.time()
        context_str = format_object_files_context_str(self.object_contexts)
        task_prompt = self.build_prompt(actual_parsed, final_parsed)
        t_prompt_build = time.time() - t_prompt_build_start

        # 4. Query LLM with reprompting
        t_query_start = time.time()
        max_tokens = getattr(self.args, "max_tokens", 4096)
        if self.provider == "openai":
            if not self.api_key:
                self.api_key = resolve_openai_api_key(
                    getattr(self.args, "api_key", None), getattr(self.args, "api_key_file", None)
                )
                if not self.api_key:
                    print("[Error] Cannot query OpenAI without API key. Set OPENAI_API_KEY or pass --api-key.")
                    return
            parsed_llm = query_openai_with_reprompt(
                api_key=self.api_key,
                model=self.model,
                system_context=context_str,
                user_prompt=task_prompt,
                api_base=self.api_base,
                num_objects=self.num_objects,
                max_reprompts=self.args.max_reprompts,
                max_tokens=max_tokens,
                reasoning_effort=self.reasoning_effort,
            )
        else:
            parsed_llm = query_ollama_with_reprompt(
                ollama_url=self.args.ollama_url,
                model=self.model,
                system_context=context_str,
                user_prompt=task_prompt,
                num_objects=self.num_objects,
                max_reprompts=self.args.max_reprompts,
                num_ctx=self.args.num_ctx,
                num_gpu=getattr(self.args, "num_gpu", None),
                max_tokens=max_tokens,
            )
        t_query = time.time() - t_query_start

        if parsed_llm is None:
            print("[Error] Failed to obtain valid format from LLM.")
            return

        sample_xy = parsed_llm["sample_xy"]
        objects_pos = parsed_llm["objects_pos"]
        objects_quat = parsed_llm["objects_quat"]

        # 5. Build LCM messages matching publish_llm_subgoal_and_sample.py
        # The z coordinate of the sample matches sampling_params.yaml's z_height
        sample_3d = [sample_xy[0], sample_xy[1], self.z_height]
        sample_msg = create_sample_message(sample_3d)
        subgoal_msg = create_subgoal_message(objects_pos=objects_pos, objects_quat=objects_quat)

        print("\n" + "=" * 50)
        print("[Query] Generated LCM Messages:")
        print(f"  Sample Target [x, y, z]: {sample_msg.state}")
        print(f"  Subgoal EE Pos [x, y, z]: {subgoal_msg.state[0:3]}")
        for i in range(len(objects_pos)):
            q = subgoal_msg.state[3 + 7*i : 3 + 7*i + 4]
            p = subgoal_msg.state[3 + 7*i + 4 : 3 + 7*i + 7]
            print(f"  Object {i} Goal: pos=[{p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}], quat=[{q[0]:.4f}, {q[1]:.4f}, {q[2]:.4f}, {q[3]:.4f}]")
        print("=" * 50 + "\n")

        # 6. Start broadcasting messages
        self.broadcaster.start_broadcasting(sample_msg, subgoal_msg)

        t_event_total = time.time() - t_event_start
        print(f"[Timing] Repositioning event complete in {t_event_total:.2f}s (Prompt query: {t_query:.2f}s, Prompt build: {t_prompt_build:.3f}s)")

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

        # Worker thread for handling queries so LCM loop is never blocked
        def worker():
            while self._running:
                if self._reposition_trigger_event.wait(timeout=0.1):
                    self._reposition_trigger_event.clear()
                    try:
                        self.handle_repositioning_event()
                    except Exception as e:
                        print(f"[Error] Exception in handle_repositioning_event: {e}")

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


# ==============================================================================
# CLI Entrypoint
# ==============================================================================

def main():
    parser = argparse.ArgumentParser(
        description="Query LLM (OpenAI API or Ollama) to guide LLM_c3_controller in repositioning mode."
    )
    parser.add_argument(
        "--provider",
        type=str,
        choices=["openai", "ollama"],
        default="openai",
        help="LLM provider: 'openai' (default) or 'ollama'",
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
        help="LLM model name (default: 'gpt-6-luna' for openai, 'deepseek-r1:32b' for ollama)",
    )
    parser.add_argument(
        "--reasoning-effort", "--reasoning_effort",
        type=str,
        default="medium",
        choices=["none", "low", "medium", "high", "xhigh", "max"],
        help="Reasoning effort for OpenAI reasoning models (default: medium)",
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
        "--prompt-file",
        type=str,
        default=op.join(DAIRLIB_DIR, "examples", "sampling_c3", "model_prompt.txt"),
        help="Path to prompt template file (default: examples/sampling_c3/model_prompt.txt)",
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
        default=50,
        help="Maximum unique vertices of OBJ geometry to include in context to minimize tokens (default: 50)",
    )
    parser.add_argument(
        "--max-tokens",
        type=int,
        default=4096,
        help="Maximum generation/completion tokens for LLM response, allowing ample room for reasoning (default: 4096; use -1 for unlimited)",
    )
    parser.add_argument(
        "--max-reprompts",
        type=int,
        default=5,
        help="Maximum reprompt attempts if output format doesn't match (default: 5)",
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

    args = parser.parse_args()

    controller = LLMQueryController(args)
    controller.run()


if __name__ == "__main__":
    main()
