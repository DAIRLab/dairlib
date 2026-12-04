#!/usr/bin/env python3
"""Queries LLM (OpenAI, Anthropic, or local Ollama) to guide LLM_c3_controller during repositioning mode.

OpenAI models run through the Codex CLI (`codex exec`) and Anthropic models
other than Fable run through the Claude Code CLI (`claude -p`); Fable is not
available in the Claude CLI by default and uses the Anthropic API. Pass
--llm-backend=api to force the HTTP APIs (see resolve_llm_backend).

Workflow:
  1. Monitors the LCM channel SAMPLING_C3_DEBUG. When LLM_c3_controller enters
     repositioning mode (is_c3_mode == False), stops any active LCM broadcasting
     and extracts current object poses from C3_ACTUAL using logic similar to
     listen_c3_states.py.
  2. Reads the final goal from C3_FINAL_TARGET. Reads the object models (SDF and OBJ,
     excluding convex pieces and controller SDF) defined in sim_params.yaml.
     Constructs a prompt using model_prompt.txt with updated poses and object contexts.
  3. Queries OpenAI (default model: gpt-6-luna with low reasoning) using an OpenAI API key and validates
     that the output matches the specified format. If not, reprompts until it does.
  4. Publishes LLM_SAMPLE and LLM_SUBGOAL LCM messages using the same format and
     logic as publish_llm_subgoal_and_sample.py.  The planar ``anything`` demo
     may use sampling_params.yaml's z_height; 3D demos use the LLM's z output.
  5. Continuously monitors LCM traffic until stopped.

For anything, the object_models list in sim_params.yaml fixes the object count
and prompt/output structure at startup. Each query fills all objects' live poses.

This is the shared query pipeline for every LLM example. sampling_c3 demos run
it directly (python3 systems/llm/query_LLM.py --demo-name=<demo>; demo files
default to examples/sampling_c3/<demo>); other examples subclass
LLMQueryController and pass --demo-dir.
"""

import argparse
import base64
import copy
import csv
import json
import math
import os
import os.path as op
import re
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
import numpy as np
import yaml
import lcm
import xml.etree.ElementTree as ET

try:
    from scipy.spatial.transform import Rotation
except ImportError:
    Rotation = None

try:
    import trimesh
except ImportError:
    trimesh = None

try:
    import anthropic
except ImportError:
    anthropic = None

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


# Default Franka ramp attachment frame and orientation from sampling_c3_utils.h
# kFrankaRampAttachmentFrame = {0.5391, -0.1534, -0.0290}
# kFrankaRampAttachmentRotationMatrix = RollPitchYaw(0, 0, -1.57079633) -> yaw = -pi/2
# Quaternion [qw, qx, qy, qz] = [cos(-pi/4), 0, 0, sin(-pi/4)] = [0.7071, 0.0, 0.0, -0.7071]
DEFAULT_RAMP_POSITION = [0.5391, -0.1534, -0.0290]
DEFAULT_RAMP_ORIENTATION = [0.7071, 0.0, 0.0, -0.7071]

# Prompt types whose samples are 3D [x, y, z] chosen by the model, with one
# object (the planar types take z from sampling_params.z_height).
SPATIAL_PROMPT_TYPES = ("jacktoy", "3d_printer", "block_ramp")


def populate_ramp_pose(prompt, ramp_position=None, ramp_orientation=None):
    """Populates ramp link world orientation and position placeholders in prompt."""
    if ramp_position is None:
        ramp_position = DEFAULT_RAMP_POSITION
    if ramp_orientation is None:
        ramp_orientation = DEFAULT_RAMP_ORIENTATION

    q_str = f"[{ramp_orientation[0]:.4f}, {ramp_orientation[1]:.4f}, {ramp_orientation[2]:.4f}, {ramp_orientation[3]:.4f}]"
    p_str = f"[{ramp_position[0]:.4f}, {ramp_position[1]:.4f}, {ramp_position[2]:.4f}]"

    prompt = re.sub(
        r"\{ramp\s*(?:link)?\s*(?:world)?\s*orientation\}",
        q_str,
        prompt,
        flags=re.IGNORECASE,
    )
    prompt = re.sub(
        r"\{ramp\s*(?:link)?\s*(?:world)?\s*position\}",
        p_str,
        prompt,
        flags=re.IGNORECASE,
    )
    return prompt


DEFAULT_EE_POSITION = [0.3551, 0.1829, 0.0800]


def populate_ee_pose(prompt, ee_position=None):
    """Populates current end-effector position placeholders in prompt."""
    if ee_position is None:
        ee_position = DEFAULT_EE_POSITION

    values = np.asarray(ee_position, dtype=float)
    p_str = (f"[{values[0]:.4f}, {values[1]:.4f}, {values[2]:.4f}]" if values.ndim == 1
             else json.dumps(np.round(values, 4).tolist()))
    prompt = re.sub(
        r"\{(?:current\s+)?(?:end-effector|ee)\s*position\}",
        p_str,
        prompt,
        flags=re.IGNORECASE,
    )
    return prompt


# ==============================================================================
# Helper Functions: State Parsing (matching listen_c3_states.py)
# ==============================================================================

def _end_effector_count(value):
    if isinstance(value, bool) or not isinstance(value, (int, np.integer)) or value < 1:
        raise ValueError("num_end_effectors must be a positive integer")
    return int(value)


def _xyz_blocks(value, count, label):
    count = _end_effector_count(count)
    array = np.asarray(value, dtype=float)
    if array.shape not in ((3 * count,), (count, 3)) or not np.isfinite(array).all():
        raise ValueError(f"{label} requires {count} finite XYZ blocks")
    return array.reshape(count, 3)


def parse_state_vector(state, state_names=None, num_end_effectors=1):
    """Parse [3E actor positions, 7O object poses, 3E velocities, 6O velocities]."""
    count = _end_effector_count(num_end_effectors)
    state = np.asarray(state, dtype=float)
    n_ee = 3 * count
    parsed = {"dim": len(state), "raw_vector": state.tolist(), "state_names": state_names}
    if state.ndim != 1 or not np.isfinite(state).all():
        raise ValueError("State must be a finite vector")
    if len(state) >= 2 * n_ee + 13 and (len(state) - 2 * n_ee) % 13 == 0:
        num_objects = (len(state) - 2 * n_ee) // 13
        n_q = n_ee + 7 * num_objects
        parsed["ee_positions"] = state[:n_ee].reshape(count, 3).tolist()
        parsed["ee_velocities"] = state[n_q:n_q + n_ee].reshape(count, 3).tolist()
        parsed["ee_position"] = parsed["ee_positions"][0] if count == 1 else parsed["ee_positions"]
        parsed["objects"] = [{
            "object_index": i,
            "quaternion_wxyz": state[n_ee + 7*i:n_ee + 7*i + 4].tolist(),
            "position_xyz": state[n_ee + 7*i + 4:n_ee + 7*i + 7].tolist(),
        } for i in range(num_objects)]
        parsed["pose_vector"] = state[:n_q].tolist()
    return parsed


def generate_state_names(num_objects, num_end_effectors=1):
    count = _end_effector_count(num_end_effectors)
    def actor_names(axes):
        return [f"end_effector_{axis}" + (f"_{i}" if count > 1 else "")
                for i in range(count) for axis in axes]
    names = actor_names(("x", "y", "z"))
    names += [f"object_{axis}_{i}" for i in range(num_objects)
              for axis in ("qw", "qx", "qy", "qz", "x", "y", "z")]
    names += actor_names(("vx", "vy", "vz"))
    names += [f"object_{axis}_{i}" for i in range(num_objects)
              for axis in ("wx", "wy", "wz", "vx", "vy", "vz")]
    return names


def create_sample_message(sample, utime=None, num_end_effectors=1):
    values = _xyz_blocks(sample, num_end_effectors, "Sample").reshape(-1)
    msg = dairlib.lcmt_c3_state()
    msg.utime = int(time.time() * 1e6) if utime is None else utime
    msg.num_states = len(values)
    msg.state = values.tolist()
    msg.state_names = [f"sample_{axis}" + (f"_{i}" if num_end_effectors > 1 else "")
                       for i in range(num_end_effectors) for axis in ("x", "y", "z")]
    return msg


def create_subgoal_message(objects_pos, objects_quat, ee_pos=None, ee_vel=None,
                           objects_ang_vel=None, objects_lin_vel=None, utime=None,
                           num_end_effectors=1):
    count = _end_effector_count(num_end_effectors)
    num_objects = len(objects_pos)
    if num_objects < 1 or len(objects_quat) != num_objects:
        raise ValueError("Each object requires a position and quaternion")
    if ee_pos is None:
        ee_pos = [list(objects_pos[0][:2]) + [objects_pos[0][2] + 0.06] for _ in range(count)]
    if ee_vel is None:
        ee_vel = np.zeros((count, 3))
    if objects_ang_vel is None:
        objects_ang_vel = np.zeros((num_objects, 3))
    if objects_lin_vel is None:
        objects_lin_vel = np.zeros((num_objects, 3))
    state = _xyz_blocks(ee_pos, count, "EE position").reshape(-1).tolist()
    for q, p in zip(objects_quat, objects_pos):
        if len(q) != 4 or len(p) != 3:
            raise ValueError("Object poses require quaternion WXYZ and position XYZ")
        state.extend(q)
        state.extend(p)
    state.extend(_xyz_blocks(ee_vel, count, "EE velocity").reshape(-1))
    for w, v in zip(objects_ang_vel, objects_lin_vel):
        state.extend(w)
        state.extend(v)
    if len(state) != 6 * count + 13 * num_objects or not np.isfinite(state).all():
        raise ValueError("Subgoal state dimensions or values are invalid")
    msg = dairlib.lcmt_c3_state()
    msg.utime = int(time.time() * 1e6) if utime is None else utime
    msg.num_states = len(state)
    msg.state = [float(v) for v in state]
    msg.state_names = generate_state_names(num_objects, count)
    return msg


# ==============================================================================
# Helper Functions: Object Files Discovery (sim_params.yaml)
# ==============================================================================

def clean_xml_namespaces(xml_str):
    """Sanitizes undeclared XML namespace prefixes (e.g. drake:tag) so standard xml.etree can parse."""
    prefixes = set(re.findall(r"<([a-zA-Z0-9_]+):[a-zA-Z0-9_]+", xml_str))
    for p in prefixes:
        if f"xmlns:{p}" not in xml_str:
            xml_str = re.sub(r"<sdf\b([^>]*)>", rf'<sdf\1 xmlns:{p}="http://{p}.org">', xml_str, count=1)
    return xml_str


def compact_sdf_content(sdf_content):
    """Extracts essential physical/inertial parameters and geometries from SDF to minimize token usage.
    
    Preserves:
      - Model name and all links (including multi-link models like jack)
      - Link poses and relative orientations
      - Inertial mass, pose, and inertia tensors
      - Collision geometry (primitive shapes: capsule, box, cylinder, sphere, or mesh URIs)
      - Collision poses
      - Friction coefficients (from Drake proximity properties or ODE surface friction)
      - Fixed/connecting joints between links
    
    Strips:
      - Verbose visual meshes and diffuse materials/colors
      - Complex Drake-internal hydroelastic tuning parameters
      - XML comments
    """
    try:
        sanitized = clean_xml_namespaces(sdf_content)
        root = ET.fromstring(sanitized)
        sdf_ver = root.get("version", "1.7")

        # Global friction fallback
        global_mu = "0.3"
        for el in root.iter():
            tag_name = el.tag.split("}")[-1]
            if tag_name in ["mu_dynamic", "mu"] and el.text and el.text.strip():
                global_mu = el.text.strip()
                break

        models = root.findall("model")
        if not models:
            m = root.find("model")
            models = [m] if m is not None else []

        lines = [f'<sdf version="{sdf_ver}">']
        for model in models:
            model_name = model.get("name", "model")
            lines.append(f'  <model name="{model_name}">')

            for link in model.findall("link"):
                link_name = link.get("name", "link")
                lines.append(f'    <link name="{link_name}">')

                link_pose = link.find("pose")
                if link_pose is not None and link_pose.text and link_pose.text.strip():
                    lines.append(f'      <pose>{link_pose.text.strip()}</pose>')

                inertial = link.find("inertial")
                if inertial is not None:
                    lines.append('      <inertial>')
                    in_pose = inertial.find("pose")
                    if in_pose is not None and in_pose.text and in_pose.text.strip():
                        lines.append(f'        <pose>{in_pose.text.strip()}</pose>')
                    mass_elem = inertial.find("mass")
                    mass_val = mass_elem.text.strip() if mass_elem is not None and mass_elem.text else "0.0"
                    lines.append(f'        <mass>{mass_val}</mass>')

                    inertia_elem = inertial.find("inertia")
                    inertia_dict = {}
                    if inertia_elem is not None:
                        for tag in ["ixx", "iyy", "izz", "ixy", "ixz", "iyz"]:
                            el = inertia_elem.find(tag)
                            if el is not None and el.text and el.text.strip():
                                try:
                                    v = float(el.text.strip())
                                    inertia_dict[tag] = f"{v:.4e}" if abs(v) > 1e-15 else "0.0"
                                except ValueError:
                                    inertia_dict[tag] = el.text.strip()
                            else:
                                inertia_dict[tag] = "0.0"
                    lines.append(
                        f'        <inertia ixx="{inertia_dict.get("ixx", "0.0")}" '
                        f'iyy="{inertia_dict.get("iyy", "0.0")}" '
                        f'izz="{inertia_dict.get("izz", "0.0")}" '
                        f'ixy="{inertia_dict.get("ixy", "0.0")}" '
                        f'ixz="{inertia_dict.get("ixz", "0.0")}" '
                        f'iyz="{inertia_dict.get("iyz", "0.0")}"/>'
                    )
                    lines.append('      </inertial>')

                collisions = link.findall("collision")
                seen_mesh = False
                for coll in collisions:
                    coll_name = coll.get("name", "collision")
                    coll_pose = coll.find("pose")
                    geom = coll.find("geometry")
                    if geom is None or len(geom) == 0:
                        continue

                    child_geom = geom[0]
                    geom_tag = child_geom.tag.split("}")[-1]

                    # Deduplicate convex collision meshes for token efficiency
                    if geom_tag == "mesh":
                        if seen_mesh:
                            continue
                        seen_mesh = True

                    lines.append(f'      <collision name="{coll_name}">')
                    if coll_pose is not None and coll_pose.text and coll_pose.text.strip():
                        lines.append(f'        <pose>{coll_pose.text.strip()}</pose>')

                    if geom_tag == "capsule":
                        rad = child_geom.find("radius")
                        l_elem = child_geom.find("length")
                        rad_val = rad.text.strip() if rad is not None and rad.text else "0.0"
                        len_val = l_elem.text.strip() if l_elem is not None and l_elem.text else "0.0"
                        lines.append(f'        <geometry><capsule><radius>{rad_val}</radius><length>{len_val}</length></capsule></geometry>')
                    elif geom_tag == "box":
                        sz = child_geom.find("size")
                        sz_val = sz.text.strip() if sz is not None and sz.text else ""
                        lines.append(f'        <geometry><box><size>{sz_val}</size></box></geometry>')
                    elif geom_tag == "cylinder":
                        rad = child_geom.find("radius")
                        l_elem = child_geom.find("length")
                        rad_val = rad.text.strip() if rad is not None and rad.text else "0.0"
                        len_val = l_elem.text.strip() if l_elem is not None and l_elem.text else "0.0"
                        lines.append(f'        <geometry><cylinder><radius>{rad_val}</radius><length>{len_val}</length></cylinder></geometry>')
                    elif geom_tag == "sphere":
                        rad = child_geom.find("radius")
                        rad_val = rad.text.strip() if rad is not None and rad.text else "0.0"
                        lines.append(f'        <geometry><sphere><radius>{rad_val}</radius></sphere></geometry>')
                    elif geom_tag == "mesh":
                        uri = child_geom.find("uri")
                        uri_val = uri.text.strip() if uri is not None and uri.text else ""
                        scale = child_geom.find("scale")
                        scale_xml = f'<scale>{scale.text.strip()}</scale>' if scale is not None and scale.text else ""
                        lines.append(f'        <geometry><mesh><uri>{uri_val}</uri>{scale_xml}</mesh></geometry>')
                    else:
                        lines.append(f'        <geometry><{geom_tag}/></geometry>')

                    coll_mu = global_mu
                    for el in coll.iter():
                        t_name = el.tag.split("}")[-1]
                        if t_name in ["mu_dynamic", "mu"] and el.text and el.text.strip():
                            coll_mu = el.text.strip()
                            break
                    lines.append(f'        <surface><friction><ode><mu>{coll_mu}</mu></ode></friction></surface>')
                    lines.append('      </collision>')

                lines.append('    </link>')

            for joint in model.findall("joint"):
                j_name = joint.get("name", "joint")
                j_type = joint.get("type", "fixed")
                parent = joint.find("parent")
                child = joint.find("child")
                p_text = parent.text.strip() if parent is not None and parent.text else ""
                c_text = child.text.strip() if child is not None and child.text else ""
                lines.append(f'    <joint name="{j_name}" type="{j_type}">')
                lines.append(f'      <parent>{p_text}</parent>')
                lines.append(f'      <child>{c_text}</child>')
                j_pose = joint.find("pose")
                if j_pose is not None and j_pose.text and j_pose.text.strip():
                    lines.append(f'      <pose>{j_pose.text.strip()}</pose>')
                lines.append('    </joint>')

            lines.append('  </model>')
        lines.append('</sdf>')
        return '\n'.join(lines)
    except Exception:
        # Fallback regex-based cleaning if XML parsing fails
        clean = re.sub(r"<!--.*?-->", "", sdf_content, flags=re.DOTALL)
        clean = re.sub(r"<visual.*?</visual>", "", clean, flags=re.DOTALL)
        clean = re.sub(r"<drake:compliant_hydroelastic\s*/>", "", clean)
        clean = re.sub(r"<drake:hydroelastic_modulus>.*?</drake:hydroelastic_modulus>", "", clean)
        clean = re.sub(r"<drake:mesh_resolution_hint>.*?</drake:mesh_resolution_hint>", "", clean)
        clean = re.sub(r"<drake:hunt_crossley_dissipation>.*?</drake:hunt_crossley_dissipation>", "", clean)
        clean_lines = [l for l in clean.splitlines() if l.strip()]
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


def load_object_files_context(sim_params_path, max_obj_lines=50, include_collision_meshes=False,
                              require_all_models=False):
    """Loads full text content of SDF and OBJ files referenced in sim_params.yaml.
    
    The primary OBJ excludes convex pieces and controller files. When requested,
    also loads every mesh referenced by an SDF collision, including convex pieces.
    DO NOT PRUNE OBJs: Loads the complete raw OBJ and SDF files so the LLM has
    full geometric information (including all vertices and faces).
    Returns list of dicts with keys: 'object_index', 'object_name', 'sdf_path', 'sdf_content',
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
            if require_all_models:
                raise FileNotFoundError(f"Configured object {idx} SDF file not found: {sdf_path}")
            print(f"[Warning] SDF file not found: {sdf_path}")
            continue

        model_dir = op.dirname(sdf_path)
        obj_name = op.splitext(op.basename(sdf_path))[0]

        # Read SDF content without pruning
        with open(sdf_path, "r", errors="ignore") as f_sdf:
            raw_sdf = f_sdf.read()
        sdf_content = raw_sdf

        # Locate corresponding OBJ file (not convex, not controller)
        obj_content = ""
        obj_path = None
        if op.exists(model_dir):
            for fname in sorted(os.listdir(model_dir)):
                if fname.endswith(".obj") and "convex" not in fname.lower() and "controller" not in fname.lower():
                    obj_path = op.join(model_dir, fname)
                    with open(obj_path, "r", errors="ignore") as f_obj:
                        obj_content = f_obj.read()
                    break

        collision_meshes = []
        if include_collision_meshes:
            root = ET.fromstring(clean_xml_namespaces(raw_sdf))
            seen_paths = {op.abspath(obj_path)} if obj_path else set()
            for uri_node in root.findall(".//collision/geometry/mesh/uri"):
                uri = (uri_node.text or "").strip()
                if uri.startswith("package://dairlib/"):
                    mesh_path = op.join(DAIRLIB_DIR, uri[len("package://dairlib/"):])
                elif uri.startswith("file://"):
                    mesh_path = uri[len("file://"):]
                elif "://" in uri or not uri:
                    raise ValueError(f"Cannot resolve collision mesh URI {uri!r} in {sdf_path}")
                else:
                    mesh_path = uri if op.isabs(uri) else op.join(model_dir, uri)
                mesh_path = op.abspath(mesh_path)
                if mesh_path in seen_paths:
                    continue
                if not op.isfile(mesh_path):
                    raise FileNotFoundError(f"SDF {sdf_path} references missing collision mesh: {mesh_path}")
                if not mesh_path.lower().endswith(".obj"):
                    raise ValueError(f"Collision mesh cannot be sent as OBJ text: {mesh_path}")
                with open(mesh_path, "r", errors="ignore") as mesh_file:
                    collision_meshes.append({
                        "path": op.relpath(mesh_path, DAIRLIB_DIR),
                        "content": mesh_file.read(),
                    })
                seen_paths.add(mesh_path)

        context = {
            "object_index": idx,
            "object_name": obj_name,
            "sdf_path": op.relpath(sdf_path, DAIRLIB_DIR),
            "sdf_content": sdf_content,
            "obj_path": op.relpath(obj_path, DAIRLIB_DIR) if obj_path else "N/A",
            "obj_content": obj_content,
        }
        if include_collision_meshes:
            context["collision_meshes"] = collision_meshes
        contexts.append(context)

    return contexts


def load_environment_files_context(demo_name):
    """Loads complete text content of fixed environment URDF/SDF and OBJ files.
    
    For 3d_printer, loads new_ramp.urdf and all 14 ramp OBJ files (ramp1.obj through ramp14.obj).
    For T_in_hole and block_ramp, loads the welded fixture SDF, its collision OBJs and its pose.
    DO NOT PRUNE OBJs: Loads full vertices, normals, and faces.
    """
    env_contexts = []
    welded_fixtures = {
        "T_in_hole": ("T_hole", "examples/sampling_c3/T_in_hole/parameters/hole_pose.yaml"),
        "block_ramp": ("ramp", "examples/sampling_c3/block_ramp/parameters/ramp_pose.yaml"),
    }
    if demo_name in welded_fixtures:
        env_name, params_rel = welded_fixtures[demo_name]
        params_path = op.join(DAIRLIB_DIR, params_rel)
        with open(params_path) as stream:
            pose = yaml.safe_load(stream)
        sdf_path = op.join(DAIRLIB_DIR, pose["model"])
        with open(sdf_path) as stream:
            sdf_content = stream.read()
        root = ET.fromstring(clean_xml_namespaces(sdf_content))
        objs = []
        seen = set()
        for node in root.findall(".//collision/geometry/mesh/uri"):
            path = op.normpath(op.join(op.dirname(sdf_path), node.text.strip()))
            if path not in seen:
                with open(path) as stream:
                    objs.append({"path": op.relpath(path, DAIRLIB_DIR), "content": stream.read()})
                seen.add(path)
        env_contexts.append({
            "env_name": env_name, "sdf_path": pose["model"], "sdf_content": sdf_content,
            "objs": objs, "mesh_scale": 1.0,
            "quaternion_wxyz": pose["quaternion_wxyz"], "position_xyz": pose["position_xyz"],
        })
    if demo_name == "3d_printer":
        ramp_dir = op.join(DAIRLIB_DIR, "examples", "sampling_c3", "urdf", "three_d_printer", "ramp")
        urdf_path = op.join(ramp_dir, "new_ramp.urdf")
        urdf_content = ""
        if op.exists(urdf_path):
            with open(urdf_path, "r", errors="ignore") as f:
                urdf_content = f.read()

        # The URDF is the source of truth for collision geometry.  Do not scan
        # the directory: doing so can silently omit a referenced part or add an
        # unrelated OBJ.  Every referenced ramp OBJ is passed through verbatim.
        mesh_names = re.findall(
            r'<mesh\s+[^>]*\bfilename\s*=\s*["\']([^"\']+\.obj)["\']',
            urdf_content,
            flags=re.IGNORECASE,
        )
        unique_mesh_names = []
        for mesh_name in mesh_names:
            if mesh_name not in unique_mesh_names:
                unique_mesh_names.append(mesh_name)

        ramp_objs = []
        missing_meshes = []
        for mesh_name in unique_mesh_names:
            obj_path = op.join(ramp_dir, mesh_name)
            if not op.isfile(obj_path):
                missing_meshes.append(mesh_name)
                continue
            with open(obj_path, "r", errors="ignore") as f:
                obj_text = f.read()
            ramp_objs.append({
                "name": mesh_name,
                "path": op.relpath(obj_path, DAIRLIB_DIR),
                "content": obj_text,
            })

        if missing_meshes:
            raise FileNotFoundError(
                "Ramp URDF references OBJ file(s) that could not be included in "
                f"the LLM context: {', '.join(missing_meshes)}"
            )

        env_contexts.append({
            "env_name": "ramp",
            "urdf_path": op.relpath(urdf_path, DAIRLIB_DIR) if op.exists(urdf_path) else "new_ramp.urdf",
            "urdf_content": urdf_content,
            "objs": ramp_objs,
        })
    return env_contexts


def format_object_files_context_str(object_contexts, include_obj=True, env_contexts=None):
    """Formats the object file contexts into a context section.

    Includes complete unpruned SDF and OBJ mesh geometries and fixed environment URDF/OBJs.
    """
    sections = []
    for ctx in object_contexts:
        obj_sec = [f"[Object {ctx['object_index']}: {ctx['object_name']}]"]
        if ctx.get("sdf_content"):
            obj_sec.append(f"SDF ({ctx['sdf_path']}):\n{ctx['sdf_content'].strip()}")
        if include_obj and ctx.get("obj_content"):
            obj_sec.append(f"OBJ Geometry ({ctx['obj_path']}):\n{ctx['obj_content'].strip()}")
        if include_obj:
            for mesh in ctx.get("collision_meshes", []):
                obj_sec.append(f"Collision OBJ Geometry ({mesh['path']}):\n{mesh['content'].strip()}")
        sections.append("\n".join(obj_sec))

    if env_contexts:
        for env in env_contexts:
            env_sec = [f"[Fixed Environment: {env['env_name']}]"]
            if env.get("sdf_content"):
                env_sec.append(f"SDF ({env['sdf_path']}):\n{env['sdf_content'].strip()}")
            if "position_xyz" in env:
                env_sec.append(f"Welded world pose: quaternion [w,x,y,z] {env['quaternion_wxyz']}, position [x,y,z] {env['position_xyz']}. Mesh coordinates are in meters.")
            if env.get("urdf_content"):
                env_sec.append(f"URDF ({env['urdf_path']}):\n{env['urdf_content'].strip()}")
            if include_obj and env.get("objs"):
                for obj in env["objs"]:
                    env_sec.append(f"OBJ Geometry ({obj['path']}):\n{obj['content'].strip()}")
            sections.append("\n".join(env_sec))

    return "\n\n".join(sections)



# ==============================================================================
# Helper Functions: Format Parsing & Reprompting
# ==============================================================================

def extract_floats(s):
    """Extracts all floating point numbers from a string, handling exponents and signs."""
    return [float(x) for x in re.findall(r"[-+]?(?:\d*\.\d+|\d+)(?:[eE][-+]?\d+)?", s)]


def parse_llm_response(text, num_objects=2, prompt_type=None, num_end_effectors=1):
    count = _end_effector_count(num_end_effectors)
    if count == 1:
        return _parse_single_llm_response(text, num_objects, prompt_type)
    cleaned = re.sub(r"<think>.*?</think>", "", text, flags=re.DOTALL)
    decoder = json.JSONDecoder()
    samples = None
    # Accept a named array in prose or in a larger JSON response.
    for match in re.finditer(r'["\']?sample(?:[ _]+locations|s_xyz)["\']?\s*:', cleaned, re.I):
        try:
            tail = cleaned[match.end():]
            value, end = decoder.raw_decode(tail.lstrip())
            samples = _xyz_blocks(value, count, "Sample locations")
            sample_span = (match.start(), match.end() + len(tail) - len(tail.lstrip()) + end)
            break
        except (ValueError, TypeError):
            continue
    if samples is None:
        raise ValueError(f"Return sample locations: [[x,y,z], ...] with exactly {count} XYZ blocks")
    # Keep the sample array out of the legacy parser's sample-location patterns.
    # Remove only the decoded sample field: comma-separated goals may follow
    # it on the same line, including in the advertised response format.
    goals = cleaned[:sample_span[0]] + cleaned[sample_span[1]:]
    # JSON object responses may keep all goals on the same line.
    for match in re.finditer(r"\{", cleaned):
        try:
            value, end = decoder.raw_decode(cleaned[match.start():])
        except ValueError:
            continue
        if isinstance(value, dict) and any(key in value for key in (
                "trajectory", "end_effector_states", "end_effector_position")):
            # PD references also contain "position" fields. They must not
            # compete with comma-separated object goal labels below the JSON.
            goals = goals.replace(cleaned[match.start():match.start() + end], "")
        if isinstance(value, dict) and any("sample" in key.lower() for key in value):
            value = {key: val for key, val in value.items() if "sample" not in key.lower()}
            value["sample location"] = samples[0].tolist()
            goals = json.dumps(value)
            break
    parsed = _parse_single_llm_response(
        "sample location: " + json.dumps(samples[0].tolist()) + "\n" + goals,
        num_objects, prompt_type)
    if parsed is not None:
        parsed["samples_xyz"] = samples.tolist()
    return parsed


def _parse_single_llm_response(text, num_objects=2, prompt_type=None):
    """Robustly validates and extracts sample location and object subgoals from LLM output.
    
    Accepts:
      - Exact template match (with or without brackets/parentheses)
      - Responses embedded inside chat/reasoning text (substring extraction)
      - Markdown code blocks (```text, ```yaml, etc.)
      - Markdown bold / lists / formatting (- **sample location**: [x, y])
      - Alternative naming (e.g. sample:, jack goal orientation:, object 0 orientation:, obj 0 position:)
      - Substrings with object names: 'Object 0 (H_shape_cad) goal position:'
      - 0-indexed ('object 0') or 1-indexed ('object 1') object numbering
      - Multi-line indented entries
      - Pure JSON responses
    
    Expected logical contents:
      sample location: [x, y]
      jack goal orientation: [w, x, y, z] (or object 0 goal orientation)
      jack goal position: [x, y, z] (or object 0 goal position)
      ...
    """
    if not text:
        return None

    if prompt_type in SPATIAL_PROMPT_TYPES and num_objects is None:
        num_objects = 1

    # 1. Strip think / reasoning tags
    cleaned = re.sub(r"<think>.*?</think>", "", text, flags=re.DOTALL).strip()

    # 2. JSON Fallback: Check if response contains a JSON block
    if "{" in cleaned and "}" in cleaned:
        try:
            start = cleaned.find("{")
            end = cleaned.rfind("}") + 1
            data = json.loads(cleaned[start:end])
            if isinstance(data, dict):
                s_val = None
                for k, v in data.items():
                    if "sample" in k.lower():
                        s_val = v
                        break
                if s_val is not None:
                    s_floats = (
                        [float(x) for x in s_val]
                        if isinstance(s_val, list)
                        else extract_floats(str(s_val))
                    )
                    if len(s_floats) >= 2:
                        sample_xy = s_floats[:2]
                        sample_z = s_floats[2] if len(s_floats) >= 3 else None
                        for idx_offset in (0, 1):
                            q_list, p_list = [], []
                            all_found = True
                            for i in range(num_objects):
                                target_idx = i + idx_offset
                                qi_val, pi_val = None, None
                                for k, v in data.items():
                                    kl = k.lower().replace("_", " ")
                                    is_target = (
                                        re.search(rf"\b(?:object|obj)\s*{target_idx}(?!\d)", kl)
                                        or ((i == 0 or num_objects == 1) and "jack" in kl)
                                        or (num_objects == 1 and not re.search(r"\b(?:object|obj)\s*\d+", kl))
                                    )
                                    if is_target:
                                        if "orient" in kl:
                                            qi_val = v
                                        elif "pos" in kl:
                                            pi_val = v
                                if qi_val is not None and pi_val is not None:
                                    q_floats = (
                                        [float(x) for x in qi_val]
                                        if isinstance(qi_val, list)
                                        else extract_floats(str(qi_val))
                                    )
                                    p_floats = (
                                        [float(x) for x in pi_val]
                                        if isinstance(pi_val, list)
                                        else extract_floats(str(pi_val))
                                    )
                                    if len(q_floats) >= 4 and len(p_floats) >= 3:
                                        q_list.append(q_floats[:4])
                                        p_list.append(p_floats[:3])
                                    else:
                                        all_found = False
                                        break
                                else:
                                    all_found = False
                                    break
                            if all_found and len(q_list) == num_objects:
                                normed_q = []
                                for q in q_list:
                                    q_norm = np.linalg.norm(q)
                                    normed_q.append((np.array(q) / q_norm).tolist() if q_norm > 1e-6 else q)
                                return {
                                    "sample_xy": sample_xy,
                                    "sample_z": sample_z,
                                    "sample_xyz": [sample_xy[0], sample_xy[1], sample_z] if sample_z is not None else None,
                                    "objects_quat": normed_q,
                                    "objects_pos": p_list,
                                }
        except Exception:
            pass

    # 3. Clean markdown wrappers and markers
    # Strip markdown code block fences ```...```
    cleaned = re.sub(r"```[a-zA-Z]*", "", cleaned)
    # Strip triple quotes """ or '''
    cleaned = re.sub(r'"""|\'\'\'', "", cleaned)
    # Strip bold / italics / inline code markers around labels
    cleaned = re.sub(r"[*_`]", "", cleaned)

    # 4. Search for object goals and sample location
    # Try 0-indexed first (object 0 ... object N-1), then 1-indexed (object 1 ... object N)
    for idx_offset in (0, 1):
        objects_quat = []
        objects_pos = []
        all_objects_found = True
        matched_spans = []

        for i in range(num_objects):
            target_idx = i + idx_offset
            if num_objects == 1:
                obj_prefix = rf"(?:(?:object|obj)\s*{target_idx}(?!\d)\s*|jack(?:toy)?\s*|target(?:\s+object)?\s*)?"
            elif i == 0:
                obj_prefix = rf"(?:(?:object|obj)\s*{target_idx}(?!\d)|jack(?:toy)?)\s*"
            else:
                obj_prefix = rf"(?:object|obj)\s*{target_idx}(?!\d)\s*"

            quat_patterns = [
                rf"(?:^|\n)\s*{obj_prefix}(?:\([^)]*\)\s*)?(?:goal\s+)?orientation[^\n\r:]*?[:=]\s*([^\n\r]+|\n(?:\s*[-a-zA-Z0-9_]+:\s*[-+0-9.eE]+\s*)+)",
                rf"{obj_prefix}(?:\([^)]*\)\s*)?(?:goal\s+)?orientation[^\n\r:]*?[:=]\s*([^\n\r]+|\n(?:\s*[-a-zA-Z0-9_]+:\s*[-+0-9.eE]+\s*)+)",
                rf"{obj_prefix}(?:\([^)]*\)\s*)?orientation(?:\s+goal)?[^\n\r:]*?[:=]\s*([^\n\r]+|\n(?:\s*[-a-zA-Z0-9_]+:\s*[-+0-9.eE]+\s*)+)",
                rf"{obj_prefix}[-_]?[^\n\r:]*?orient[^\n\r:]*?[:=]\s*([^\n\r]+)",
                rf"{obj_prefix}(?:\([^)]*\)\s*)?(?:goal\s+)?orientation[^\n\r:]*?[:=\s]\s*(\[[^\]\n\r]+\]|\([^\)\n\r]+\))",
            ]
            quat_match = None
            for qp in quat_patterns:
                quat_match = re.search(qp, cleaned, re.IGNORECASE)
                if quat_match:
                    matched_spans.append(quat_match.span())
                    break

            # Match position for object target_idx
            pos_patterns = [
                rf"(?:^|\n)\s*{obj_prefix}(?:\([^)]*\)\s*)?(?:goal\s+)?position[^\n\r:]*?[:=]\s*([^\n\r]+|\n(?:\s*[-a-zA-Z0-9_]+:\s*[-+0-9.eE]+\s*)+)",
                rf"{obj_prefix}(?:\([^)]*\)\s*)?(?:goal\s+)?position[^\n\r:]*?[:=]\s*([^\n\r]+|\n(?:\s*[-a-zA-Z0-9_]+:\s*[-+0-9.eE]+\s*)+)",
                rf"{obj_prefix}(?:\([^)]*\)\s*)?position(?:\s+goal)?[^\n\r:]*?[:=]\s*([^\n\r]+|\n(?:\s*[-a-zA-Z0-9_]+:\s*[-+0-9.eE]+\s*)+)",
                rf"{obj_prefix}[-_]?[^\n\r:]*?pos[^\n\r:]*?[:=]\s*([^\n\r]+)",
                rf"{obj_prefix}(?:\([^)]*\)\s*)?(?:goal\s+)?position[^\n\r:]*?[:=\s]\s*(\[[^\]\n\r]+\]|\([^\)\n\r]+\))",
            ]
            pos_match = None
            for pp in pos_patterns:
                pos_match = re.search(pp, cleaned, re.IGNORECASE)
                if pos_match:
                    matched_spans.append(pos_match.span())
                    break

            if not quat_match or not pos_match:
                all_objects_found = False
                break

            q_floats = extract_floats(quat_match.group(1))
            p_floats = extract_floats(pos_match.group(1))

            if len(q_floats) < 4 or len(p_floats) < 3:
                all_objects_found = False
                break

            quat = q_floats[:4]
            pos = p_floats[:3]

            # Normalize quaternion
            q_norm = np.linalg.norm(quat)
            if q_norm > 1e-6:
                quat = (np.array(quat) / q_norm).tolist()

            objects_quat.append(quat)
            objects_pos.append(pos)

        if not all_objects_found or len(objects_quat) != num_objects:
            continue

        # Extract sample_xy and sample_z
        sample_xy = None
        sample_z = None

        # 4a. Check for labeled sample patterns (tolerates labels with/without colon or brackets)
        sample_patterns = [
            r"(?:sample\s+(?:location|position|target|xyz|xy)|sample|end\s*[-_]?\s*effector\s*(?:location|position|sample|target|xyz|xy)?|ee\s*(?:sample|location|position|target|xyz|xy)?|xy[z]?\s*(?:position|location)?)\s*[:=]\s*([^\n\r]+|\n(?:\s*[-a-zA-Z0-9_]+:\s*[-+0-9.eE]+\s*)+)",
            r"(?:^|\n)\s*(?:sample\s+(?:location|position|target|xyz|xy)|sample|end\s*[-_]?\s*effector\s*(?:location|position|sample)?|ee\s*(?:sample|location|position)?|xy[z]?\s*(?:position|location)?)\s*(\[[^\]\n\r]+\]|\([^\)\n\r]+\))",
            r"(?:^|\n)\s*sample[^\n\r:]*?[:=]\s*([^\n\r]+)",
            r"(?:^|\n)\s*(?<!object\s)(?<!object\s\d\s)(?<!obj\s)(?<!obj\s\d\s)(?<!goal\s)(?:location|position|target)\s*[:=]\s*(\[[^\]\n\r]+\]|\([^\)\n\r]+\)|[-+0-9.eE\s,]+)",
        ]
        for sp in sample_patterns:
            sm = re.search(sp, cleaned, re.IGNORECASE)
            if sm:
                s_floats = extract_floats(sm.group(1))
                if len(s_floats) >= 2:
                    sample_xy = s_floats[:2]
                    sample_z = s_floats[2] if len(s_floats) >= 3 else None
                    break

        # 4b. If no labeled sample, search lines preceding the first object definition (e.g. "[0.5000, -0.1800]")
        if sample_xy is None and matched_spans:
            first_obj_start = min(s[0] for s in matched_spans)
            pre_text = cleaned[:first_obj_start].strip()
            if pre_text:
                lines = [ln.strip() for ln in pre_text.splitlines() if ln.strip()]
                # Search backwards starting from the line closest to object 0
                for line in reversed(lines):
                    bracket_match = re.search(r"(\[[^\]]+\]|\([^\)]+\))", line)
                    if bracket_match:
                        b_floats = extract_floats(bracket_match.group(1))
                        if len(b_floats) in (2, 3):
                            sample_xy = b_floats[:2]
                            sample_z = b_floats[2] if len(b_floats) >= 3 else None
                            break
                    line_floats = extract_floats(line)
                    if len(line_floats) in (2, 3):
                        sample_xy = line_floats[:2]
                        sample_z = line_floats[2] if len(line_floats) >= 3 else None
                        break

        # 4c. If still no sample, search lines following the last object definition
        if sample_xy is None and matched_spans:
            last_obj_end = max(s[1] for s in matched_spans)
            post_text = cleaned[last_obj_end:].strip()
            if post_text:
                lines = [ln.strip() for ln in post_text.splitlines() if ln.strip()]
                for line in lines:
                    bracket_match = re.search(r"(\[[^\]]+\]|\([^\)]+\))", line)
                    if bracket_match:
                        b_floats = extract_floats(bracket_match.group(1))
                        if len(b_floats) in (2, 3):
                            sample_xy = b_floats[:2]
                            sample_z = b_floats[2] if len(b_floats) >= 3 else None
                            break
                    line_floats = extract_floats(line)
                    if len(line_floats) in (2, 3):
                        sample_xy = line_floats[:2]
                        sample_z = line_floats[2] if len(line_floats) >= 3 else None
                        break

        # 4d. Fallback: check for any bracketed [x, y] or [x, y, z] in cleaned outside matched object spans
        if sample_xy is None and matched_spans:
            for bm in re.finditer(r"\[\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)\s*,\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)(?:\s*,\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?))?\s*\]", cleaned):
                b_start, b_end = bm.span()
                overlap = any(s[0] <= b_start < s[1] or s[0] < b_end <= s[1] for s in matched_spans)
                if not overlap:
                    b_floats = extract_floats(bm.group(0))
                    if len(b_floats) >= 2:
                        sample_xy = b_floats[:2]
                        sample_z = b_floats[2] if len(b_floats) >= 3 else None
                        break

        if sample_xy is not None:
            return {
                "sample_xy": sample_xy,
                "sample_z": sample_z,
                "sample_xyz": [sample_xy[0], sample_xy[1], sample_z] if sample_z is not None else None,
                "objects_quat": objects_quat,
                "objects_pos": objects_pos,
            }

    if num_objects is not None and num_objects > 1 and ("jack" in cleaned.lower() or prompt_type in SPATIAL_PROMPT_TYPES):
        single_res = parse_llm_response(text, num_objects=1, prompt_type=prompt_type)
        if single_res is not None:
            return single_res

    return None


def apply_limits_buffer(workspace_limits=None, robot_radius_limits=None, buffer=0.01):
    """Applies an inward safety buffer (in meters, default 0.01 = 1cm) to workspace_limits and robot_radius_limits.
    
    For workspace_limits with row [nx, ny, nz, lb, ub], inward buffering tightens the bounds:
        lb_buffered = lb + buffer
        ub_buffered = ub - buffer
    For robot_radius_limits [r_min, r_max]:
        r_min_buffered = r_min + buffer
        r_max_buffered = r_max - buffer
    """
    if not buffer or buffer <= 0:
        return workspace_limits, robot_radius_limits

    buffered_ws = None
    if workspace_limits is not None:
        buffered_ws = []
        for row in workspace_limits:
            if len(row) >= 5:
                nx, ny, nz, lb, ub = row[0], row[1], row[2], row[3], row[4]
                buffered_ws.append([nx, ny, nz, round(lb + buffer, 6), round(ub - buffer, 6)])
            else:
                buffered_ws.append(list(row))

    buffered_radius = None
    if robot_radius_limits is not None and len(robot_radius_limits) >= 2:
        r_min, r_max = robot_radius_limits[0], robot_radius_limits[1]
        buffered_radius = [round(r_min + buffer, 6), round(r_max - buffer, 6)]

    return buffered_ws, buffered_radius


def extract_limits_from_prompt(prompt_text):
    """Extracts workspace_limits and robot_radius_limits from prompt text if present.

    Looks for constraints like:
      - 0.23 <= x <= 0.75
      - -0.40 <= y <= 0.40
      - 0.28 <= sqrt(x^2+y^2) <= 0.75
      - 0.006 <= z <= 0.50
    or interval notation like [min, max] in x / y / z / xy.

    Returns:
        (workspace_limits, robot_radius_limits) or (None, None) if not found.
    """
    if not prompt_text:
        return None, None

    clean_text = (
        prompt_text.replace("\u2212", "-")
        .replace("\u2013", "-")
        .replace("²", "^2")
        .replace("≤", "<=")
        .replace("≥", ">=")
    )
    clean_text = re.sub(r"(?m)^\s*[-*•]\s+", "", clean_text)

    x_m = re.search(r"([-\d.]+)\s*<=?\s*x\s*<=?\s*([-\d.]+)", clean_text)
    y_m = re.search(r"([-\d.]+)\s*<=?\s*y\s*<=?\s*([-\d.]+)", clean_text)
    z_m = re.search(r"([-\d.]+)\s*<=?\s*z\s*<=?\s*([-\d.]+)", clean_text)
    r_m = re.search(r"([-\d.]+)\s*<=?\s*(?:sqrt\([^\)]+\)|radius|xy|\br\b)\s*<=?\s*([-\d.]+)", clean_text)

    if not x_m:
        x_m = re.search(r"\[([-\d.]+),\s*([-\d.]+)\]\s*in\s*x", clean_text)
    if not y_m:
        y_m = re.search(r"\[([-\d.]+),\s*([-\d.]+)\]\s*in\s*y", clean_text)
    if not z_m:
        z_m = re.search(r"\[([-\d.]+),\s*([-\d.]+)\]\s*in\s*z", clean_text)
    if not r_m:
        r_m = re.search(r"\[([-\d.]+),\s*([-\d.]+)\]\s*in\s*(?:xy|radius)", clean_text)

    if not (x_m or y_m or z_m or r_m):
        return None, None

    workspace_limits = []
    if x_m:
        workspace_limits.append([1, 0, 0, float(x_m.group(1)), float(x_m.group(2))])
    if y_m:
        workspace_limits.append([0, 1, 0, float(y_m.group(1)), float(y_m.group(2))])
    if z_m:
        workspace_limits.append([0, 0, 1, float(z_m.group(1)), float(z_m.group(2))])

    robot_radius_limits = None
    if r_m:
        robot_radius_limits = [float(r_m.group(1)), float(r_m.group(2))]

    return workspace_limits if workspace_limits else None, robot_radius_limits


def extract_clearance_from_prompt(prompt_text):
    """Extracts required minimum sample clearance from prompt text if specified, e.g. 0.03."""
    if not prompt_text:
        return None
    m = re.search(r"at\s+least\s+([0-9]*\.?[0-9]+)\s*(?:away|m|\b)", prompt_text, re.IGNORECASE)
    if m:
        try:
            val = float(m.group(1))
            if 0.005 <= val <= 0.2:
                return val
        except ValueError:
            pass
    return None


def validate_sample_limits(sample_xyz, workspace_limits=None, robot_radius_limits=None):
    """Validates sample_xyz [x, y, z] against workspace_limits and robot_radius_limits.
    
    Args:
        sample_xyz: list or array [x, y, z]
        workspace_limits: list of rows [nx, ny, nz, lb, ub] from sampling_c3plus_options.yaml
        robot_radius_limits: list [r_min, r_max] from sampling_c3plus_options.yaml
        
    Returns:
        (is_valid: bool, violation_reason: str)
    """
    if np.asarray(sample_xyz).ndim == 2:
        for i, sample in enumerate(sample_xyz):
            valid, reason = validate_sample_limits(sample, workspace_limits, robot_radius_limits)
            if not valid:
                return False, f"End-effector {i}: {reason}"
        return True, None

    x, y, z = sample_xyz[0], sample_xyz[1], sample_xyz[2]

    # 1. Check workspace limits: for each [nx, ny, nz, lb, ub]:
    # val = nx*x + ny*y + nz*z must satisfy lb <= val <= ub
    if workspace_limits:
        for row in workspace_limits:
            if len(row) >= 5:
                nx, ny, nz, lb, ub = row[0], row[1], row[2], row[3], row[4]
                val = nx * x + ny * y + nz * z
                if val < lb - 1e-6 or val > ub + 1e-6:
                    if nx == 1 and ny == 0 and nz == 0:
                        desc = f"x={x:.4f} is outside [{lb:.4g}, {ub:.4g}]"
                    elif nx == 0 and ny == 1 and nz == 0:
                        desc = f"y={y:.4f} is outside [{lb:.4g}, {ub:.4g}]"
                    elif nx == 0 and ny == 0 and nz == 1:
                        desc = f"z={z:.4f} is outside [{lb:.4g}, {ub:.4g}]"
                    else:
                        desc = f"projection ({nx}*x + {ny}*y + {nz}*z)={val:.4f} is outside [{lb:.4g}, {ub:.4g}]"
                    return False, desc

    # 2. Check radius limits: r = sqrt(x^2 + y^2)
    if robot_radius_limits and len(robot_radius_limits) >= 2:
        r_min, r_max = robot_radius_limits[0], robot_radius_limits[1]
        r = math.sqrt(x**2 + y**2)
        if r < r_min - 1e-6:
            return False, f"distance from origin r={r:.4f} is within exclusion zone (min radius {r_min:.4g})"
        if r > r_max + 1e-6:
            return False, f"distance from origin r={r:.4f} exceeds max robot radius {r_max:.4g}"

    return True, ""


def format_limits_summary(workspace_limits=None, robot_radius_limits=None):
    """Formats workspace and radius limits into clear human-readable bullet points."""
    lines = []
    if workspace_limits:
        for row in workspace_limits:
            if len(row) >= 5:
                nx, ny, nz, lb, ub = row[0], row[1], row[2], row[3], row[4]
                if nx == 1 and ny == 0 and nz == 0:
                    lines.append(f"  - x position must be between {lb:.4g} and {ub:.4g}")
                elif nx == 0 and ny == 1 and nz == 0:
                    lines.append(f"  - y position must be between {lb:.4g} and {ub:.4g}")
                elif nx == 0 and ny == 0 and nz == 1:
                    lines.append(f"  - z height must be between {lb:.4g} and {ub:.4g}")
                else:
                    lines.append(f"  - {nx}*x + {ny}*y + {nz}*z must be between {lb:.4g} and {ub:.4g}")
    if robot_radius_limits and len(robot_radius_limits) >= 2:
        lines.append(f"  - Distance from origin sqrt(x^2 + y^2) must be between {robot_radius_limits[0]:.4g} and {robot_radius_limits[1]:.4g} (NOT within {robot_radius_limits[0]:.4g} of origin)")
    return "\n".join(lines)


def quat_to_rot_matrix(q_wxyz):
    """Converts a normalized quaternion [qw, qx, qy, qz] into a 3x3 rotation matrix."""
    q = np.array(q_wxyz, dtype=np.float64)
    norm = np.linalg.norm(q)
    if norm > 1e-12:
        q = q / norm
    else:
        q = np.array([1.0, 0.0, 0.0, 0.0])
    w, x, y, z = q[0], q[1], q[2], q[3]
    return np.array([
        [1.0 - 2.0 * (y**2 + z**2), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x**2 + z**2), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x**2 + y**2)],
    ], dtype=np.float64)


def fallback_parse_obj(filepath):
    """Fallback OBJ parser to extract triangle vertex arrays if trimesh is unavailable."""
    verts = []
    faces = []
    with open(filepath, "r", errors="ignore") as f:
        for line in f:
            parts = line.strip().split()
            if not parts:
                continue
            if parts[0] == "v" and len(parts) >= 4:
                verts.append([float(parts[1]), float(parts[2]), float(parts[3])])
            elif parts[0] == "f" and len(parts) >= 4:
                idx_list = [int(p.split("/")[0]) - 1 for p in parts[1:]]
                for k in range(1, len(idx_list) - 1):
                    faces.append([idx_list[0], idx_list[k], idx_list[k + 1]])
    V = np.array(verts, dtype=np.float64)
    F = np.array(faces, dtype=np.int32)
    if len(F) == 0:
        return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 3))
    return V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]


def rpy_to_rot_matrix(roll, pitch, yaw):
    """Converts roll, pitch, yaw angles (in radians, intrinsic/extrinsic Drake convention) into a 3x3 rotation matrix."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([
        [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
        [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
        [-sp,   cp*sr,            cp*cr]
    ], dtype=np.float64)


def pose_str_to_transform(pose_str):
    """Converts an SDF/URDF pose string 'x y z [r p y]' into a 4x4 homogenous transformation matrix."""
    T = np.eye(4, dtype=np.float64)
    if not pose_str:
        return T
    parts = [float(x) for x in pose_str.strip().split()]
    if len(parts) >= 3:
        T[:3, 3] = parts[:3]
    if len(parts) >= 6:
        T[:3, :3] = rpy_to_rot_matrix(parts[3], parts[4], parts[5])
    return T


def sdf_to_trimesh(sdf_path):
    """Parses collision geometries from an SDF file and reconstructs a combined 3D trimesh.
    
    Supports primitive shapes (<capsule>, <box>, <cylinder>, <sphere>) and mesh URIs
    transformed by their link and collision poses.
    """
    if not op.exists(sdf_path) or trimesh is None:
        return None
    try:
        with open(sdf_path, "r", errors="ignore") as f:
            text = f.read()
        sanitized = clean_xml_namespaces(text)
        root = ET.fromstring(sanitized)
        sdf_dir = op.dirname(sdf_path)

        sub_meshes = []
        for model in root.iter("model"):
            for link in model.findall("link"):
                link_pose_str = link.findtext("pose")
                link_T = pose_str_to_transform(link_pose_str)
                for coll in link.findall("collision"):
                    coll_pose_str = coll.findtext("pose")
                    coll_T = pose_str_to_transform(coll_pose_str)
                    T = link_T @ coll_T

                    geom = coll.find("geometry")
                    if geom is None or len(geom) == 0:
                        continue
                    child = geom[0]
                    tag = child.tag.split("}")[-1]
                    m = None
                    if tag == "capsule":
                        rad = float(child.findtext("radius", "0.025"))
                        length = float(child.findtext("length", "0.125"))
                        m = trimesh.creation.capsule(height=length, radius=rad, count=[8, 8])
                    elif tag == "box":
                        sz_str = child.findtext("size", "0.1 0.1 0.1")
                        sz = [float(x) for x in sz_str.strip().split()]
                        m = trimesh.creation.box(extents=sz)
                    elif tag == "cylinder":
                        rad = float(child.findtext("radius", "0.025"))
                        length = float(child.findtext("length", "0.125"))
                        m = trimesh.creation.cylinder(radius=rad, height=length, sections=16)
                    elif tag == "sphere":
                        rad = float(child.findtext("radius", "0.025"))
                        m = trimesh.creation.icosphere(subdivisions=2, radius=rad)
                    elif tag == "mesh":
                        uri = child.findtext("uri", "")
                        mesh_file = op.join(sdf_dir, uri) if not op.isabs(uri) else uri
                        if op.exists(mesh_file):
                            m = trimesh.load(mesh_file, process=False)
                            scale_str = child.findtext("scale")
                            if scale_str:
                                scale = [float(x) for x in scale_str.strip().split()]
                                m.apply_scale(scale)

                    if m is not None:
                        m.apply_transform(T)
                        sub_meshes.append(m)

        if sub_meshes:
            if len(sub_meshes) == 1:
                return sub_meshes[0]
            return trimesh.util.concatenate(sub_meshes)
    except Exception as e:
        print(f"[Warning] Failed to construct mesh from SDF {sdf_path}: {e}")
    return None


def load_object_meshes(object_contexts):
    """Preloads 3D triangle data from OBJ meshes or SDF collision geometries for distance queries.
    
    Returns:
        dict mapping object_index -> {
            'name': object_name,
            'v0': (N, 3) ndarray,
            'v1': (N, 3) ndarray,
            'v2': (N, 3) ndarray,
        }
    """
    meshes = {}
    for ctx in object_contexts:
        idx = ctx.get("object_index")
        name = ctx.get("object_name", f"object_{idx}")
        rel_obj = ctx.get("obj_path")
        m = None

        # 1. Try loading from OBJ file
        if rel_obj and rel_obj != "N/A":
            abs_obj = op.join(DAIRLIB_DIR, rel_obj) if not op.isabs(rel_obj) else rel_obj
            if op.exists(abs_obj):
                try:
                    if trimesh is not None:
                        m = trimesh.load(abs_obj, process=False)
                    else:
                        v0, v1, v2 = fallback_parse_obj(abs_obj)
                        meshes[idx] = {
                            "name": name,
                            "v0": v0,
                            "v1": v1,
                            "v2": v2,
                        }
                        print(f"[Mesh] Loaded 3D geometry for Object {idx} ({name}) via fallback: {len(v0)} triangular faces.")
                        continue
                except Exception as e:
                    print(f"[Warning] Could not load mesh for Object {idx} from {abs_obj}: {e}")
            else:
                print(f"[Warning] OBJ file not found for mesh distance: {abs_obj}")

        # 2. If no OBJ mesh loaded, try constructing mesh from SDF collision primitives
        if m is None and ctx.get("sdf_path"):
            abs_sdf = op.join(DAIRLIB_DIR, ctx["sdf_path"]) if not op.isabs(ctx["sdf_path"]) else ctx["sdf_path"]
            m = sdf_to_trimesh(abs_sdf)

        if m is not None:
            faces = np.array(m.faces, dtype=np.int32)
            vertices = np.array(m.vertices, dtype=np.float64)
            v0 = vertices[faces[:, 0]]
            v1 = vertices[faces[:, 1]]
            v2 = vertices[faces[:, 2]]
            meshes[idx] = {
                "name": name,
                "v0": v0,
                "v1": v1,
                "v2": v2,
            }
            print(f"[Mesh] Loaded 3D geometry for Object {idx} ({name}): {len(v0)} triangular faces.")
    return meshes


def load_environment_meshes(env_contexts, ramp_position=None, ramp_orientation=None):
    """Loads transformed 3D world-space triangle data for fixed environment geometry.

    For 3d_printer, applies mesh scale (0.001), local roll (1.5708 rad), and ramp world pose.
    Returns:
        dict mapping env_name -> {
            'name': env_name,
            'v0': (N, 3) ndarray,
            'v1': (N, 3) ndarray,
            'v2': (N, 3) ndarray,
        }
    """
    if not env_contexts:
        return {}

    if ramp_position is None:
        ramp_position = DEFAULT_RAMP_POSITION
    if ramp_orientation is None:
        ramp_orientation = DEFAULT_RAMP_ORIENTATION

    R_world = quat_to_rot_matrix(ramp_orientation)
    roll = 1.5708
    R_local = np.array([
        [1.0, 0.0, 0.0],
        [0.0, np.cos(roll), -np.sin(roll)],
        [0.0, np.sin(roll), np.cos(roll)],
    ])
    R_comb = R_world @ R_local
    p_world = np.array(ramp_position, dtype=np.float64)

    env_meshes = {}
    for env in env_contexts:
        name = env.get("env_name", "environment")
        if "position_xyz" in env:
            R_comb = quat_to_rot_matrix(env["quaternion_wxyz"])
            p_world = np.array(env["position_xyz"], dtype=float)
            mesh_scale = env.get("mesh_scale", 1.0)
        else:
            R_comb = R_world @ R_local
            p_world = np.array(ramp_position, dtype=float)
            mesh_scale = 0.001
        objs = env.get("objs", [])
        all_v0, all_v1, all_v2 = [], [], []

        for obj in objs:
            rel_path = obj.get("path")
            abs_path = op.join(DAIRLIB_DIR, rel_path) if not op.isabs(rel_path) else rel_path
            if not op.exists(abs_path):
                continue
            v0, v1, v2 = fallback_parse_obj(abs_path)
            if len(v0) == 0:
                continue
            v0_w = (R_comb @ (v0 * mesh_scale).T).T + p_world
            v1_w = (R_comb @ (v1 * mesh_scale).T).T + p_world
            v2_w = (R_comb @ (v2 * mesh_scale).T).T + p_world
            all_v0.append(v0_w)
            all_v1.append(v1_w)
            all_v2.append(v2_w)

        if all_v0:
            env_meshes[name] = {
                "name": name,
                "v0": np.vstack(all_v0),
                "v1": np.vstack(all_v1),
                "v2": np.vstack(all_v2),
            }
            print(f"[Mesh] Loaded fixed environment '{name}' with {len(env_meshes[name]['v0'])} triangular faces.")

    return env_meshes


def point_segment_distance(P, A, B):
    """Vectorized distance from point P to line segments A-B."""
    AB = B - A
    AP = P - A
    AB_dot_AB = np.sum(AB * AB, axis=-1)
    AB_dot_AB = np.maximum(AB_dot_AB, 1e-12)
    t = np.clip(np.sum(AP * AB, axis=-1) / AB_dot_AB, 0.0, 1.0)
    closest = A + t[:, None] * AB
    diff = P - closest
    return np.sqrt(np.sum(diff * diff, axis=-1))


def point_mesh_distance(P, v0, v1, v2):
    """Computes exact minimum Euclidean distance from 3D point P to triangular mesh faces (v0, v1, v2)."""
    if len(v0) == 0:
        return float("inf")

    e0 = v1 - v0
    e1 = v2 - v0
    n = np.cross(e0, e1)
    n_len_sq = np.sum(n * n, axis=-1)
    valid = n_len_sq > 1e-18
    n_len = np.sqrt(np.maximum(n_len_sq, 1e-18))
    n_unit = np.where(valid[:, None], n / n_len[:, None], 0.0)

    w = P - v0
    dist_plane = np.sum(w * n_unit, axis=-1)
    P_proj = P - dist_plane[:, None] * n_unit

    # Compute normalized barycentric coordinates of P_proj on triangle (v0, v1, v2)
    b0 = np.sum(np.cross(v2 - v1, P_proj - v1) * n, axis=-1) / np.maximum(n_len_sq, 1e-18)
    b1 = np.sum(np.cross(v0 - v2, P_proj - v2) * n, axis=-1) / np.maximum(n_len_sq, 1e-18)
    b2 = np.sum(np.cross(v1 - v0, P_proj - v0) * n, axis=-1) / np.maximum(n_len_sq, 1e-18)
    inside = (b0 >= -1e-5) & (b1 >= -1e-5) & (b2 >= -1e-5) & valid

    d_seg0 = point_segment_distance(P, v0, v1)
    d_seg1 = point_segment_distance(P, v1, v2)
    d_seg2 = point_segment_distance(P, v2, v0)
    d_boundary = np.minimum(d_seg0, np.minimum(d_seg1, d_seg2))

    dist = np.where(inside, np.abs(dist_plane), d_boundary)
    return float(np.min(dist))


def validate_sample_clearance(sample_xyz, object_poses, object_meshes, env_meshes=None, min_clearance=0.03):
    """Validates that sample_xyz is at least min_clearance away from any object face or environment geometry.
    
    Args:
        sample_xyz: list or array [x, y, z] of proposed sample
        object_poses: list of dicts with 'object_index', 'position_xyz', 'quaternion_wxyz'
        object_meshes: dict mapping object_index -> {'name': str, 'v0': array, 'v1': array, 'v2': array}
        env_meshes: optional dict mapping env_name -> {'name': str, 'v0': array, 'v1': array, 'v2': array}
        min_clearance: float, minimum distance in meters (default 0.03 = 30mm)
        
    Returns:
        (is_valid: bool, violation_reason: str, min_observed_dist: float)
    """
    if np.asarray(sample_xyz).ndim == 2:
        distances = []
        for i, sample in enumerate(sample_xyz):
            valid, reason, distance = validate_sample_clearance(
                sample, object_poses, object_meshes, env_meshes, min_clearance)
            if not valid:
                return False, f"End-effector {i}: {reason}", distance
            distances.append(distance)
        return True, None, min(distances)

    if (not object_poses or not object_meshes) and not env_meshes:
        return True, "", float("inf")

    sample_pt = np.array(sample_xyz, dtype=np.float64)
    min_dist_overall = float("inf")
    worst_reason = ""

    if object_poses and object_meshes:
        for obj in object_poses:
            idx = obj.get("object_index")
            mesh_data = object_meshes.get(idx)
            if mesh_data is None:
                continue
            p = np.array(obj.get("position_xyz", [0, 0, 0]), dtype=np.float64)
            q = np.array(obj.get("quaternion_wxyz", [1, 0, 0, 0]), dtype=np.float64)

            R = quat_to_rot_matrix(q)
            # Transform sample point to object's local body frame: P_body = R.T @ (sample_pt - p)
            P_body = R.T @ (sample_pt - p)
            d = point_mesh_distance(P_body, mesh_data["v0"], mesh_data["v1"], mesh_data["v2"])

            if d < min_dist_overall:
                min_dist_overall = d
                name = mesh_data.get("name", f"object_{idx}")
                worst_reason = (
                    f"distance to Object {idx} ({name}) face is {d:.4f}m, "
                    f"which is less than the required minimum clearance of {min_clearance:.4f}m ({min_clearance * 1000:.1f}mm)"
                )

    if env_meshes:
        for env_name, mesh_data in env_meshes.items():
            if mesh_data is None or len(mesh_data.get("v0", [])) == 0:
                continue
            d = point_mesh_distance(sample_pt, mesh_data["v0"], mesh_data["v1"], mesh_data["v2"])
            if d < min_dist_overall:
                min_dist_overall = d
                worst_reason = (
                    f"distance to fixed environment ({env_name}) geometry is {d:.4f}m, "
                    f"which is less than the required minimum clearance of {min_clearance:.4f}m ({min_clearance * 1000:.1f}mm)"
                )

    if min_dist_overall < min_clearance - 1e-6:
        return False, worst_reason, min_dist_overall

    return True, "", min_dist_overall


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


# ==============================================================================
# Helper Class: Token Logger & Cost Tracker
# ==============================================================================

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
    max_tokens=4096,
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
    # Freeze geometry transforms once for every response and retry in this call.
    object_poses = copy.deepcopy(object_poses)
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


def query_anthropic_with_reprompt(
    client,
    model,
    system_context,
    user_prompt,
    conversation_history=None,
    service_tier="standard",
    num_objects=2,
    max_reprompts=2,
    max_tokens=10000,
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
):
    """Queries the Anthropic Messages API (Opus / Fable), retaining multi-turn context and reprompting if needed.

    backend="cli" runs each request through the Claude Code CLI instead (not
    for Fable): session_id is the Claude CLI session to continue (None starts
    one), and the returned response_id is the new session id. Fast mode, task
    budgets, and refusal fallbacks are API-only.

    The API is stateless, so the whole history is resent each turn. Assistant
    turns are stored as full content blocks (thinking blocks included) so the
    model keeps its reasoning across turns, and automatic prompt caching makes
    the resent prefix (system context with mesh geometry + earlier turns) bill
    at cache-read rates.
    """
    use_cli = backend == "cli"
    if anthropic is None and not use_cli:
        raise RuntimeError("The 'anthropic' package is required for --provider anthropic (pip install anthropic).")
    object_poses = copy.deepcopy(object_poses)
    model = normalize_anthropic_model(model)
    if use_cli and not anthropic_model_in_claude_cli(model):
        raise ValueError(f"{model} is not available in the Claude CLI by default; use the API backend.")
    current_session = session_id
    spec = ANTHROPIC_MODEL_SPECS[model]
    thinking, effort = anthropic_reasoning_config(
        model, reasoning_effort, summarize=reasoning_trace_logger is not None
    )
    effort_label = effort or "none"

    use_fast = bool(service_tier and str(service_tier).lower() == "fast")
    if use_fast and use_cli:
        print("[Anthropic Warning] Fast mode is API-only; the Claude CLI uses standard speed.")
        use_fast = False
    if use_fast and not spec["fast"]:
        print(f"[Anthropic Warning] Fast mode is not available for {model}; using standard speed.")
        use_fast = False
    use_fallbacks = bool(fallbacks and fallbacks != "none" and spec["fallbacks"] and not use_cli)

    if max_tokens is None or max_tokens <= 0:
        max_tokens = 64000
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
        via = "Claude CLI" if use_cli else "Anthropic"
        print(f"\n[{via}] Sending request to {model} (attempt {attempt + 1}/{max_reprompts + 1}, "
              f"effort={effort_label}{fast_info}{fb_info}{tb_info}, context={len(turn_messages)} msgs, "
              f"obj_geom={'yes' if include_obj else 'retained'}, max_tokens={max_tokens})...")
        t0 = time.time()
        if use_cli:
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
                print(f"[Anthropic Error] Claude CLI: {e}")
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
            print(f"[Anthropic Warning] Attempt {attempt + 1}: LLM output contains null. Finite numeric coordinates are required.")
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
                        f"[Anthropic Warning] Attempt {attempt + 1}: "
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
                    print(f"[Anthropic Warning] Attempt {attempt + 1}: Sample {sample_disp} violates workspace limits: {limit_violation}")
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
                        print(f"[Anthropic Warning] Attempt {attempt + 1}: Sample {sample_disp} violates clearance: {clearance_violation}")
                        parsed = None
                    else:
                        print(f"[Clearance] Sample {sample_disp} satisfies clearance (closest surface: {min_d:.4f}m >= {min_sample_clearance:.4f}m)")

        success = parsed is not None
        tier_label = "fast" if fast_billed else "standard"
        if token_logger is not None:
            token_logger.log_attempt(
                event_idx=event_idx,
                attempt=attempt + 1,
                provider="anthropic",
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
        print("[Anthropic] Response Content:")
        print("--------------------------------------------------")
        print(content)
        print("--------------------------------------------------")

        if refused:
            details = getattr(message, "stop_details", None)
            category = getattr(details, "category", None) if details else None
            print(f"[Anthropic Error] Request declined by safety classifiers (stop_reason=refusal, category={category}). "
                  "Not reprompting; the same request would be declined again.")
            return None

        if parsed is not None:
            t_total_prompt = time.time() - t_query_total
            print(f"[Timing] Total prompt time: {t_total_prompt:.2f}s (verified valid output on attempt {attempt + 1})")
            print("[Anthropic] Successfully verified output format, workspace limits, and object clearance!")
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
            print(f"[Anthropic Error] Response hit max_tokens={max_tokens} before a parseable answer "
                  "(thinking counts toward max_tokens). Raise --max-tokens or lower --reasoning-effort.")
            return None

        if attempt < max_reprompts:
            if clearance_violation and state_from_images_only:
                print("[Anthropic] Rejecting sample locally and resampling without state-derived feedback.")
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
                print(f"[Anthropic] Rejecting attempt {attempt + 1} due to surface clearance violation. Reprompting with constraint reminder...")
                last_reprompt_feedback = (
                    f"[IMPORTANT CORRECTION]: Previous proposed sample location {disp} was REJECTED because it is too close to a surface:\n"
                    f"  - {clearance_violation}\n"
                    f"The end-effector sample MUST have at least {min_sample_clearance:.3g}m ({min_sample_clearance * 1000:.1f}mm) clearance away from ALL object and ramp surfaces, "
                    f"measured from the center of the spherical end-effector.\n"
                    f"Please choose a different sample location {sample_fmt} that maintains at least {min_sample_clearance:.3g}m clearance from every surface."
                )
            elif limit_violation:
                print(f"[Anthropic] Rejecting attempt {attempt + 1} due to workspace limit violation. Reprompting with constraint reminder...")
                last_reprompt_feedback = (
                    f"[IMPORTANT CORRECTION]: Previous proposed sample location {disp} was REJECTED because it violated workspace limits:\n"
                    f"  - {limit_violation}\n"
                    f"Please choose a different sample location {sample_fmt} that strictly obeys all workspace and radius limits:\n"
                    f"{format_limits_summary(workspace_limits, robot_radius_limits)}"
                )
            elif format_violation:
                print(f"[Anthropic] Rejecting attempt {attempt + 1} due to format error: {format_violation}. Retrying with format correction...")
                last_reprompt_feedback = (
                    f"[IMPORTANT FORMAT REMINDER]: {format_violation}\n"
                    f"Output ONLY the {num_lines_str} in the exact format required:\n"
                    f"{format_template_str}\n"
                    f"with no markdown, explanations, or commentary."
                )
            else:
                print("[Anthropic] Output did not match required format. Retrying with format correction...")
                last_reprompt_feedback = (
                    f"[IMPORTANT FORMAT REMINDER]: Previous attempt failed to parse.\n"
                    f"Output ONLY the {num_lines_str} in the exact format required:\n"
                    f"{format_template_str}\n"
                    f"with no markdown, explanations, or commentary."
                )
        else:
            if clearance_violation:
                print(f"[Anthropic Error] Exceeded max reprompts ({max_reprompts}). Last attempt rejected due to object clearance: {clearance_violation}")
            elif limit_violation:
                print(f"[Anthropic Error] Exceeded max reprompts ({max_reprompts}). Last attempt rejected due to workspace limits: {limit_violation}")
            elif format_violation:
                print(f"[Anthropic Error] Exceeded max reprompts ({max_reprompts}). Last attempt rejected due to format error: {format_violation}")
            else:
                print(f"[Anthropic Error] Exceeded max reprompts ({max_reprompts}). Output did not match required format.")
            return None

    return None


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
    max_tokens=4096,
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


# ==============================================================================
# LCM Broadcaster Thread (matching publish_llm_subgoal_and_sample.py)
# ==============================================================================

class LCMBroadcaster:
    """Streams LCM sample and subgoal messages at a fixed rate until stopped."""

    def __init__(self, lcm_url, sample_channel, subgoal_channel, rate_hz=10.0,
                 refresh_timestamps=True):
        self.lcm_url = lcm_url
        self.sample_channel = sample_channel
        self.subgoal_channel = subgoal_channel
        self.refresh_timestamps = refresh_timestamps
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
                    if self.refresh_timestamps:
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

def prepare_anything_prompt(template, num_objects):
    """Expand object-count sections once; keep pose placeholders for each query."""
    if num_objects < 1:
        raise ValueError("The anything example must configure at least one object in sim_params.yaml")
    current_poses, final_poses = [], []
    output_lines = ["sample location: [x, y]"]
    for i in range(num_objects):
        current_poses.extend([
            f"  Object {i} ({{object {i}}}) Pose:",
            f"    Orientation [qw, qx, qy, qz]: {{object {i} orientation}}",
            f"    Position    [x, y, z]:        {{object {i} position}}",
        ])
        final_poses.extend([
            f"  Object {i} Pose:",
            f"    Orientation [qw, qx, qy, qz]: {{object {i} final orientation goal}}",
            f"    Position    [x, y, z]:        {{object {i} final position goal}}",
        ])
        output_lines.extend([
            f"object {i} goal orientation: [w{i}, x{i}, y{i}, z{i}]",
            f"object {i} goal position: [x{i}, y{i}, z{i}]",
        ])
    replacements = {
        "{num_objects}": str(num_objects),
        "{object current poses}": "\n".join(current_poses),
        "{object final poses}": "\n".join(final_poses),
        "{subgoal output format}": "\n".join(output_lines),
        "{response line count}": str(1 + 2 * num_objects),
    }
    for placeholder, value in replacements.items():
        template = template.replace(placeholder, value)
    return template


class LLMQueryController:
    """Monitors LCM traffic and triggers Ollama queries upon repositioning."""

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
              f"(not applied to Anthropic models) | Service tier: {self.service_tier}")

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
            cli_name, cli_env = (("claude", CLAUDE_CLI_ENV) if self.provider == "anthropic"
                                 else ("codex", CODEX_CLI_ENV))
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
        """Token-based context reset. Anthropic models keep their context: the
        per-token cost does not grow as the window fills."""
        if getattr(self, "provider", None) == "anthropic":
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
            timed_out = not msg.is_c3_mode and msg.mode_switch_reason == 6
            new_timeout = timed_out and not getattr(self, "_reposition_timeout_active", False)
            self._reposition_timeout_active = timed_out
            if new_timeout:
                print("[LCM] Reposition timed out; requesting a new LLM proposal.")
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
                      else getattr(self.args, "max_tokens", 4096))
        print(f"[Context] Output token limit for this prompt: {max_tokens} "
              f"({'first prompt in context' if is_base else 'later prompt in context'})")
        # Reload limits and clearance dynamically.  Only the planar anything
        # demo reads sampling z_height; 3D samples retain the LLM-provided z.
        self.workspace_limits, self.robot_radius_limits = self.load_c3_limits(prompt_text=selected_template)
        self.min_sample_clearance = self.load_sample_clearance(prompt_text=selected_template)
        if self.prompt_type in ("anything", "T_in_hole"):
            self.z_height = self.load_sampling_z_height()
        if self.provider == "anthropic":
            parsed_llm = query_anthropic_with_reprompt(
                client=self.anthropic_client,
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


# ==============================================================================
# CLI Entrypoint
# ==============================================================================

def main(controller_cls=LLMQueryController, configure_parser=None):
    parser = argparse.ArgumentParser(
        description="Query LLM (OpenAI, Anthropic, or Ollama) to guide LLM_c3_controller in repositioning mode."
    )
    parser.add_argument("--num-end-effectors", type=int, default=1,
                        help="Number of ordered Cartesian XYZ end-effectors (default: 1)")
    parser.add_argument("--demo-dir", default=None,
                        help="Example directory containing parameters and prompt templates")
    parser.add_argument(
        "--provider",
        type=str,
        choices=["openai", "anthropic", "ollama"],
        default="anthropic",
        help="LLM provider: 'openai' (default), 'anthropic' (Claude Opus / Fable), or 'ollama'",
    )
    parser.add_argument(
        "--llm-backend", "--llm_backend",
        type=str,
        choices=list(LLM_BACKENDS),
        default="auto",
        help="How to reach the model: 'auto' (default: OpenAI models via the Codex CLI, Anthropic "
             "models via the Claude CLI except Fable, which is not in the Claude CLI by default and "
             "uses the Anthropic API), 'cli' (same, but error for Fable), or 'api' (HTTP APIs for all). "
             f"Executables come from PATH or ${CODEX_CLI_ENV} / ${CLAUDE_CLI_ENV}.",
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
             "'claude-fable-5-2', or aliases 'opus', 'fable', 'opus-5', 'fable-5.1' for anthropic; 'deepseek-r1:32b' for ollama)",
    )
    parser.add_argument(
        "--reasoning-effort", "--reasoning_effort",
        type=str,
        default=None,
        choices=["none", "low", "medium", "high", "xhigh", "max"],
        help="Reasoning effort (default: low for every provider and model). Fable and Opus 5.5 "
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
        default=20000,
        help="Maximum output tokens, thinking included, for the first prompt in a context "
             "(the base prompt) (default: 20000; use -1 for unlimited)",
    )
    parser.add_argument(
        "--max-tokens",
        type=int,
        default=10000,
        help="Maximum output tokens, thinking included, for every later prompt in the context "
             "(default: 10000; use -1 for unlimited)",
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

    controller = controller_cls(args)
    controller.run()


if __name__ == "__main__":
    main()
