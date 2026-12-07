"""Parse LLM responses and validate workspaces and sample locations."""

import json
import math
import re

import numpy as np

from .lcm_io import _end_effector_count, _xyz_blocks
from .prompts import SPATIAL_PROMPT_TYPES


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
