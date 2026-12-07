"""Prompt templates and demo-specific placeholder helpers."""

import json
import re

import numpy as np

_TEMPLATE_OUTPUT_BUDGET = re.compile(
    r"^Output length: your whole response, including your private reasoning, "
    r"is limited to [\d,]+ tokens\.[^\r\n]*(?:\r?\n)?",
    re.MULTILINE,
)


def with_output_token_budget(prompt, max_tokens):
    """Use the request's budget in text and image-backed prompts."""
    instruction = ""
    if max_tokens is not None and max_tokens > 0:
        instruction = (
            f"Your whole response, including private reasoning, must fit within "
            f"{max_tokens:,} tokens. Keep your reasoning brief and leave room "
            "for the complete required output."
        )
    if isinstance(prompt, str):
        text = _TEMPLATE_OUTPUT_BUDGET.sub("", prompt)
        return f"{text.rstrip()}\n\n{instruction}" if instruction else text

    parts = [
        {**part, "text": _TEMPLATE_OUTPUT_BUDGET.sub("", part.get("text", ""))}
        if isinstance(part, dict) and part.get("type") in ("input_text", "text")
        else part
        for part in prompt
    ]
    if instruction:
        parts.append({"type": "input_text", "text": instruction})
    return parts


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
