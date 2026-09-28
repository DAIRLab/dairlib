#!/usr/bin/env python3
"""Publishes LCM messages for LLM_sample and LLM_subgoal for LLM_c3_controller.

Supports single or multiple objects when specifying subgoals.
"""

import argparse
import json
import os
import os.path as op
import sys
import time
import lcm

# python3 examples/sampling_c3/publish_llm_subgoal_and_sample.py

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
# DEFAULT PARAMETERS (Easily configurable within the script)
# ==============================================================================

# LCM Channels & URL
DEFAULT_LCM_URL = "udpm://239.255.76.67:7667?ttl=0"
DEFAULT_SAMPLE_CHANNEL = "LLM_SAMPLE"
DEFAULT_SUBGOAL_CHANNEL = "LLM_SUBGOAL"
DEFAULT_ACTUAL_CHANNEL = "C3_ACTUAL"

# 1. Sample Parameter (3-dimensional end-effector repositioning target [x, y, z])
DEFAULT_SAMPLE = [0.4950, -0.1700, 0.002]

# 2. Multi-object default targets (matching 2-object Franka simulation):
# Layout for N objects (total dimension = 6 + 13N):
#   [0:3]           ee_position          (x, y, z)
#   [3 : 3+7N]      object_poses         (qw, qx, qy, qz, x, y, z) for each object
#   [3+7N : 6+7N]   ee_velocity          (vx, vy, vz)
#   [6+7N : 6+13N]  object_velocities    (wx, wy, wz, vx, vy, vz) for each object

DEFAULT_OBJECTS_QUAT = [
    [0.9997, 0.0114, -0.0209, -0.0109],
    [-0.1334, 0.0015, 0.0007, 0.9913],
]
DEFAULT_OBJECTS_POS = [
    [0.4400, -0.0726, -0.0111],
    [0.5600, 0.0094, -0.0119],
]
DEFAULT_EE_POS = [0.5, 0.1, 0.0546]             # Hovering 0.06m above object 0
DEFAULT_EE_VEL = [0.0, 0.0, 0.0]                 # Zero EE velocity

# Backwards compatibility single-object defaults
DEFAULT_OBJ_POS = DEFAULT_OBJECTS_POS[0]
DEFAULT_OBJ_QUAT = DEFAULT_OBJECTS_QUAT[0]
DEFAULT_OBJ_ANG_VEL = [0.0, 0.0, 0.0]
DEFAULT_OBJ_LIN_VEL = [0.0, 0.0, 0.0]

DEFAULT_PUBLISH_RATE = 10.0  # Hz


# ==============================================================================
# Helper Functions
# ==============================================================================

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


def flatten_nested(val):
    """Flattens arbitrarily nested lists or tuples into a 1D list."""
    out = []
    if isinstance(val, (list, tuple)):
        for item in val:
            out.extend(flatten_nested(item))
    else:
        out.append(val)
    return out


def parse_positions(val):
    """Parses positions into a list of 3-element [x, y, z] lists.
    
    Accepts:
      - list of 3-element lists/tuples: [[x0, y0, z0], [x1, y1, z1], ...]
      - flat list of length 3*N
      - JSON string or single 3-element list
    """
    if val is None:
        return None
    if isinstance(val, str):
        try:
            val = json.loads(val)
        except json.JSONDecodeError:
            val = [float(x) for x in val.replace(",", " ").split()]

    flat = []
    for item in flatten_nested(val):
        if isinstance(item, str):
            item_str = item.strip("[](), ")
            if not item_str:
                continue
            for piece in item_str.replace(",", " ").split():
                flat.append(float(piece))
        else:
            flat.append(float(item))

    if len(flat) % 3 != 0 or len(flat) == 0:
        raise ValueError(
            f"Object positions must have a total number of values divisible by 3, "
            f"got {len(flat)} values: {flat}"
        )
    return [flat[i : i + 3] for i in range(0, len(flat), 3)]


def parse_quaternions(val):
    """Parses orientations into a list of 4-element [qw, qx, qy, qz] lists.
    
    Accepts:
      - list of 4-element lists/tuples: [[qw0, qx0, qy0, qz0], ...]
      - flat list of length 4*N
      - JSON string or single 4-element list
    """
    if val is None:
        return None
    if isinstance(val, str):
        try:
            val = json.loads(val)
        except json.JSONDecodeError:
            val = [float(x) for x in val.replace(",", " ").split()]

    flat = []
    for item in flatten_nested(val):
        if isinstance(item, str):
            item_str = item.strip("[](), ")
            if not item_str:
                continue
            for piece in item_str.replace(",", " ").split():
                flat.append(float(piece))
        else:
            flat.append(float(item))

    if len(flat) % 4 != 0 or len(flat) == 0:
        raise ValueError(
            f"Object orientations must have a total number of values divisible by 4, "
            f"got {len(flat)} values: {flat}"
        )
    return [flat[i : i + 4] for i in range(0, len(flat), 4)]


def fetch_current_lcs_state(lcm_url, actual_channel=DEFAULT_ACTUAL_CHANNEL, timeout=0.5):
    """Fetches the current multi-object state from LCM C3_ACTUAL channel."""
    lc = lcm.LCM(lcm_url) if lcm_url else lcm.LCM()
    received = {}

    def on_actual(ch, data):
        msg = dairlib.lcmt_c3_state.decode(data)
        received["msg"] = msg

    sub = lc.subscribe(actual_channel, on_actual)
    start_time = time.time()
    while "msg" not in received and (time.time() - start_time) < timeout:
        lc.handle_timeout(50)
    lc.unsubscribe(sub)

    if "msg" in received:
        msg = received["msg"]
        n = msg.num_states
        if (n - 6) % 13 == 0 and n >= 19:
            num_objects = (n - 6) // 13
            ee_pos = msg.state[0:3]
            objects_pos = []
            objects_quat = []
            for i in range(num_objects):
                pose_idx = 3 + 7 * i
                quat = msg.state[pose_idx : pose_idx + 4]
                pos = msg.state[pose_idx + 4 : pose_idx + 7]
                objects_quat.append(quat)
                objects_pos.append(pos)
            return {
                "num_objects": num_objects,
                "ee_pos": ee_pos,
                "objects_pos": objects_pos,
                "objects_quat": objects_quat,
            }
    return None


def create_sample_message(sample, utime=None):
    """Creates a dairlib.lcmt_c3_state message for the sample point (3-dim)."""
    assert len(sample) == 3, f"Sample must be 3 elements [x, y, z], got {len(sample)}"
    msg = dairlib.lcmt_c3_state()
    msg.utime = int(time.time() * 1e6) if utime is None else utime
    msg.num_states = 3
    msg.state = [float(v) for v in sample]
    msg.state_names = ["sample_x", "sample_y", "sample_z"]
    return msg


def create_subgoal_message(
    ee_pos=None,
    objects_pos=None,
    objects_quat=None,
    ee_vel=None,
    objects_ang_vel=None,
    objects_lin_vel=None,
    raw_state=None,
    utime=None,
    # Backwards compatibility kwargs:
    obj_pos=None,
    obj_quat=None,
    obj_ang_vel=None,
    obj_lin_vel=None,
):
    """Creates a dairlib.lcmt_c3_state message for the desired subgoal (6 + 13N dim).
    
    Supports 1, 2, or N objects.
    """
    if raw_state is not None:
        state = [float(v) for v in raw_state]
        num_states = len(state)
        if (num_states - 6) % 13 == 0 and num_states >= 19:
            num_objects = (num_states - 6) // 13
            state_names = generate_state_names(num_objects)
        else:
            state_names = [f"state_{i}" for i in range(num_states)]
    else:
        # Fall back to backwards compatibility kwargs if needed
        if objects_pos is None:
            objects_pos = obj_pos
        if objects_quat is None:
            objects_quat = obj_quat
        if objects_ang_vel is None:
            objects_ang_vel = obj_ang_vel
        if objects_lin_vel is None:
            objects_lin_vel = obj_lin_vel

        # Parse positions and orientations
        if objects_pos is None:
            parsed_pos = [list(p) for p in DEFAULT_OBJECTS_POS]
        else:
            parsed_pos = parse_positions(objects_pos)

        if objects_quat is None:
            parsed_quat = [list(q) for q in DEFAULT_OBJECTS_QUAT]
        else:
            parsed_quat = parse_quaternions(objects_quat)

        num_objects = max(len(parsed_pos), len(parsed_quat))

        # Pad positions if needed
        for i in range(len(parsed_pos), num_objects):
            if i < len(DEFAULT_OBJECTS_POS):
                parsed_pos.append(list(DEFAULT_OBJECTS_POS[i]))
            else:
                parsed_pos.append([0.0, 0.0, 0.0])

        # Pad quaternions if needed
        for i in range(len(parsed_quat), num_objects):
            if i < len(DEFAULT_OBJECTS_QUAT):
                parsed_quat.append(list(DEFAULT_OBJECTS_QUAT[i]))
            else:
                parsed_quat.append([1.0, 0.0, 0.0, 0.0])

        if ee_pos is None:
            # Default EE position hovering above object 0
            ee_pos = list(DEFAULT_EE_POS)
        assert len(ee_pos) == 3, f"ee_pos must have 3 elements [x, y, z], got {len(ee_pos)}"

        if ee_vel is None:
            ee_vel = list(DEFAULT_EE_VEL)
        assert len(ee_vel) == 3, f"ee_vel must have 3 elements, got {len(ee_vel)}"

        if objects_ang_vel is None:
            parsed_ang_vel = [[0.0, 0.0, 0.0] for _ in range(num_objects)]
        else:
            parsed_ang_vel = parse_positions(objects_ang_vel)
            while len(parsed_ang_vel) < num_objects:
                parsed_ang_vel.append([0.0, 0.0, 0.0])

        if objects_lin_vel is None:
            parsed_lin_vel = [[0.0, 0.0, 0.0] for _ in range(num_objects)]
        else:
            parsed_lin_vel = parse_positions(objects_lin_vel)
            while len(parsed_lin_vel) < num_objects:
                parsed_lin_vel.append([0.0, 0.0, 0.0])

        # Construct full state vector:
        # [ee_pos(3), obj_0_pose(7), ..., obj_N_pose(7), ee_vel(3), obj_0_vel(6), ..., obj_N_vel(6)]
        state = list(ee_pos)
        for i in range(num_objects):
            state.extend(parsed_quat[i])
            state.extend(parsed_pos[i])
        state.extend(ee_vel)
        for i in range(num_objects):
            state.extend(parsed_ang_vel[i])
            state.extend(parsed_lin_vel[i])

        num_states = len(state)
        state_names = generate_state_names(num_objects)

    msg = dairlib.lcmt_c3_state()
    msg.utime = int(time.time() * 1e6) if utime is None else utime
    msg.num_states = num_states
    msg.state = [float(v) for v in state]
    msg.state_names = state_names
    return msg


def main():
    parser = argparse.ArgumentParser(
        description="Publish LCM sample and subgoal messages for LLM_c3_controller (supports multiple objects)."
    )
    parser.add_argument(
        "--lcm-url",
        type=str,
        default=DEFAULT_LCM_URL,
        help=f"LCM URL (default: {DEFAULT_LCM_URL})",
    )
    parser.add_argument(
        "--sample-channel",
        type=str,
        default=DEFAULT_SAMPLE_CHANNEL,
        help=f"LCM channel for sample (default: {DEFAULT_SAMPLE_CHANNEL})",
    )
    parser.add_argument(
        "--subgoal-channel",
        type=str,
        default=DEFAULT_SUBGOAL_CHANNEL,
        help=f"LCM channel for subgoal (default: {DEFAULT_SUBGOAL_CHANNEL})",
    )
    parser.add_argument(
        "--sample",
        nargs=3,
        type=float,
        default=DEFAULT_SAMPLE,
        metavar=("X", "Y", "Z"),
        help=f"Sample repositioning target [x, y, z] (default: {DEFAULT_SAMPLE})",
    )
    parser.add_argument(
        "--ee-pos",
        nargs=3,
        type=float,
        default=None,
        metavar=("X", "Y", "Z"),
        help="EE position in subgoal [x, y, z] (default: hover 0.06m above target object)",
    )
    parser.add_argument(
        "--obj-pos",
        nargs="+",
        action="append",
        help=(
            "Object position(s) [x, y, z]. Can specify multiple objects as grouped floats "
            "(e.g. --obj-pos 0.5 0.1 -0.0054 0.5 -0.1 -0.0046), repeated flags, or JSON."
        ),
    )
    parser.add_argument(
        "--obj-quat",
        nargs="+",
        action="append",
        help=(
            "Object orientation quaternion(s) [qw, qx, qy, qz]. Can specify multiple objects "
            "as grouped floats, repeated flags, or JSON."
        ),
    )
    parser.add_argument(
        "--obj-idx",
        type=int,
        default=None,
        help=(
            "Target specific object index (0-indexed) to update. "
            "When set, updates only this object's pose in the multi-object goal "
            "while leaving other objects at their default/current poses."
        ),
    )
    parser.add_argument(
        "--from-current",
        action="store_true",
        help="Initialize base object poses from C3_ACTUAL instead of default parameters.",
    )
    parser.add_argument(
        "--ee-vel",
        nargs=3,
        type=float,
        default=DEFAULT_EE_VEL,
        metavar=("VX", "VY", "VZ"),
        help=f"EE velocity in subgoal (default: {DEFAULT_EE_VEL})",
    )
    parser.add_argument(
        "--raw-subgoal",
        nargs="+",
        type=float,
        default=None,
        help="Raw full state vector for subgoal (overrides individual components)",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=DEFAULT_PUBLISH_RATE,
        help=f"Publishing rate in Hz (default: {DEFAULT_PUBLISH_RATE} Hz)",
    )
    parser.add_argument(
        "--once",
        action="store_true",
        help="Publish messages once and exit instead of streaming at --rate",
    )

    args = parser.parse_args()

    lc = lcm.LCM(args.lcm_url) if args.lcm_url else lcm.LCM()

    # Determine base object positions and orientations
    if args.from_current:
        print(f"Reading current object poses from '{DEFAULT_ACTUAL_CHANNEL}'...")
        curr = fetch_current_lcs_state(args.lcm_url, DEFAULT_ACTUAL_CHANNEL)
        if curr is not None:
            base_objects_pos = curr["objects_pos"]
            base_objects_quat = curr["objects_quat"]
            print(f"  Initialized {curr['num_objects']} object(s) from current actual state.")
        else:
            print("  Warning: Timeout waiting for actual state. Falling back to defaults.")
            base_objects_pos = [list(p) for p in DEFAULT_OBJECTS_POS]
            base_objects_quat = [list(q) for q in DEFAULT_OBJECTS_QUAT]
    else:
        base_objects_pos = [list(p) for p in DEFAULT_OBJECTS_POS]
        base_objects_quat = [list(q) for q in DEFAULT_OBJECTS_QUAT]

    # Parse user-supplied object positions and quats
    parsed_user_pos = parse_positions(args.obj_pos) if args.obj_pos is not None else None
    parsed_user_quat = parse_quaternions(args.obj_quat) if args.obj_quat is not None else None

    # Handle --obj-idx modification
    if args.obj_idx is not None:
        idx = args.obj_idx
        # Expand base objects if idx exceeds current count
        while len(base_objects_pos) <= idx:
            base_objects_pos.append([0.0, 0.0, 0.0])
            base_objects_quat.append([1.0, 0.0, 0.0, 0.0])

        if parsed_user_pos is not None:
            base_objects_pos[idx] = parsed_user_pos[0]
        if parsed_user_quat is not None:
            base_objects_quat[idx] = parsed_user_quat[0]

        final_objects_pos = base_objects_pos
        final_objects_quat = base_objects_quat

        # If ee_pos not explicitly specified, default to hovering 0.06m above this target object
        if args.ee_pos is None:
            target_p = final_objects_pos[idx]
            ee_pos = [target_p[0], target_p[1], target_p[2] + 0.06]
        else:
            ee_pos = args.ee_pos
    else:
        final_objects_pos = parsed_user_pos if parsed_user_pos is not None else base_objects_pos
        final_objects_quat = parsed_user_quat if parsed_user_quat is not None else base_objects_quat
        if args.ee_pos is None:
            target_p = final_objects_pos[0]
            ee_pos = [target_p[0], target_p[1], target_p[2] + 0.06]
        else:
            ee_pos = args.ee_pos

    sample_msg = create_sample_message(args.sample)
    subgoal_msg = create_subgoal_message(
        ee_pos=ee_pos,
        objects_pos=final_objects_pos,
        objects_quat=final_objects_quat,
        ee_vel=args.ee_vel,
        raw_state=args.raw_subgoal,
    )

    print("==================================================")
    print("Publishing LLM Sample & Subgoal LCM Messages")
    print("==================================================")
    print(f"LCM URL:         {args.lcm_url}")
    print(f"Sample Channel:  {args.sample_channel}")
    print(f"Sample Point:    {sample_msg.state}")
    print(f"Subgoal Channel: {args.subgoal_channel}")
    num_objs = (subgoal_msg.num_states - 6) // 13 if (subgoal_msg.num_states - 6) % 13 == 0 else 0
    if num_objs > 0:
        print(f"Subgoal Dim:     {subgoal_msg.num_states} ({num_objs} object{'s' if num_objs > 1 else ''})")
        p_ee = subgoal_msg.state[0:3]
        print(f"  EE Pos [x, y, z]:              [{p_ee[0]:.4f}, {p_ee[1]:.4f}, {p_ee[2]:.4f}]")
        for i in range(num_objs):
            q = subgoal_msg.state[3 + 7*i : 3 + 7*i + 4]
            p = subgoal_msg.state[3 + 7*i + 4 : 3 + 7*i + 7]
            print(f"  Object {i}:")
            print(f"    Orientation [qw, qx, qy, qz]: [{q[0]:.4f}, {q[1]:.4f}, {q[2]:.4f}, {q[3]:.4f}]")
            print(f"    Position    [x, y, z]:        [{p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}]")
    else:
        print(f"Subgoal Dim:     {subgoal_msg.num_states}")
        print(f"Subgoal State:   {subgoal_msg.state}")
    print("==================================================")

    if args.once:
        now = int(time.time() * 1e6)
        sample_msg.utime = now
        subgoal_msg.utime = now
        lc.publish(args.sample_channel, sample_msg.encode())
        lc.publish(args.subgoal_channel, subgoal_msg.encode())
        print("Published 1 message to both channels successfully.")
        return

    period = 1.0 / args.rate if args.rate > 0 else 0.1
    print(f"Streaming messages at {args.rate:.1f} Hz (Press Ctrl+C to stop)...")
    count = 0
    try:
        while True:
            now = int(time.time() * 1e6)
            sample_msg.utime = now
            subgoal_msg.utime = now
            lc.publish(args.sample_channel, sample_msg.encode())
            lc.publish(args.subgoal_channel, subgoal_msg.encode())
            count += 1
            if count % int(max(1, args.rate)) == 0:
                print(f"[{count} msgs sent] Publishing on {args.sample_channel} and {args.subgoal_channel}")
            time.sleep(period)
    except KeyboardInterrupt:
        print(f"\nStopped after sending {count} messages.")


if __name__ == "__main__":
    main()
