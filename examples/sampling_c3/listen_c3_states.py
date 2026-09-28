#!/usr/bin/env python3
"""Listens to LCM channels to return the current (actual) and final target LCS state vectors."""

import argparse
import json
import os
import os.path as op
import sys
import time
import lcm
import numpy as np

# python3 examples/sampling_c3/listen_c3_states.py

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
# DEFAULT PARAMETERS
# ==============================================================================
DEFAULT_LCM_URL = "udpm://239.255.76.67:7667?ttl=0"
DEFAULT_ACTUAL_CHANNEL = "C3_ACTUAL"
DEFAULT_FINAL_TARGET_CHANNEL = "C3_FINAL_TARGET"
DEFAULT_SUBGOAL_TARGET_CHANNEL = "C3_TARGET"
DEFAULT_TIMEOUT = 10.0  # seconds


# ==============================================================================
# State Vector Parser
# ==============================================================================

def parse_state_vector(state, state_names=None):
    """Parses a 1D state vector into named structured dictionary components.
    
    LCS State layout for N objects (length 6 + 13N):
      [0:3]       EE position (x, y, z)
      [3:3+7N]    Object poses (each: 4 quat [qw, qx, qy, qz] + 3 pos [x, y, z])
      [3+7N:6+7N] EE velocity (vx, vy, vz)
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


def format_state_summary(title, channel, parsed, utime=None):
    """Returns a readable multi-line formatted string representing pose information."""
    lines = []
    lines.append(f"{title} [{channel}]:")
    lines.append(f"  Dimension: {parsed['dim']}")
    if utime is not None:
        lines.append(f"  Timestamp (utime): {utime} us")
        
    if "ee_position" in parsed:
        p_ee = parsed["ee_position"]
        lines.append(f"  End Effector Pos [x, y, z]:    [{p_ee[0]:.4f}, {p_ee[1]:.4f}, {p_ee[2]:.4f}]")
        for obj in parsed["objects"]:
            idx = obj["object_index"]
            q = obj["quaternion_wxyz"]
            p = obj["position_xyz"]
            lines.append(f"  Object {idx} Pose:")
            lines.append(f"    Orientation [qw, qx, qy, qz]: [{q[0]:.4f}, {q[1]:.4f}, {q[2]:.4f}, {q[3]:.4f}]")
            lines.append(f"    Position    [x, y, z]:        [{p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}]")
    else:
        lines.append(f"  Raw Vector: {parsed['raw_vector']}")
    return "\n".join(lines)


# ==============================================================================
# C3 State Listener Class
# ==============================================================================

class C3StateListener:
    """Listens to LCM channels for C3 actual and final target state messages."""

    def __init__(
        self,
        lcm_url=DEFAULT_LCM_URL,
        actual_channel=DEFAULT_ACTUAL_CHANNEL,
        final_target_channel=DEFAULT_FINAL_TARGET_CHANNEL,
        target_channel=DEFAULT_SUBGOAL_TARGET_CHANNEL,
    ):
        self.lcm_url = lcm_url
        self.actual_channel = actual_channel
        self.final_target_channel = final_target_channel
        self.target_channel = target_channel
        
        self.lc = lcm.LCM(lcm_url) if lcm_url else lcm.LCM()

        self.latest_actual_msg = None
        self.latest_final_target_msg = None
        self.latest_target_msg = None

        self._sub_actual = self.lc.subscribe(self.actual_channel, self._on_actual)
        self._sub_final = self.lc.subscribe(self.final_target_channel, self._on_final_target)
        if self.target_channel:
            self._sub_target = self.lc.subscribe(self.target_channel, self._on_target)

    def _on_actual(self, channel, data):
        self.latest_actual_msg = dairlib.lcmt_c3_state.decode(data)

    def _on_final_target(self, channel, data):
        self.latest_final_target_msg = dairlib.lcmt_c3_state.decode(data)

    def _on_target(self, channel, data):
        self.latest_target_msg = dairlib.lcmt_c3_state.decode(data)

    @property
    def latest_actual_state(self):
        """Returns the latest actual state as a numpy array, or None."""
        if self.latest_actual_msg is not None:
            return np.array(self.latest_actual_msg.state, dtype=float)
        return None

    @property
    def latest_final_target_state(self):
        """Returns the latest final target state as a numpy array, or None."""
        if self.latest_final_target_msg is not None:
            return np.array(self.latest_final_target_msg.state, dtype=float)
        return None

    @property
    def latest_target_state(self):
        """Returns the latest intermediate target state as a numpy array, or None."""
        if self.latest_target_msg is not None:
            return np.array(self.latest_target_msg.state, dtype=float)
        return None

    @property
    def latest_actual_pose(self):
        """Returns the latest actual pose vector (no velocities) as a numpy array, or None."""
        state = self.latest_actual_state
        if state is None:
            return None
        n = len(state)
        if (n - 6) % 13 == 0 and n >= 19:
            num_objects = (n - 6) // 13
            return state[: 3 + 7 * num_objects]
        return state

    @property
    def latest_final_target_pose(self):
        """Returns the latest final target pose vector (no velocities) as a numpy array, or None."""
        state = self.latest_final_target_state
        if state is None:
            return None
        n = len(state)
        if (n - 6) % 13 == 0 and n >= 19:
            num_objects = (n - 6) // 13
            return state[: 3 + 7 * num_objects]
        return state

    @property
    def latest_target_pose(self):
        """Returns the latest intermediate target pose vector (no velocities) as a numpy array, or None."""
        state = self.latest_target_state
        if state is None:
            return None
        n = len(state)
        if (n - 6) % 13 == 0 and n >= 19:
            num_objects = (n - 6) // 13
            return state[: 3 + 7 * num_objects]
        return state

    def poll(self, timeout_sec=0.0):
        """Processes incoming LCM messages up to timeout_sec."""
        timeout_ms = int(max(0, timeout_sec * 1000))
        return self.lc.handle_timeout(timeout_ms)

    def get_states(self, timeout=DEFAULT_TIMEOUT, require_both=True, poses_only=False):
        """Waits until state messages are received or until timeout expires.
        
        Returns:
            tuple: (actual_state, final_target_state) as numpy arrays (or None if not received).
        """
        start_time = time.time()
        while True:
            if require_both:
                if self.latest_actual_msg is not None and self.latest_final_target_msg is not None:
                    break
            else:
                if self.latest_actual_msg is not None or self.latest_final_target_msg is not None:
                    break

            if timeout is not None and (time.time() - start_time) >= timeout:
                break

            self.lc.handle_timeout(50)

        if poses_only:
            return self.latest_actual_pose, self.latest_final_target_pose
        actual_state = self.latest_actual_state
        final_target_state = self.latest_final_target_state
        return actual_state, final_target_state


def get_current_and_final_target_states(
    timeout=DEFAULT_TIMEOUT,
    lcm_url=DEFAULT_LCM_URL,
    actual_channel=DEFAULT_ACTUAL_CHANNEL,
    final_target_channel=DEFAULT_FINAL_TARGET_CHANNEL,
    poses_only=True,
):
    """Convenience function to fetch current and final target states once.
    
    Returns:
        tuple: (actual_pose, final_target_pose) as numpy arrays.
    """
    listener = C3StateListener(
        lcm_url=lcm_url,
        actual_channel=actual_channel,
        final_target_channel=final_target_channel,
    )
    return listener.get_states(timeout=timeout, poses_only=poses_only)


# ==============================================================================
# CLI Entrypoint
# ==============================================================================

def main():
    parser = argparse.ArgumentParser(
        description="Listen to LCM channels and return current and final target LCS state vectors."
    )
    parser.add_argument(
        "--lcm-url",
        type=str,
        default=DEFAULT_LCM_URL,
        help=f"LCM URL (default: {DEFAULT_LCM_URL})",
    )
    parser.add_argument(
        "--actual-channel",
        type=str,
        default=DEFAULT_ACTUAL_CHANNEL,
        help=f"LCM channel for current/actual state (default: {DEFAULT_ACTUAL_CHANNEL})",
    )
    parser.add_argument(
        "--final-target-channel",
        type=str,
        default=DEFAULT_FINAL_TARGET_CHANNEL,
        help=f"LCM channel for final target state (default: {DEFAULT_FINAL_TARGET_CHANNEL})",
    )
    parser.add_argument(
        "--target-channel",
        type=str,
        default=DEFAULT_SUBGOAL_TARGET_CHANNEL,
        help=f"LCM channel for intermediate target/subgoal state (default: {DEFAULT_SUBGOAL_TARGET_CHANNEL})",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=DEFAULT_TIMEOUT,
        help=f"Timeout in seconds to wait for messages (default: {DEFAULT_TIMEOUT}s)",
    )
    parser.add_argument(
        "--stream",
        action="store_true",
        help="Continuously stream updates as they arrive instead of exiting after one reading.",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="Output parsed state as JSON.",
    )
    parser.add_argument(
        "--raw",
        action="store_true",
        help="Print raw numpy arrays only.",
    )

    args = parser.parse_args()

    listener = C3StateListener(
        lcm_url=args.lcm_url,
        actual_channel=args.actual_channel,
        final_target_channel=args.final_target_channel,
        target_channel=args.target_channel,
    )

    if not args.stream:
        print(f"Listening on channels '{args.actual_channel}' and '{args.final_target_channel}' (timeout: {args.timeout}s)...")
        actual_state, final_target_state = listener.get_states(timeout=args.timeout)

        if actual_state is None and final_target_state is None:
            print(f"Error: Timed out after {args.timeout}s. No messages received on either channel.", file=sys.stderr)
            sys.exit(1)

        if actual_state is None:
            print(f"Warning: Timed out waiting for actual state on '{args.actual_channel}'.", file=sys.stderr)
        if final_target_state is None:
            print(f"Warning: Timed out waiting for final target state on '{args.final_target_channel}'.", file=sys.stderr)

        actual_parsed = parse_state_vector(actual_state, getattr(listener.latest_actual_msg, "state_names", None)) if actual_state is not None else None
        final_parsed = parse_state_vector(final_target_state, getattr(listener.latest_final_target_msg, "state_names", None)) if final_target_state is not None else None

        if args.json:
            result = {
                "actual_state": actual_parsed,
                "final_target_state": final_parsed,
            }
            print(json.dumps(result, indent=2))
            return

        if args.raw:
            print("ACTUAL_POSE:", actual_parsed["pose_vector"] if actual_parsed and "pose_vector" in actual_parsed else (actual_state.tolist() if actual_state is not None else None))
            print("FINAL_TARGET_POSE:", final_parsed["pose_vector"] if final_parsed and "pose_vector" in final_parsed else (final_target_state.tolist() if final_target_state is not None else None))
            return

        print("==================================================")
        if actual_parsed:
            print(format_state_summary("Current (Actual) LCS State", args.actual_channel, actual_parsed, listener.latest_actual_msg.utime))
        print("--------------------------------------------------")
        if final_parsed:
            print(format_state_summary("Final Target LCS State", args.final_target_channel, final_parsed, listener.latest_final_target_msg.utime))
        print("==================================================")

    else:
        print(f"Streaming states from '{args.actual_channel}' and '{args.final_target_channel}' (Press Ctrl+C to stop)...")
        try:
            last_actual_utime = -1
            last_final_utime = -1
            while True:
                listener.lc.handle_timeout(100)
                new_actual = listener.latest_actual_msg is not None and listener.latest_actual_msg.utime != last_actual_utime
                new_final = listener.latest_final_target_msg is not None and listener.latest_final_target_msg.utime != last_final_utime

                if new_actual or new_final:
                    if new_actual:
                        last_actual_utime = listener.latest_actual_msg.utime
                        actual_parsed = parse_state_vector(listener.latest_actual_state, listener.latest_actual_msg.state_names)
                        print(format_state_summary("Actual State", args.actual_channel, actual_parsed, last_actual_utime))
                    if new_final:
                        last_final_utime = listener.latest_final_target_msg.utime
                        final_parsed = parse_state_vector(listener.latest_final_target_state, listener.latest_final_target_msg.state_names)
                        print(format_state_summary("Final Target State", args.final_target_channel, final_parsed, last_final_utime))
                    print("-" * 50)
        except KeyboardInterrupt:
            print("\nStopped streaming.")


if __name__ == "__main__":
    main()
