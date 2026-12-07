"""LCM state encoding and sample/subgoal broadcasting."""

import copy
import os.path as op
import sys
import threading
import time

import lcm
import numpy as np

from .project import DAIRLIB_DIR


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
