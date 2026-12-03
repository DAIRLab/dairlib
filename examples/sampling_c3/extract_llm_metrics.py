#!/usr/bin/env python3
"""Extracts LLM + C3 / LLM + PD experiment metrics from an LCM log.

Works for the Franka sampling_c3 demos (e.g. block_ramp) and the TriFinger
LLM tasks (e.g. trifinger_LLM/jack), for both the C3 and the PD pipelines.
Logs are expected from examples/sampling_c3/start_logging.py (the
"start_experiment_logs" procman scripts), which stores the parameter folder
next to the log; otherwise pass --params-dir.

Usage:
  python3 examples/sampling_c3/extract_llm_metrics.py <log folder or file>
      [--params-dir DIR] [--demo block_ramp|jack] [--out DIR] [--run -1]
      [--tolerance NAME:POS_M:ROT_RAD ...] [--position-dims 2|3] [--no-truncate]

Outputs (default <log folder>/metrics/):
  metrics.json     queries, repositions, C3 modes / PD playbacks, tolerance
                   times, and summary statistics.
  timeseries.npz   object state, noisy (measured) object state, robot state,
                   end-effector positions, LLM samples, LLM and controller
                   subgoals, final goal, and controller mode.

Clocks: "sim" times are simulation seconds (robot/object state utime) from
the experiment start (the first robot state of the run). "wall" times are
lcm-logger receive times in seconds from the same instant. Messages stamped
with wall-clock time (LLM channels) are placed on the sim clock by
interpolating the robot state's (receive time, sim time) pairs.

Metric definitions:
  query        LLM_QUERY_TIMING start -> end (published by
               systems/llm/query_LLM.py): end-to-end time, the API time
               (including reprompts), and success. Logs without that channel
               fall back to "cleared sample -> next non-zero sample".
  reposition   First non-zero LLM_SAMPLE after a query's response is sent ->
               the controller enters C3 mode (PD: trajectory playback), which
               happens when every end effector has reached its sample.
               Outcomes: reached (reason 2), forced (radio, 5), timed_out (6),
               aborted, superseded (a new query started), or incomplete.
  mode         Each contiguous is_c3_mode interval on the sampling_c3 debug
               channel: a C3 mode (C3 pipeline) or a PD trajectory playback
               (PD pipeline).
  tolerance    First time the true object pose is within each (3D position,
               orientation) tolerance of the final goal, and the start of the
               final in-tolerance interval if it lasts to the end of the log.

The experiment ends at the query client's stop record (LLM_QUERY_TIMING
phase 3: the object reached the tight tolerance, or the reposition limit was
hit); the analysis window ends there unless --no-truncate.
"""
import argparse
import json
import os
import os.path as op
import sys

import numpy as np
import yaml

DAIRLIB_DIR = op.abspath(op.join(op.dirname(__file__), '..', '..'))
sys.path.append(op.join(DAIRLIB_DIR, 'bazel-bin', 'lcmtypes'))
import dairlib  # noqa: E402
from lcm import EventLog  # noqa: E402

QUERY_TIMING_CHANNEL = 'LLM_QUERY_TIMING'
# franka_sampling_c3_controller's pursued repositioning target (zeros in C3).
SAMPLING_REPOSITION_TARGET_CHANNEL = 'SAMPLING_C3_REPOSITION_TARGET'
QUERY_TIMING_STOP_PHASE = 3
STOP_REASONS = {1: 'tolerance', 2: 'reposition_limit', 3: 'fell_off_table', 4: 'timeout'}
NOISY_SUFFIX = '_NOISY'  # systems/primitives/object_pose_noise.h

# Trifinger jack is sampling_c3's Franka jack at 2/3 scale.
JACK_SCALE = 2.0 / 3.0
TOLERANCE_PRESETS = {
    'block_ramp': {'loose': (0.05, 0.4), 'tight': (0.02, 0.1)},
    'jack': {'loose': (0.05 * JACK_SCALE, 0.4), 'tight': (0.02 * JACK_SCALE, 0.1)},
}

MODE_SWITCH_REASONS = {
    0: 'none',
    1: 'to_c3_lower_cost',
    2: 'to_c3_reached_reposition_target',
    3: 'to_reposition_lower_cost_sample',
    4: 'to_reposition_unproductive_c3',
    5: 'to_c3_forced_by_radio',
    6: 'reposition_timed_out',
}


# ----------------------------------------------------------------------------
# Configuration
# ----------------------------------------------------------------------------

def find_log(path):
    if op.isfile(path):
        return op.abspath(path), op.dirname(op.abspath(path))
    folder = op.abspath(path)
    candidates = sorted(f for f in os.listdir(folder)
                        if (f.startswith('simlog-') or f.startswith('hwlog-'))
                        and op.isfile(op.join(folder, f)))
    if not candidates:
        raise FileNotFoundError(f'No simlog-*/hwlog-* file in {folder}')
    return op.join(folder, candidates[0]), folder


def load_config(log_folder, params_dir=None, demo=None):
    info = {}
    info_path = op.join(log_folder, 'experiment_info.yaml')
    if op.isfile(info_path):
        with open(info_path) as f:
            info = yaml.safe_load(f) or {}
    if params_dir is None:
        snapshot = op.join(log_folder, 'parameters')
        if op.isdir(snapshot):
            params_dir = snapshot
        elif info.get('params_dir'):
            params_dir = op.join(DAIRLIB_DIR, info['params_dir'])
        else:
            raise FileNotFoundError(
                'No parameters/ snapshot next to the log; pass --params-dir '
                '(e.g. examples/sampling_c3/block_ramp/parameters)')
    demo = demo or info.get('demo') or op.basename(op.dirname(op.abspath(params_dir)))
    demo_key = op.basename(demo.rstrip('/'))

    def load(name):
        path = op.join(params_dir, name)
        if not op.isfile(path):
            return {}
        with open(path) as f:
            return yaml.safe_load(f) or {}

    channels = load('lcm_channels_simulation.yaml')
    if info.get('log_type') == 'hw' and load('lcm_channels_hardware.yaml'):
        channels = load('lcm_channels_hardware.yaml')
    return {
        'params_dir': op.abspath(params_dir),
        'demo': demo,
        'demo_key': demo_key,
        'channels': channels,
        'goal': load('goal_params.yaml'),
        'controller': load('sampling_c3_controller_params.yaml'),
        'info': info,
    }


# ----------------------------------------------------------------------------
# Log reading
# ----------------------------------------------------------------------------

def read_log(log_path, channel_types):
    """Returns {channel: [(log_utime, message), ...]} for the given channels."""
    out = {ch: [] for ch in channel_types}
    for event in EventLog(log_path, 'r'):
        lcmt = channel_types.get(event.channel)
        if lcmt is None:
            continue
        try:
            out[event.channel].append((event.timestamp, lcmt.decode(event.data)))
        except (ValueError, KeyError):
            pass
    return out


def split_runs(robot):
    """Indices [start, end) of each simulator run (sim time resets)."""
    if not robot:
        return []
    utimes = np.array([m.utime for _, m in robot])
    resets = np.where(np.diff(utimes) < -5e5)[0] + 1
    bounds = [0, *resets.tolist(), len(robot)]
    return list(zip(bounds[:-1], bounds[1:]))


class Clock:
    """Maps lcm-logger receive time to sim time via robot state messages."""

    def __init__(self, robot):
        self.log = np.array([t for t, _ in robot], dtype=float)
        self.sim = np.array([m.utime for _, m in robot], dtype=float) * 1e-6
        self.log0 = self.log[0]
        self.sim0 = self.sim[0]

    def sim_of_log(self, log_utime):
        log_utime = np.asarray(log_utime, dtype=float)
        sim = np.interp(log_utime, self.log, self.sim)
        # Linear (real-time) extrapolation outside the robot-state window.
        sim = np.where(log_utime < self.log[0],
                       self.sim[0] + (log_utime - self.log[0]) * 1e-6, sim)
        sim = np.where(log_utime > self.log[-1],
                       self.sim[-1] + (log_utime - self.log[-1]) * 1e-6, sim)
        return sim - self.sim0

    def wall_of_log(self, log_utime):
        return (np.asarray(log_utime, dtype=float) - self.log0) * 1e-6


def window(events, lo, hi):
    return [(t, m) for t, m in events if lo <= t <= hi]


# ----------------------------------------------------------------------------
# Geometry helpers
# ----------------------------------------------------------------------------

def quat_angle(q1, q2):
    """Rotation angle (rad) between wxyz quaternion arrays, in [0, pi]."""
    q1 = q1 / np.linalg.norm(q1, axis=-1, keepdims=True)
    q2 = q2 / np.linalg.norm(q2, axis=-1, keepdims=True)
    dot = np.clip(np.abs(np.sum(q1 * q2, axis=-1)), 0.0, 1.0)
    return 2.0 * np.arccos(dot)


def lcs_layout(num_states, num_objects):
    """End-effector coordinate count n_ee of [n_ee, 7 O, n_ee, 6 O] states."""
    n_ee = (num_states - 13 * num_objects) // 2
    if n_ee <= 0 or 2 * n_ee + 13 * num_objects != num_states:
        raise ValueError(f'Unexpected LCS state size {num_states}')
    return n_ee


def object_poses(states, n_ee, num_objects):
    """(N, O, 4) quaternions and (N, O, 3) positions from LCS state rows."""
    q = np.stack([states[:, n_ee + 7 * i:n_ee + 7 * i + 4] for i in range(num_objects)], 1)
    p = np.stack([states[:, n_ee + 7 * i + 4:n_ee + 7 * i + 7] for i in range(num_objects)], 1)
    return q, p


def stats(values):
    values = [v for v in values if v is not None and np.isfinite(v)]
    if not values:
        return {'count': 0}
    a = np.asarray(values, dtype=float)
    return {'count': int(a.size), 'mean': float(a.mean()), 'median': float(np.median(a)),
            'min': float(a.min()), 'max': float(a.max()), 'total': float(a.sum())}


def fnum(x):
    return None if x is None or not np.isfinite(x) else float(x)


# ----------------------------------------------------------------------------
# Metrics
# ----------------------------------------------------------------------------

def extract_queries(timing, samples, clock):
    """One record per query from LLM_QUERY_TIMING (or inferred from samples)."""
    queries = []
    if timing:
        current = None
        for t, m in timing:
            values = dict(zip(m.state_names, m.state))
            phase = int(round(values.get('phase', -1)))
            if phase == 0:
                current = {'start_log': t, 'response_sent_log': None, 'end_log': None,
                           'success': False, 'api_query_s': None,
                           'prompt_build_s': None, 'event_total_s': None,
                           'cost_usd': None, 'prompt_tokens': None,
                           'completion_tokens': None, 'total_tokens': None}
                queries.append(current)
            elif current is None:
                continue
            elif phase == 2:
                current['response_sent_log'] = t
            elif phase == 1:
                current['end_log'] = t
                current['success'] = bool(values.get('success', 0) > 0.5)
                for key in ('api_query_s', 'prompt_build_s', 'event_total_s', 'cost_usd',
                            'prompt_tokens', 'completion_tokens', 'total_tokens'):
                    current[key] = fnum(values.get(key, np.nan))
                current = None
        source = QUERY_TIMING_CHANNEL
    else:
        # Fallback: the query client clears the sample (all zeros) when a query
        # starts and broadcasts the new non-zero sample when it ends.
        source = 'inferred from LLM_SAMPLE'
        prev_nonzero = None
        current = None
        for t, m in samples:
            nonzero = np.linalg.norm(m.state) > 1e-4
            if not nonzero and (prev_nonzero is None or prev_nonzero):
                current = {'start_log': t, 'response_sent_log': None, 'end_log': None,
                           'success': False, 'api_query_s': None,
                           'prompt_build_s': None, 'event_total_s': None}
                queries.append(current)
            elif nonzero and current is not None and current['end_log'] is None:
                current['response_sent_log'] = current['end_log'] = t
                current['success'] = True
                current['event_total_s'] = (t - current['start_log']) * 1e-6
            prev_nonzero = nonzero
    for i, q in enumerate(queries):
        q['index'] = i
        q['start_wall'] = float(clock.wall_of_log(q['start_log']))
        q['start_sim'] = float(clock.sim_of_log(q['start_log']))
        if q['end_log'] is not None:
            q['end_wall'] = float(clock.wall_of_log(q['end_log']))
            if q['event_total_s'] is None:
                q['event_total_s'] = (q['end_log'] - q['start_log']) * 1e-6
        q['completed'] = q['end_log'] is not None
    return queries, source


def first_nonzero_after(samples, t0):
    for t, m in samples:
        if t >= t0 and np.linalg.norm(m.state) > 1e-4:
            return t, np.asarray(m.state, dtype=float)
    return None, None


def first_after(events, t0):
    for t, m in events:
        if t >= t0:
            return t, m
    return None, None


def extract_repositions(queries, samples, subgoals, debug, clock, log_end):
    repositions = []
    starts = [q['start_log'] for q in queries]
    for q in queries:
        if not q['success'] or q['response_sent_log'] is None:
            continue
        t_sent, sample = first_nonzero_after(samples, q['response_sent_log'])
        if t_sent is None:
            t_sent = q['response_sent_log']
        _, subgoal = first_after(subgoals, q['response_sent_log'])
        next_query = min([s for s in starts if s > q['start_log']], default=None)
        outcome, t_end, reason = 'incomplete', None, None
        seen_valid = False
        for t, m in debug:
            if t < t_sent:
                continue
            if next_query is not None and t >= next_query:
                outcome, t_end = 'superseded', next_query
                break
            if m.is_c3_mode:
                reason = int(m.mode_switch_reason)
                outcome = {2: 'reached', 5: 'forced'}.get(reason, 'reached')
                t_end = t
                break
            if m.llm_sample_is_valid:
                seen_valid = True
            elif seen_valid:
                reason = int(m.mode_switch_reason)
                outcome = 'timed_out' if reason == 6 else 'aborted'
                t_end = t
                break
        rec = {
            'query_index': q['index'],
            'start_wall': float(clock.wall_of_log(t_sent)),
            'start_sim': float(clock.sim_of_log(t_sent)),
            'outcome': outcome,
            'mode_switch_reason': reason,
            'sample': None if sample is None else sample.reshape(-1, 3).tolist(),
            'subgoal_state': None if subgoal is None else list(map(float, subgoal.state)),
        }
        if t_end is None:
            t_end = log_end
        rec['end_wall'] = float(clock.wall_of_log(t_end))
        rec['end_sim'] = float(clock.sim_of_log(t_end))
        rec['duration_wall_s'] = rec['end_wall'] - rec['start_wall']
        rec['duration_sim_s'] = rec['end_sim'] - rec['start_sim']
        repositions.append(rec)
    return repositions


def extract_mode_repositions(debug, samples, clock, log_end):
    """Repositions of a controller without an LLM (sampling C3): each interval
    out of C3 mode, from leaving C3 (or the start) to entering it."""
    spans = []
    start = None
    prev = None
    for t, m in debug:
        if not m.is_c3_mode and (prev is None or prev):
            start = t
        elif m.is_c3_mode and prev is False and start is not None:
            spans.append((start, t, 'reached', int(m.mode_switch_reason)))
            start = None
        prev = m.is_c3_mode
    if start is not None:
        spans.append((start, log_end, 'incomplete', None))
    recs = []
    for i, (t0, t1, outcome, reason) in enumerate(spans):
        _, sample = first_nonzero_after(samples, t0)
        rec = {'query_index': None, 'index': i,
               'start_wall': float(clock.wall_of_log(t0)), 'start_sim': float(clock.sim_of_log(t0)),
               'end_wall': float(clock.wall_of_log(t1)), 'end_sim': float(clock.sim_of_log(t1)),
               'outcome': outcome, 'mode_switch_reason': reason,
               'sample': None if sample is None else sample.reshape(-1, 3).tolist(),
               'subgoal_state': None}
        rec['duration_wall_s'] = rec['end_wall'] - rec['start_wall']
        rec['duration_sim_s'] = rec['end_sim'] - rec['start_sim']
        recs.append(rec)
    return recs


def extract_modes(debug, clock, log_end, label):
    modes = []
    current = None
    for t, m in debug:
        if m.is_c3_mode and current is None:
            current = {'start_log': t, 'entry_reason': int(m.mode_switch_reason)}
        elif not m.is_c3_mode and current is not None:
            current['end_log'] = t
            current['exit_reason'] = int(m.mode_switch_reason)
            modes.append(current)
            current = None
    if current is not None:
        current['end_log'] = log_end
        current['exit_reason'] = None
        modes.append(current)
    out = []
    for i, c in enumerate(modes):
        start_sim = float(clock.sim_of_log(c['start_log']))
        end_sim = float(clock.sim_of_log(c['end_log']))
        start_wall = float(clock.wall_of_log(c['start_log']))
        end_wall = float(clock.wall_of_log(c['end_log']))
        reason = c['exit_reason']
        out.append({
            'index': i, 'kind': label,
            'start_sim': start_sim, 'end_sim': end_sim,
            'start_wall': start_wall, 'end_wall': end_wall,
            'duration_sim_s': end_sim - start_sim,
            'duration_wall_s': end_wall - start_wall,
            'exit_reason': reason,
            'exit_reason_name': ('log_end' if reason is None else
                                 MODE_SWITCH_REASONS.get(reason, str(reason))),
        })
    return out


def tolerance_times(t_sim, t_wall, pos_err, rot_err, pos_tol, rot_tol):
    ok = (pos_err <= pos_tol) & (rot_err <= rot_tol)
    res = {'position_tolerance_m': pos_tol, 'orientation_tolerance_rad': rot_tol,
           'reached': bool(ok.any()), 'in_tolerance_at_end': bool(ok[-1]) if ok.size else False,
           'first_reached_sim_s': None, 'first_reached_wall_s': None,
           'settled_sim_s': None, 'settled_wall_s': None}
    if ok.any():
        i = int(np.argmax(ok))
        res['first_reached_sim_s'] = float(t_sim[i])
        res['first_reached_wall_s'] = float(t_wall[i])
    if ok.size and ok[-1]:
        bad = np.where(~ok)[0]
        j = 0 if bad.size == 0 else int(bad[-1]) + 1
        res['settled_sim_s'] = float(t_sim[j])
        res['settled_wall_s'] = float(t_wall[j])
    return res


# ----------------------------------------------------------------------------
# Main
# ----------------------------------------------------------------------------

def object_arrays(events, clock):
    if not events:
        return None
    pos = np.array([m.position for _, m in events], dtype=float)
    vel = np.array([m.velocity for _, m in events], dtype=float)
    t_sim = np.array([m.utime for _, m in events], dtype=float) * 1e-6 - clock.sim0
    t_wall = clock.wall_of_log([t for t, _ in events])
    return {'t': t_sim, 'wall_t': t_wall, 'q_wxyz': pos[:, :4], 'p': pos[:, 4:7],
            'velocity': vel, 'velocity_names': np.array(events[0][1].velocity_names)}


def c3_state_arrays(events, clock, stamped_sim):
    if not events:
        return None
    states = np.array([m.state for _, m in events], dtype=float)
    if stamped_sim:
        t_sim = np.array([m.utime for _, m in events], dtype=float) * 1e-6 - clock.sim0
    else:
        t_sim = clock.sim_of_log([t for t, _ in events])
    return {'t': t_sim, 'wall_t': clock.wall_of_log([t for t, _ in events]),
            'state': states}


def _extract(args, pipeline, write, verbose):

    log_path, log_folder = find_log(args.log)
    cfg = load_config(log_folder, args.params_dir, args.demo)
    ch = cfg['channels']
    robot_ch = ch.get('franka_state_channel')
    object_chs = ch.get('object_state_channels', [])
    num_objects = len(object_chs)
    names = {
        'robot': robot_ch,
        'actual': ch.get('c3_actual_state_channel', 'C3_ACTUAL'),
        'target': ch.get('c3_target_state_channel', 'C3_TARGET'),
        'final': ch.get('c3_final_target_state_channel', 'C3_FINAL_TARGET'),
        'sample': ch.get('LLM_sample', 'LLM_SAMPLE'),
        'subgoal': ch.get('LLM_subgoal', 'LLM_SUBGOAL'),
        'debug': ch.get('sampling_c3_debug_channel', 'SAMPLING_C3_DEBUG'),
        'trajectory': ch.get('LLM_ee_trajectory', 'LLM_ee_trajectory'),
        'timing': QUERY_TIMING_CHANNEL,
        'repos_target': SAMPLING_REPOSITION_TARGET_CHANNEL,
    }
    types = {
        names['robot']: dairlib.lcmt_robot_output,
        names['actual']: dairlib.lcmt_c3_state,
        names['target']: dairlib.lcmt_c3_state,
        names['final']: dairlib.lcmt_c3_state,
        names['sample']: dairlib.lcmt_c3_state,
        names['subgoal']: dairlib.lcmt_c3_state,
        names['debug']: dairlib.lcmt_sampling_c3_debug,
        names['trajectory']: dairlib.lcmt_saved_traj,
        names['timing']: dairlib.lcmt_c3_state,
        names['repos_target']: dairlib.lcmt_c3_state,
    }
    for oc in object_chs:
        types[oc] = dairlib.lcmt_object_state
        types[oc + NOISY_SUFFIX] = dairlib.lcmt_object_state
    if verbose:
        print(f'Reading {log_path} ...')
    ev = read_log(log_path, types)

    robot_all = ev[names['robot']]
    runs = split_runs(robot_all)
    if not runs:
        raise RuntimeError(f'No robot state messages on {names["robot"]}')
    if len(runs) > 1:
        print(f'[warning] {len(runs)} simulator runs in this log; using run {args.run}')
    lo, hi = runs[args.run]
    robot = robot_all[lo:hi]
    log_lo, log_hi = robot[0][0], robot[-1][0]
    # Experiment stop record from the query client.
    stop = None
    for t, m in window(ev[names['timing']], log_lo, log_hi):
        values = dict(zip(m.state_names, m.state))
        if int(round(values.get('phase', -1))) == QUERY_TIMING_STOP_PHASE:
            stop = {'log': t,
                    'reason': STOP_REASONS.get(int(round(values.get('stop_reason', 0))), 'unknown'),
                    'completed_repositions': fnum(values.get('completed_repositions', np.nan))}
            break
    # API cost/tokens: every query end record of the run, including a query
    # still in flight at the stop record (it is billed all the same).
    llm_usage = {'cost_usd': None, 'prompt_tokens': None, 'completion_tokens': None,
                 'total_tokens': None, 'queries_with_cost': 0}
    for t, m in window(ev[names['timing']], log_lo, log_hi):
        values = dict(zip(m.state_names, m.state))
        if int(round(values.get('phase', -1))) != 1 or 'cost_usd' not in values:
            continue
        llm_usage['queries_with_cost'] += 1
        for key in ('cost_usd', 'prompt_tokens', 'completion_tokens', 'total_tokens'):
            v = fnum(values.get(key, np.nan))
            if v is not None:
                llm_usage[key] = (llm_usage[key] or 0.0) + v
    # The final goal is fixed per run; keep the run's goal messages in case the
    # stop came before the first one.
    run_finals = window(ev[names['final']], log_lo, log_hi)
    if stop is not None and not args.no_truncate:
        log_hi = min(log_hi, stop['log'])
        robot = window(robot, log_lo, log_hi)
    clock = Clock(robot)
    for key in ev:
        ev[key] = window(ev[key], log_lo, log_hi)
    log_end = log_hi

    debug = ev[names['debug']]
    samples = ev[names['sample']] or ev[names['repos_target']]
    subgoals = ev[names['subgoal']]
    finals = ev[names['final']] or run_finals[:1]
    pipeline = (pipeline or cfg['info'].get('pipeline')
                or ('pd' if ev[names['trajectory']] else
                    'c3' if ev[names['timing']] or ev[names['sample']] else 'sampling_c3'))
    is_pd = pipeline == 'pd'
    noise_enabled = bool(cfg['controller'].get('enable_object_pose_noise', False))

    # ---------------- time series ----------------
    series = {}
    rq = np.array([m.position for _, m in robot], dtype=float)
    rv = np.array([m.velocity for _, m in robot], dtype=float)
    series['robot_t'] = np.array([m.utime for _, m in robot], dtype=float) * 1e-6 - clock.sim0
    series['robot_wall_t'] = clock.wall_of_log([t for t, _ in robot])
    series['robot_position'] = rq
    series['robot_velocity'] = rv
    series['robot_position_names'] = np.array(robot[0][1].position_names)
    series['robot_velocity_names'] = np.array(robot[0][1].velocity_names)
    if robot[0][1].num_efforts:
        series['robot_effort'] = np.array([m.effort for _, m in robot], dtype=float)
        series['robot_effort_names'] = np.array(robot[0][1].effort_names)

    noisy_from_true = []
    for i, oc in enumerate(object_chs):
        true = object_arrays(ev[oc], clock)
        noisy = object_arrays(ev[oc + NOISY_SUFFIX], clock)
        if true is None:
            raise RuntimeError(f'No object state messages on {oc}')
        if noisy is None:
            # Noise disabled: the controller consumes the true state.
            noisy = true
            noisy_from_true.append(oc)
        for prefix, arr in (('object', true), ('noisy_object', noisy)):
            for k, v in arr.items():
                series[f'{prefix}{i}_{k}'] = v

    actual = c3_state_arrays(ev[names['actual']], clock, stamped_sim=True)
    if actual is not None:
        n_ee = lcs_layout(actual['state'].shape[1], num_objects)
        series['ee_t'] = actual['t']
        series['ee_wall_t'] = actual['wall_t']
        series['ee_position'] = actual['state'][:, :n_ee].reshape(len(actual['t']), -1, 3)
    final = c3_state_arrays(finals, clock, stamped_sim=True)
    if final is None:
        raise RuntimeError(f'No final goal messages on {names["final"]}')
    n_ee = lcs_layout(final['state'].shape[1], num_objects)
    fq, fp = object_poses(final['state'], n_ee, num_objects)
    series.update({'final_goal_t': final['t'], 'final_goal_wall_t': final['wall_t'],
                   'final_goal_q_wxyz': fq, 'final_goal_p': fp})
    target = c3_state_arrays(ev[names['target']], clock, stamped_sim=True)
    if target is not None:
        tq, tp = object_poses(target['state'], n_ee, num_objects)
        series.update({'controller_subgoal_t': target['t'],
                       'controller_subgoal_wall_t': target['wall_t'],
                       'controller_subgoal_q_wxyz': tq, 'controller_subgoal_p': tp})
    llm_sub = c3_state_arrays(subgoals, clock, stamped_sim=False)
    if llm_sub is not None:
        sq, sp = object_poses(llm_sub['state'], n_ee, num_objects)
        series.update({'llm_subgoal_t': llm_sub['t'], 'llm_subgoal_wall_t': llm_sub['wall_t'],
                       'llm_subgoal_q_wxyz': sq, 'llm_subgoal_p': sp})
    sam = c3_state_arrays(samples, clock, stamped_sim=False)
    if sam is not None:
        series.update({'sample_t': sam['t'], 'sample_wall_t': sam['wall_t'],
                       'sample': sam['state'].reshape(len(sam['t']), -1, 3),
                       'sample_valid': np.linalg.norm(sam['state'], axis=1) > 1e-4})
    if debug:
        series['mode_t'] = clock.sim_of_log([t for t, _ in debug])
        series['mode_wall_t'] = clock.wall_of_log([t for t, _ in debug])
        series['is_c3_mode'] = np.array([m.is_c3_mode for _, m in debug], dtype=bool)
        series['mode_switch_reason'] = np.array([m.mode_switch_reason for _, m in debug])
        series['llm_sample_is_valid'] = np.array([m.llm_sample_is_valid for _, m in debug], dtype=bool)

    # ---------------- events ----------------
    if pipeline == 'sampling_c3':
        queries, query_source = [], 'none (no LLM)'
    else:
        queries, query_source = extract_queries(ev[names['timing']], samples, clock)
    if pipeline == 'sampling_c3':
        repositions = extract_mode_repositions(debug, samples, clock, log_end)
    else:
        repositions = extract_repositions(queries, samples, subgoals, debug, clock, log_end)
    modes = extract_modes(debug, clock, log_end, 'pd_playback' if is_pd else 'c3')
    for q in queries:
        for key in ('start_log', 'end_log', 'response_sent_log'):
            q.pop(key, None)

    # ---------------- tolerances ----------------
    preset = TOLERANCE_PRESETS.get(cfg['demo_key'], {})
    tolerances = dict(preset)
    if args.tolerance:
        tolerances = {}
        for spec in args.tolerance:
            name, pos, rot = spec.split(':')
            tolerances[name] = (float(pos), float(rot))
    if not tolerances:
        print(f'[warning] No tolerance preset for "{cfg["demo_key"]}"; pass --tolerance')
    dims = args.position_dims
    tol_results = {}
    obj_t = series['object0_t']
    obj_wall = series['object0_wall_t']
    # The goal in effect at each object sample (by receive time).
    obj_log = np.array([t for t, _ in ev[object_chs[0]]], dtype=float)
    fin_log = np.array([t for t, _ in finals], dtype=float)
    idx = np.clip(np.searchsorted(fin_log, obj_log, side='right') - 1, 0, len(fin_log) - 1)
    pos_err = np.zeros(len(obj_t))
    rot_err = np.zeros(len(obj_t))
    for i in range(num_objects):
        p = series[f'object{i}_p']
        q = series[f'object{i}_q_wxyz']
        n = min(len(p), len(idx))
        pos_err[:n] = np.maximum(pos_err[:n], np.linalg.norm(
            p[:n, :dims] - fp[idx[:n], i, :dims], axis=1))
        rot_err[:n] = np.maximum(rot_err[:n], quat_angle(q[:n], fq[idx[:n], i]))
    series['goal_position_error'] = pos_err
    series['goal_orientation_error'] = rot_err
    for name, (pt, rt) in tolerances.items():
        tol_results[name] = tolerance_times(obj_t, obj_wall, pos_err, rot_err, pt, rt)

    final_goal = {'position': fp[-1].tolist(), 'quaternion_wxyz': fq[-1].tolist(),
                  'changed_during_run': bool(np.ptp(final['state'], axis=0).max() > 1e-5)}
    metrics = {
        'log': log_path,
        'demo': cfg['demo'],
        'pipeline': pipeline,
        'params_dir': cfg['params_dir'],
        'experiment_duration_sim_s': float(series['robot_t'][-1]),
        'experiment_duration_wall_s': float(series['robot_wall_t'][-1]),
        'object_pose_noise_enabled': noise_enabled,
        'noisy_object_state_from_true_state': noisy_from_true,
        'final_goal': final_goal,
        'position_error_dims': dims,
        'query_source': query_source,
        'llm_usage': llm_usage,
        'experiment_stop': None if stop is None else {
            'reason': stop['reason'],
            'completed_repositions': stop['completed_repositions'],
            'sim_s': float(clock.sim_of_log(stop['log'])),
            'wall_s': float(clock.wall_of_log(stop['log'])),
            'analysis_truncated': not args.no_truncate},
        'queries': queries,
        'repositions': repositions,
        'modes': modes,
        'tolerances': tol_results,
        'final_errors': {'position_m': float(pos_err[-1]), 'orientation_rad': float(rot_err[-1])},
        'min_errors': {'position_m': float(pos_err.min()), 'orientation_rad': float(rot_err.min())},
        'summary': {
            'query_total_s': stats([q['event_total_s'] for q in queries if q['completed']]),
            'query_api_s': stats([q['api_query_s'] for q in queries]),
            'queries_succeeded': sum(q['success'] for q in queries),
            'queries_failed': sum(q['completed'] and not q['success'] for q in queries),
            'reposition_reached_sim_s': stats([r['duration_sim_s'] for r in repositions
                                               if r['outcome'] in ('reached', 'forced')]),
            'completed_repositions': sum(r['outcome'] in ('reached', 'forced') for r in repositions),
            'reposition_outcomes': {o: sum(r['outcome'] == o for r in repositions)
                                    for o in sorted({r['outcome'] for r in repositions})},
            ('pd_playback_sim_s' if is_pd else 'c3_mode_sim_s'):
                stats([m['duration_sim_s'] for m in modes]),
        },
    }

    if write:
        out = args.out or op.join(log_folder, 'metrics')
        os.makedirs(out, exist_ok=True)
        with open(op.join(out, 'metrics.json'), 'w') as f:
            json.dump(metrics, f, indent=2)
        np.savez_compressed(op.join(out, 'timeseries.npz'), **series)
    if verbose:
        print_summary(metrics)
        if write:
            print(f'\nWrote {op.join(out, "metrics.json")} and {op.join(out, "timeseries.npz")}')
    return metrics, series


def extract(log, params_dir=None, demo=None, tolerance_specs=(), position_dims=3,
            run=-1, truncate=True, out=None, pipeline=None, write=True, verbose=True):
    """Extracts metrics from a log folder or file. Returns (metrics, series);
    with write, also writes metrics.json and timeseries.npz to out (default
    <log folder>/metrics). tolerance_specs: NAME:POS_M:ROT_RAD strings that
    replace the demo preset. pipeline: 'c3', 'pd' or 'sampling_c3' (default:
    experiment_info.yaml's pipeline, else inferred from the logged channels)."""
    args = argparse.Namespace(log=log, params_dir=params_dir, demo=demo,
                              tolerance=list(tolerance_specs),
                              position_dims=position_dims, no_truncate=not truncate,
                              run=run, out=out)
    return _extract(args, pipeline, write, verbose)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('log', help='Log folder (from start_logging.py) or log file')
    ap.add_argument('--params-dir', default=None,
                    help='Parameter folder if the log has no parameters/ snapshot')
    ap.add_argument('--demo', default=None,
                    help='Tolerance preset: block_ramp or jack (default: from the log)')
    ap.add_argument('--tolerance', action='append', default=[],
                    help='NAME:POS_M:ROT_RAD; replaces the preset (repeatable)')
    ap.add_argument('--position-dims', type=int, choices=(2, 3), default=3,
                    help='Position error in XY (2) or XYZ (3, default; matches the '
                         'query client\'s stop check)')
    ap.add_argument('--no-truncate', action='store_true',
                    help='Analyze past the experiment stop record to the end of the log')
    ap.add_argument('--run', type=int, default=-1,
                    help='Simulator run within the log if the sim restarted (default: last)')
    ap.add_argument('--out', default=None, help='Output folder (default: <log folder>/metrics)')
    ap.add_argument('--pipeline', choices=('c3', 'pd', 'sampling_c3'), default=None,
                    help='Override the pipeline label (default: from the log)')
    a = ap.parse_args()
    extract(a.log, a.params_dir, a.demo, a.tolerance, a.position_dims, a.run,
            not a.no_truncate, a.out, a.pipeline)


def print_summary(m):
    def fmt(v, unit='s'):
        return '-' if v is None else f'{v:.2f} {unit}'
    print(f"\n{m['demo']} ({m['pipeline'].upper()} pipeline): "
          f"{m['experiment_duration_sim_s']:.1f} s sim, {m['experiment_duration_wall_s']:.1f} s wall")
    g = m['final_goal']
    print(f"Final goal: p={np.round(g['position'], 4).tolist()} "
          f"q_wxyz={np.round(g['quaternion_wxyz'], 4).tolist()}")
    if m['experiment_stop']:
        st = m['experiment_stop']
        print(f"Experiment stopped ({st['reason']}) at {st['sim_s']:.2f} s sim after "
              f"{st['completed_repositions']:.0f} completed repositions"
              + ('' if st['analysis_truncated'] else ' (analysis continues past it)'))
    else:
        print('No experiment stop record (stopped manually or older log).')
    if m['noisy_object_state_from_true_state']:
        print('Object pose noise disabled: noisy object state = true object state.')
    u = m.get('llm_usage') or {}
    if u.get('cost_usd') is not None:
        print(f"LLM API cost: ${u['cost_usd']:.4f} ({u['total_tokens']:.0f} tokens; "
              f"{u['prompt_tokens']:.0f} prompt, {u['completion_tokens']:.0f} completion) "
              f"over {u['queries_with_cost']} queries")
    print(f"\nQueries ({m['query_source']}):")
    for q in m['queries']:
        cost = '' if q.get('cost_usd') is None else f"  ${q['cost_usd']:.4f}"
        print(f"  #{q['index']:<3d} start {q['start_sim']:7.2f} s  total {fmt(q['event_total_s'])}"
              f"  api {fmt(q['api_query_s'])}{cost}  "
              f"{'ok' if q['success'] else 'FAILED' if q['completed'] else 'unfinished'}")
    print('\nRepositions (response sent -> all end effectors at their samples):')
    for r in m['repositions']:
        print(f"  query #{r['query_index']:<3d} start {r['start_sim']:7.2f} s  "
              f"{fmt(r['duration_sim_s'])} sim  {r['outcome']}")
    kind = 'PD playbacks' if m['pipeline'] == 'pd' else 'C3 modes'
    print(f'\n{kind}:')
    for c in m['modes']:
        print(f"  #{c['index']:<3d} start {c['start_sim']:7.2f} s  {fmt(c['duration_sim_s'])} sim"
              f"  exit: {c['exit_reason_name']}")
    print(f"\nTolerances ({'XY' if m['position_error_dims'] == 2 else 'XYZ'} position; "
          'times from experiment start):')
    for name, t in m['tolerances'].items():
        print(f"  {name:6s} {t['position_tolerance_m'] * 100:.2f} cm / {t['orientation_tolerance_rad']:.2f} rad:"
              f" first {fmt(t['first_reached_sim_s'])} sim ({fmt(t['first_reached_wall_s'])} wall),"
              f" settled {fmt(t['settled_sim_s'])}")
    e = m['final_errors']
    print(f"Final error: {e['position_m'] * 100:.2f} cm, {e['orientation_rad']:.3f} rad")
    s = m['summary']
    print('\nSummary:')
    for key, val in s.items():
        if isinstance(val, dict) and 'count' in val:
            if val['count']:
                print(f"  {key:26s} n={val['count']:<3d} mean {val['mean']:.2f}  median {val['median']:.2f}"
                      f"  min {val['min']:.2f}  max {val['max']:.2f}  total {val['total']:.2f}")
            else:
                print(f'  {key:26s} n=0')
        else:
            print(f'  {key:26s} {val}')


if __name__ == '__main__':
    main()
