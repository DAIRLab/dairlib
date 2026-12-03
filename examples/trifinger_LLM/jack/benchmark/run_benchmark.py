#!/usr/bin/env python3
"""Runs the trifinger jack benchmark: every controller x noise condition, N trials.

Replicates examples/sampling_c3/block_ramp/benchmark/run_benchmark.py for
examples/trifinger_LLM/jack.

Controllers (--controllers):
  llm_pd_spline  LLM + PD (spline): trifinger_LLM_pd_controller --spline,
                 OSC --force_tracking=false, query_LLM_pd.py --task=jack --spline
  llm_c3         LLM + C3: trifinger_LLM_c3_controller, query_LLM.py --task=jack
  sampling_c3    Sampling C3 baseline: trifinger_LLM_c3_controller --sampling
                 (no LLM)
Noise levels (--noise), isotropic std on the controller's jack pose. The jack
is sampling_c3's Franka jack at 2/3 scale, so position std is block_ramp's
scaled by 2/3 (as the tolerances are):
  none (no noise), low (1.33 mm / 2 deg), high (3.33 mm / 4 deg)

The final goal is kRandom (a random stable jack orientation, yaw and XY). Every
condition's trial k uses --goal_seed=<--goal-seed-offset + k>, so the same
trial number faces the same goal for every controller and noise level.

Which trials are done is read from the log root on every run: a trial is
complete when its log folder has extracted metrics. The data CSVs are
regenerated from those folders (deleted logs drop their trials; log folders
without metrics, i.e. aborted trials, are deleted and rerun). --plan previews
this; --sync-only applies it without running trials.

A trial ends when the true jack pose first reaches the tight tolerance
(1.33 cm / 0.1 rad, 3D position), after 15 completed repositions (the 15th
C3 mode / PD playback ends; failed or timed-out LLM queries do not count; LLM
controllers only: sampling_c3 has no reposition limit), or at the trial
timeout. Each trial is logged to
  <log root>/<controller>/<noise>/<YYYY>/<MM_DD_YY>/<NNNNNN>/
(start_logging.py's convention; default log root /mnt/LLM_C3_logs/trifinger_jack)
and its metrics (examples/sampling_c3/extract_llm_metrics.py, jack preset) go to
  examples/trifinger_LLM/jack/data/<controller>/<noise>/trial_XX.csv
plus one row per trial in .../summary.csv. Completed trials are skipped when
the script is rerun, so an interrupted benchmark resumes where it stopped.

Trials run in sets of --set-size (default 5) per condition, i.e. 45 trials
per set. Each run of the script finishes the current set; if every set so far
is complete (all trial_XX.csv files exist), it starts the next set (trials
06-10, then 11-15, ...).

All processes use their own LCM URL (default port 7691), so manual procman
experiments on the default URL (and the block_ramp benchmark on 7690) can run
in parallel. The benchmark visualizer prints its Meshcat URL at startup.

Examples:
  # One set (45 trials), or the rest of the current set, with the default LLM:
  python3 examples/trifinger_LLM/jack/benchmark/run_benchmark.py
  # Pick the LLM:
  ... run_benchmark.py --llm-args "--provider anthropic --model claude-opus-5-5"
  # Pipeline test without any API calls (dummy LLM), short trials:
  ... run_benchmark.py --dummy-llm --set-size 1 --max-repositions 2 \\
      --log-root /tmp/jack_bench_logs --data-root /tmp/jack_bench_data
"""
import argparse
import atexit
import csv
import fcntl
import glob
import json
import math
import os
import os.path as op
import re
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time

import lcm
import numpy as np
import yaml

HERE = op.dirname(op.abspath(__file__))
REPO = op.abspath(op.join(HERE, '..', '..', '..', '..'))
SAMPLING_C3 = op.join(REPO, 'examples', 'sampling_c3')
BIN = op.join(REPO, 'bazel-bin', 'examples', 'trifinger_LLM')
# Generic rate-limited LCM channel logger, shared with the block_ramp benchmark.
CHANNEL_LOGGER = op.join(SAMPLING_C3, 'block_ramp', 'benchmark', 'channel_logger.py')
sys.path.append(op.join(REPO, 'bazel-bin', 'lcmtypes'))
sys.path.append(SAMPLING_C3)
import dairlib  # noqa: E402
import extract_llm_metrics as metrics_lib  # noqa: E402
from start_logging import prepare_log_folder  # noqa: E402

PYTHON = sys.executable or 'python3'
DEMO = 'trifinger_LLM/jack'
PARAMS = 'examples/trifinger_LLM/jack/parameters'
LLM_PARAMS = f'{PARAMS}/sampling_c3_controller_params.yaml'
TASK = '--task=jack'

CONTROLLERS = {
    'llm_pd_spline': {
        'pipeline': 'pd', 'params': LLM_PARAMS,
        'controller': ['trifinger_LLM_pd_controller', '--spline'],
        'osc_args': ['--force_tracking=false'],
        'query': ['examples/trifinger_LLM/query_LLM_pd.py', TASK, '--spline'],
        'timeout': 5400,
    },
    'llm_c3': {
        'pipeline': 'c3', 'params': LLM_PARAMS,
        'controller': ['trifinger_LLM_c3_controller'],
        'osc_args': [],
        'query': ['examples/trifinger_LLM/query_LLM.py', TASK],
        'timeout': 5400,
    },
    'sampling_c3': {
        'pipeline': 'sampling_c3', 'params': LLM_PARAMS,
        'controller': ['trifinger_LLM_c3_controller', '--sampling'],
        'osc_args': [],
        'query': None,
        'timeout': 480,  # 8 min
        # Runs until the tight tolerance (or the timeout): no reposition limit.
        'reposition_limit': False,
    },
}
JACK_SCALE = 2.0 / 3.0  # the jack is sampling_c3's jack at 2/3 scale
# block_ramp's noise levels with position std scaled like the jack.
NOISE = {'none': None, 'low': (0.002 * JACK_SCALE, 2.0), 'high': (0.005 * JACK_SCALE, 4.0)}

# Tight tolerance (3D position m, rad): extract_llm_metrics.py's jack preset.
TIGHT = (0.02 * JACK_SCALE, 0.1)
QUERY_TIMING_FIELDS = ('query_index', 'phase', 'success', 'api_query_s',
                       'prompt_build_s', 'event_total_s', 'stop_reason',
                       'completed_repositions', 'cost_usd', 'prompt_tokens',
                       'completion_tokens', 'total_tokens')
STOP_CODES = {'tolerance': 1, 'reposition_limit': 2, 'fell_off_table': 3, 'timeout': 4}

# Channels the metrics need, with rate limits (Hz; 0 = every message).
LOG_CHANNELS = [
    'TRIFINGER_STATE_SIMULATION:50',
    'OBJECT_STATE_SIMULATION',
    'OBJECT_STATE_SIMULATION_NOISY:50',
    'C3_ACTUAL:50',
    'C3_TARGET:10',
    'C3_FINAL_TARGET:1',
    'SAMPLING_C3_DEBUG:50:modes',
    'SAMPLING_C3_REPOSITION_TARGET:50',
    'LLM_SAMPLE',
    'LLM_SUBGOAL',
    'LLM_ee_trajectory:1:changes',
    'LLM_QUERY_TIMING',
]

# ----------------------------------------------------------------------------
# Process management (after examples/iC3/plate/optuna_franka_plate.py)
# ----------------------------------------------------------------------------
_ALL_PROCS = []
_TOTAL_COST = [0.0]   # LLM API cost of the trials run by this invocation
# The trial in progress: its log folder and metrics CSV are deleted if the
# benchmark is interrupted before the trial is recorded.
_CURRENT_TRIAL = {'log_folder': None, 'csv': None}


class Proc:
    def __init__(self, name, cmd, logdir, env=None):
        self.name = name
        self.out = open(op.join(logdir, f'{name}.log'), 'w')
        env = dict(env or os.environ, PYTHONUNBUFFERED='1')
        self.p = subprocess.Popen(cmd, cwd=REPO, env=env, stdout=self.out,
                                  stderr=subprocess.STDOUT, start_new_session=True)
        _ALL_PROCS.append(self)

    def alive(self):
        return self.p.poll() is None

    def kill(self, timeout=5.0):
        if self.p.poll() is None:
            try:
                os.killpg(os.getpgid(self.p.pid), signal.SIGINT)
                t0 = time.time()
                while self.p.poll() is None and time.time() - t0 < timeout:
                    time.sleep(0.05)
                if self.p.poll() is None:
                    os.killpg(os.getpgid(self.p.pid), signal.SIGKILL)
                    self.p.wait(timeout=5)
            except (ProcessLookupError, OSError, subprocess.TimeoutExpired):
                pass
        self.out.close()
        if self in _ALL_PROCS:
            _ALL_PROCS.remove(self)


def _reap_all():
    for p in list(_ALL_PROCS):
        try:
            if p.p.poll() is None:
                os.killpg(os.getpgid(p.p.pid), signal.SIGKILL)
        except (ProcessLookupError, OSError):
            pass
    _ALL_PROCS.clear()


def _discard_current_trial():
    folder, trial_csv = _CURRENT_TRIAL['log_folder'], _CURRENT_TRIAL['csv']
    _CURRENT_TRIAL.update(log_folder=None, csv=None)
    if folder and op.isdir(folder):
        shutil.rmtree(folder, ignore_errors=True)
        print(f'[benchmark] Deleted the interrupted trial\'s logs: {folder}', flush=True)
    if trial_csv and op.isfile(trial_csv):
        os.remove(trial_csv)
        print(f'[benchmark] Deleted the interrupted trial\'s metrics: {trial_csv}', flush=True)


def _signal_handler(signum, frame):
    print(f'\n[signal {signum}] stopping all benchmark processes...', flush=True)
    _reap_all()
    time.sleep(0.5)       # let the killed logger release the log file
    _discard_current_trial()
    os._exit(1)


# ----------------------------------------------------------------------------
# Trial monitor
# ----------------------------------------------------------------------------
class Monitor:
    """Watches a trial over LCM and decides when it ends."""

    def __init__(self, lcm_url, max_repositions, tight=TIGHT):
        self.lc = lcm.LCM(lcm_url)
        self.max_repositions = max_repositions
        self.tight = tight
        self.lock = threading.Lock()
        self.prev_c3 = None
        self.completed = 0
        self.goal = None
        self.stop_reason = None
        self.stop_published = False
        self.last_debug = None
        self.queries_started = 0
        self.queries_ended = 0
        self.cost_usd = 0.0
        self.min_errors = (math.inf, math.inf)
        self._running = True
        self.lc.subscribe('SAMPLING_C3_DEBUG', self._debug)
        self.lc.subscribe('OBJECT_STATE_SIMULATION', self._object)
        self.lc.subscribe('C3_FINAL_TARGET', self._final)
        self.lc.subscribe('LLM_QUERY_TIMING', self._timing)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        while self._running:
            self.lc.handle_timeout(50)

    def close(self):
        self._running = False
        self.thread.join(timeout=1.0)
        del self.lc

    def _set_stop(self, reason):
        if self.stop_reason is None:
            self.stop_reason = reason

    def _debug(self, channel, data):
        m = dairlib.lcmt_sampling_c3_debug.decode(data)
        with self.lock:
            self.last_debug = time.time()
            if m.is_c3_mode and self.prev_c3 is False:
                self.completed += 1
            if (not m.is_c3_mode and self.prev_c3 and self.max_repositions
                    and self.completed >= self.max_repositions):
                self._set_stop('reposition_limit')
            self.prev_c3 = m.is_c3_mode

    def _final(self, channel, data):
        m = dairlib.lcmt_c3_state.decode(data)
        x = np.asarray(m.state, dtype=float)
        n_ee = (len(x) - 13) // 2
        with self.lock:
            self.goal = (x[n_ee:n_ee + 4], x[n_ee + 4:n_ee + 7])

    def _object(self, channel, data):
        m = dairlib.lcmt_object_state.decode(data)
        with self.lock:
            if len(m.position) != 7:
                return
            q = np.asarray(m.position[:4])
            p = np.asarray(m.position[4:7])
            if self.goal is None:
                return
            pos = float(np.linalg.norm(p - self.goal[1]))
            dot = abs(float(np.dot(q / np.linalg.norm(q),
                                   self.goal[0] / np.linalg.norm(self.goal[0]))))
            rot = 2.0 * math.acos(min(1.0, dot))
            self.min_errors = (min(self.min_errors[0], pos), min(self.min_errors[1], rot))
            if pos <= self.tight[0] and rot <= self.tight[1]:
                self._set_stop('tolerance')

    def _timing(self, channel, data):
        m = dairlib.lcmt_c3_state.decode(data)
        v = dict(zip(m.state_names, m.state))
        phase = int(round(v.get('phase', -1)))
        with self.lock:
            if phase == 0:
                self.queries_started += 1
            elif phase == 1:
                self.queries_ended += 1
                c = v.get('cost_usd', 0.0)
                self.cost_usd += c if math.isfinite(c) else 0.0
            elif phase == 3:
                self.stop_published = True
                code = int(round(v.get('stop_reason', 0)))
                self._set_stop({1: 'tolerance', 2: 'reposition_limit', 3: 'fell_off_table',
                                4: 'timeout'}.get(code, 'query_stop'))

    def publish_stop(self):
        """Publishes the experiment stop record (LLM_QUERY_TIMING phase 3),
        unless the query client already did."""
        with self.lock:
            if self.stop_published or self.stop_reason is None:
                return
            values = {'phase': 3, 'stop_reason': STOP_CODES.get(self.stop_reason, 0),
                      'completed_repositions': self.completed}
            self.stop_published = True
        msg = dairlib.lcmt_c3_state()
        msg.utime = int(time.time() * 1e6)
        msg.state_names = list(QUERY_TIMING_FIELDS)
        msg.state = [float(values.get(n, float('nan'))) for n in QUERY_TIMING_FIELDS]
        msg.num_states = len(msg.state)
        self.lc.publish('LLM_QUERY_TIMING', msg.encode())


# ----------------------------------------------------------------------------
# Metrics output
# ----------------------------------------------------------------------------
EVENT_FIELDS = ['trial', 'controller', 'noise', 'event', 'index', 'query_index',
                'start_sim_s', 'end_sim_s', 'duration_sim_s', 'start_wall_s',
                'end_wall_s', 'duration_wall_s', 'api_query_s', 'prompt_build_s',
                'success', 'cost_usd', 'prompt_tokens', 'completion_tokens', 'total_tokens', 'outcome', 'reason', 'sample_x', 'sample_y', 'sample_z',
                'position_tolerance_m', 'orientation_tolerance_rad', 'reached',
                'settled_sim_s', 'in_tolerance_at_end', 'name', 'value']
SUMMARY_FIELDS = ['trial', 'controller', 'noise', 'status', 'log_folder',
                  'duration_sim_s', 'duration_wall_s', 'queries', 'queries_failed',
                  'query_mean_s', 'query_api_mean_s', 'repositions_completed',
                  'reposition_mean_sim_s', 'modes', 'mode_mean_sim_s',
                  'loose_reached', 'loose_time_sim_s', 'loose_time_wall_s',
                  'tight_reached', 'tight_time_sim_s', 'tight_time_wall_s',
                  'final_position_error_m', 'final_orientation_error_rad',
                  'min_position_error_m', 'min_orientation_error_rad',
                  'llm_cost_usd', 'llm_prompt_tokens', 'llm_completion_tokens',
                  'llm_total_tokens']


def _usage(m):
    # Metrics extracted before LLM cost tracking have no llm_usage.
    return m.get('llm_usage') or {}


def _completed_repositions(m):
    value = m['summary'].get('completed_repositions')
    if value is None:  # older metrics
        value = sum(r['outcome'] in ('reached', 'forced') for r in m['repositions'])
    return value


def trial_rows(m, base):
    rows = []
    for q in m['queries']:
        rows.append(dict(base, event='query', index=q['index'], start_sim_s=q['start_sim'],
                         start_wall_s=q['start_wall'], end_wall_s=q.get('end_wall'),
                         duration_wall_s=q['event_total_s'], api_query_s=q['api_query_s'],
                         prompt_build_s=q['prompt_build_s'], success=q['success'],
                         cost_usd=q.get('cost_usd'), prompt_tokens=q.get('prompt_tokens'),
                         completion_tokens=q.get('completion_tokens'),
                         total_tokens=q.get('total_tokens'),
                         outcome='ok' if q['success'] else
                         ('failed' if q['completed'] else 'unfinished')))
    for i, r in enumerate(m['repositions']):
        s = (r['sample'] or [[None] * 3])[0]
        rows.append(dict(base, event='reposition', index=r.get('index', i),
                         query_index=r['query_index'], start_sim_s=r['start_sim'],
                         end_sim_s=r['end_sim'], duration_sim_s=r['duration_sim_s'],
                         start_wall_s=r['start_wall'], end_wall_s=r['end_wall'],
                         duration_wall_s=r['duration_wall_s'], outcome=r['outcome'],
                         reason=r['mode_switch_reason'], sample_x=s[0], sample_y=s[1],
                         sample_z=s[2]))
    for c in m['modes']:
        rows.append(dict(base, event='pd_playback' if c['kind'] == 'pd_playback' else 'c3_mode',
                         index=c['index'], start_sim_s=c['start_sim'], end_sim_s=c['end_sim'],
                         duration_sim_s=c['duration_sim_s'], start_wall_s=c['start_wall'],
                         end_wall_s=c['end_wall'], duration_wall_s=c['duration_wall_s'],
                         outcome=c['exit_reason_name'], reason=c['exit_reason']))
    for name, t in m['tolerances'].items():
        rows.append(dict(base, event=f'tolerance_{name}',
                         position_tolerance_m=t['position_tolerance_m'],
                         orientation_tolerance_rad=t['orientation_tolerance_rad'],
                         reached=t['reached'], start_sim_s=t['first_reached_sim_s'],
                         start_wall_s=t['first_reached_wall_s'],
                         settled_sim_s=t['settled_sim_s'],
                         in_tolerance_at_end=t['in_tolerance_at_end']))
    stop = m.get('experiment_stop')
    if stop:
        rows.append(dict(base, event='stop', outcome=stop['reason'], start_sim_s=stop['sim_s'],
                         start_wall_s=stop['wall_s'], name='completed_repositions',
                         value=stop['completed_repositions']))
    scalars = {
        'experiment_duration_sim_s': m['experiment_duration_sim_s'],
        'experiment_duration_wall_s': m['experiment_duration_wall_s'],
        'final_position_error_m': m['final_errors']['position_m'],
        'final_orientation_error_rad': m['final_errors']['orientation_rad'],
        'min_position_error_m': m['min_errors']['position_m'],
        'min_orientation_error_rad': m['min_errors']['orientation_rad'],
        'completed_repositions': _completed_repositions(m),
        'queries_succeeded': m['summary'].get('queries_succeeded'),
        'queries_failed': m['summary'].get('queries_failed'),
        'llm_cost_usd': _usage(m).get('cost_usd'),
        'llm_prompt_tokens': _usage(m).get('prompt_tokens'),
        'llm_completion_tokens': _usage(m).get('completion_tokens'),
        'llm_total_tokens': _usage(m).get('total_tokens'),
    }
    for k, v in scalars.items():
        rows.append(dict(base, event='summary', name=k, value=v))
    return rows


def summary_row(m, base, status, log_folder):
    s = m['summary']
    mode_key = 'pd_playback_sim_s' if m['pipeline'] == 'pd' else 'c3_mode_sim_s'
    tol = m['tolerances']
    def mean(st):
        return st.get('mean') if st.get('count') else None
    return dict(
        base, status=status, log_folder=log_folder,
        duration_sim_s=m['experiment_duration_sim_s'],
        duration_wall_s=m['experiment_duration_wall_s'],
        queries=len(m['queries']), queries_failed=s.get('queries_failed'),
        query_mean_s=mean(s['query_total_s']), query_api_mean_s=mean(s['query_api_s']),
        repositions_completed=_completed_repositions(m),
        reposition_mean_sim_s=mean(s['reposition_reached_sim_s']),
        modes=s[mode_key]['count'], mode_mean_sim_s=mean(s[mode_key]),
        loose_reached=tol['loose']['reached'], loose_time_sim_s=tol['loose']['first_reached_sim_s'],
        loose_time_wall_s=tol['loose']['first_reached_wall_s'],
        tight_reached=tol['tight']['reached'], tight_time_sim_s=tol['tight']['first_reached_sim_s'],
        tight_time_wall_s=tol['tight']['first_reached_wall_s'],
        final_position_error_m=m['final_errors']['position_m'],
        final_orientation_error_rad=m['final_errors']['orientation_rad'],
        min_position_error_m=m['min_errors']['position_m'],
        min_orientation_error_rad=m['min_errors']['orientation_rad'],
        llm_cost_usd=_usage(m).get('cost_usd'),
        llm_prompt_tokens=_usage(m).get('prompt_tokens'),
        llm_completion_tokens=_usage(m).get('completion_tokens'),
        llm_total_tokens=_usage(m).get('total_tokens'))


def write_csv(path, fields, rows, append=False):
    if append and op.isfile(path):
        # Files written before columns were added (e.g. the LLM cost) get the
        # current header; their rows keep blanks in the new columns.
        with open(path, newline='') as f:
            old = list(csv.DictReader(f))
            f.seek(0)
            header = next(csv.reader(f), [])
        if header != fields:
            write_csv(path, fields, old)
    new = not (append and op.isfile(path))
    with open(path, 'a' if append else 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction='ignore')
        if new:
            w.writeheader()
        for r in rows:
            w.writerow({k: ('' if r.get(k) is None else r.get(k)) for k in fields})


# ----------------------------------------------------------------------------
# Benchmark
# ----------------------------------------------------------------------------
def condition_params(args, controller, noise):
    """Writes the condition's controller params (the base file with the noise
    settings) to the data folder and returns its absolute path."""
    with open(op.join(REPO, CONTROLLERS[controller]['params'])) as f:
        params = yaml.safe_load(f)
    level = NOISE[noise]
    params['enable_object_pose_noise'] = level is not None
    params.pop('object_pose_noise_position_std', None)
    params.pop('object_pose_noise_orientation_std_deg', None)
    if level is not None:
        params['object_pose_noise_position_std'] = level[0]
        params['object_pose_noise_orientation_std_deg'] = level[1]
    out = op.join(args.data_root, controller, noise, 'controller_params.yaml')
    os.makedirs(op.dirname(out), exist_ok=True)
    with open(out, 'w') as f:
        f.write(f'# Generated by run_benchmark.py from {CONTROLLERS[controller]["params"]} '
                f'(noise: {noise}).\n')
        yaml.safe_dump(params, f, sort_keys=False, default_flow_style=None)
    return out


TRIAL_RESULT_FILE = 'trial_result.yaml'


def scan_condition_logs(args, controller, noise):
    """The condition's log folders under the log root: {trial: folder} for
    completed trials (experiment_info.yaml with a trial number and extracted
    metrics/metrics.json; the newest folder if a trial number repeats), plus
    the incomplete folders (no metrics) and the duplicates."""
    complete, incomplete, duplicates = {}, [], []
    pattern = op.join(args.log_root, controller, noise, '*', '*', '[0-9]*')
    for folder in sorted(d for d in glob.glob(pattern) if op.isdir(d)):
        info_path = op.join(folder, 'experiment_info.yaml')
        info = {}
        if op.isfile(info_path):
            with open(info_path) as f:
                info = yaml.safe_load(f) or {}
        if info.get('trial') is None:
            incomplete.append(folder)
            continue
        if not op.isfile(op.join(folder, 'metrics', 'metrics.json')):
            incomplete.append(folder)
            continue
        trial = int(info['trial'])
        if trial in complete:
            duplicates.append(complete[trial])
        complete[trial] = folder
    return complete, incomplete, duplicates


def _previous_statuses(out_dir):
    """Trial statuses recorded in the condition's existing CSVs, by log folder
    (for trials recorded before trial_result.yaml existed), and each existing
    CSV's log folder by trial number."""
    statuses, folders = {}, {}
    for path in glob.glob(op.join(out_dir, 'trial_*.csv')):
        with open(path, newline='') as f:
            rows = {r.get('name'): r.get('value') for r in csv.DictReader(f)
                    if r.get('event') == 'summary'}
        match = re.fullmatch(r'trial_(\d+)\.csv', op.basename(path))
        if match and rows.get('log_folder'):
            folders[int(match.group(1))] = op.realpath(rows['log_folder'])
        if rows.get('log_folder') and rows.get('status'):
            statuses[op.realpath(rows['log_folder'])] = rows['status'].split(';')[0]
    return statuses, folders


def sync_condition(args, controller, noise, write=True):
    """Makes the condition's data folder match the log root: trial_XX.csv and
    summary.csv are regenerated from each completed trial's metrics.json;
    trials whose logs are gone are dropped; with write, incomplete log folders
    (aborted trials, no metrics) are deleted. Returns (completed trial numbers,
    a list of change descriptions)."""
    out_dir = op.join(args.data_root, controller, noise)
    complete, incomplete, duplicates = scan_condition_logs(args, controller, noise)
    previous, csv_folders = _previous_statuses(out_dir)
    existing = {int(m.group(1)) for m in (re.fullmatch(r'trial_(\d+)\.csv', f)
                for f in (os.listdir(out_dir) if op.isdir(out_dir) else [])) if m}
    changes = [f'drop trial_{t:02d}.csv (logs gone)' for t in sorted(existing - set(complete))]
    changes += [f'rebuild trial_{t:02d}.csv from {complete[t]} (its CSV pointed to '
                f'{csv_folders.get(t)}, which is gone)'
                for t in sorted(existing & set(complete))
                if csv_folders.get(t) and csv_folders[t] != op.realpath(complete[t])]
    changes += [f'add trial_{t:02d}.csv from {complete[t]}'
                for t in sorted(set(complete) - existing)]
    changes += [f'delete incomplete log folder {d}' for d in incomplete]
    changes += [f'ignore duplicate log folder {d} (a newer one has its trial number)'
                for d in duplicates]
    if not write:
        return set(complete), changes
    # Build every CSV first; replace the old ones only if that succeeds.
    trial_csvs, summaries = {}, []
    for trial in sorted(complete):
        folder = complete[trial]
        with open(op.join(folder, 'metrics', 'metrics.json')) as f:
            m = json.load(f)
        status = None
        if op.isfile(op.join(folder, TRIAL_RESULT_FILE)):
            with open(op.join(folder, TRIAL_RESULT_FILE)) as f:
                status = (yaml.safe_load(f) or {}).get('status')
        status = (status or previous.get(op.realpath(folder))
                  or (m.get('experiment_stop') or {}).get('reason') or 'unknown')
        base = {'trial': trial, 'controller': controller, 'noise': noise}
        rows = [dict(base, event='summary', name='status', value=status),
                dict(base, event='summary', name='log_folder', value=folder)]
        trial_csvs[trial] = rows + trial_rows(m, base)
        summaries.append(summary_row(m, base, status, folder))
    for folder in incomplete:
        shutil.rmtree(folder, ignore_errors=True)
    os.makedirs(out_dir, exist_ok=True)
    for path in glob.glob(op.join(out_dir, 'trial_*.csv')):
        os.remove(path)
    for trial, rows in trial_csvs.items():
        write_csv(op.join(out_dir, f'trial_{trial:02d}.csv'), EVENT_FIELDS, rows)
    write_csv(op.join(out_dir, 'summary.csv'), SUMMARY_FIELDS, summaries)
    return set(complete), changes


def plan_set(done, set_size):
    """Returns (set number, trial numbers to run in it). A set is trials
    (k-1)*set_size+1 .. k*set_size of every condition. If every condition has
    completed every trial up to the latest set started, the next set begins;
    otherwise the current set is finished (including any earlier gaps)."""
    latest = max((max(d) for d in done.values() if d), default=0)
    k = max(1, math.ceil(latest / set_size))
    if all(set(range(1, k * set_size + 1)) <= d for d in done.values()):
        k += 1 if latest else 0
    return k, list(range(1, k * set_size + 1))


def query_command(args, controller, log_folder):
    spec = CONTROLLERS[controller]
    script = spec['query']
    cmd = [PYTHON, *script, f'--lcm-url={args.lcm_url}',
           f'--token-log-file={op.join(log_folder, "llm_tokens.csv")}',
           f'--reasoning-trace-file={op.join(log_folder, "reasoning_trace.txt")}',
           f'--max-repositions={args.max_repositions}',
           f'--stop-position-tolerance={args.stop_tolerance[0]}',
           f'--stop-orientation-tolerance={args.stop_tolerance[1]}',
           # Output token limits (thinking included): the first prompt in a
           # context, then every later one. Client defaults are not relied on.
           f'--first-max-tokens={args.first_max_tokens}',
           f'--max-tokens={args.max_tokens}']
    if spec['pipeline'] == 'pd':
        cmd.append(f'--trajectory-json-file={op.join(log_folder, "trajectory.json")}')
    if args.dummy_llm:
        cmd += ['--provider', 'ollama', '--ollama-url',
                f'http://127.0.0.1:{args.dummy_port}', '--model', 'dummy']
    else:
        cmd += shlex.split(args.llm_args)
    return cmd


def run_trial(args, controller, noise, trial, params_path):
    spec = CONTROLLERS[controller]
    log_root = op.join(args.log_root, controller, noise)
    os.makedirs(log_root, exist_ok=True)
    # Controllers without a reposition limit run until the tight tolerance
    # or the timeout (0: no limit).
    max_repositions = args.max_repositions if spec.get('reposition_limit', True) else 0
    log_folder, logname, log_num = prepare_log_folder(
        'sim', DEMO, log_root, controller_params_path=params_path,
        extra_info={'pipeline': spec['pipeline'], 'benchmark_controller': controller,
                    'noise': noise, 'trial': trial,
                    'goal_seed': args.goal_seed_offset + trial,
                    'max_repositions': max_repositions,
                    'stop_tolerance': list(args.stop_tolerance),
                    'llm': 'dummy' if args.dummy_llm else (args.llm_args or 'query default')})
    _CURRENT_TRIAL.update(log_folder=log_folder,
                          csv=op.join(args.data_root, controller, noise, f'trial_{trial:02d}.csv'))
    procdir = op.join(log_folder, 'procs')
    os.makedirs(procdir)
    tag = f'[{controller}/{noise} trial {trial:02d}]'
    print(f'{tag} logging to {log_folder}', flush=True)

    procs = []

    def launch(name, cmd):
        p = Proc(name, cmd, procdir)
        procs.append(p)
        return p

    url = f'--lcm_url={args.lcm_url}'
    monitor = None
    status = 'crash'
    try:
        launch('logger', [PYTHON, CHANNEL_LOGGER, '--lcm-url', args.lcm_url,
                          '--out', logname] + [a for c in LOG_CHANNELS for a in ('--channel', c)])
        time.sleep(1.0)
        monitor = Monitor(args.lcm_url, max_repositions, tuple(args.stop_tolerance))
        launch('trifinger_sim', [op.join(BIN, 'trifinger_sim'), TASK, url])
        launch('trifinger_osc', [op.join(BIN, 'trifinger_osc_controller'), TASK, url,
                                 *spec['osc_args']])
        time.sleep(0.05)
        # Same goal for trial k in every condition.
        launch('controller', [op.join(BIN, spec['controller'][0]), *spec['controller'][1:],
                              TASK, url, f'--controller_parameters={params_path}',
                              f'--goal_seed={args.goal_seed_offset + trial}'])
        if spec['query']:
            launch('query', query_command(args, controller, log_folder))

        timeout = args.trial_timeout or spec['timeout']
        t0 = time.time()
        last_print = t0
        while True:
            dead = [(p.name, p.p.returncode) for p in procs if not p.alive()]
            if dead:
                print(f'{tag} process exited: {dead}', flush=True)
                status = 'crash'
                break
            if monitor.stop_reason:
                status = monitor.stop_reason
                break
            now = time.time()
            if now - t0 > timeout:
                status = 'timeout'
                break
            if now - t0 > args.stall_timeout and (
                    monitor.last_debug is None or now - monitor.last_debug > args.stall_timeout):
                print(f'{tag} no controller debug messages for {args.stall_timeout:.0f} s', flush=True)
                status = 'crash'
                break
            if now - last_print > 60:
                last_print = now
                print(f'{tag} {now - t0:6.0f} s: {monitor.completed} repositions, '
                      f'{monitor.queries_started} queries, LLM cost ${monitor.cost_usd:.3f} '
                      f'(benchmark total ${_TOTAL_COST[0] + monitor.cost_usd:.2f}), min error '
                      f'{monitor.min_errors[0] * 100:.1f} cm / {monitor.min_errors[1]:.2f} rad',
                      flush=True)
            time.sleep(0.1)

        if status == 'timeout':
            monitor._set_stop('timeout')
        if status != 'crash':
            if spec['query'] and status in ('tolerance', 'reposition_limit'):
                time.sleep(1.0)      # the query client publishes its own record
            # Also tells the query client to stop querying.
            monitor.publish_stop()
        if spec['query'] and status != 'crash':
            # A query in flight at the stop is billed: let it finish so its
            # cost reaches the log (the query client discards its response).
            t_drain = time.time()
            while (monitor.queries_started > monitor.queries_ended
                   and time.time() - t_drain < args.query_drain_timeout
                   and all(p.alive() for p in procs)):
                time.sleep(0.2)
            if monitor.queries_started > monitor.queries_ended:
                print(f'{tag} a query was still running after '
                      f'{args.query_drain_timeout:.0f} s; its cost is not logged', flush=True)
        time.sleep(1.0)              # let the logger record the end
    finally:
        for p in reversed(procs):
            if p.name != 'logger':
                p.kill()
        for p in procs:
            if p.name == 'logger':
                p.kill(timeout=10.0)
        if monitor is not None:
            _TOTAL_COST[0] += monitor.cost_usd
            monitor.close()
        if op.isdir(procdir):
            truncate_proc_logs(procdir)
        time.sleep(1.0)              # drain multicast before the next trial
    print(f'{tag} ended: {status}' + (f'; LLM cost ${monitor.cost_usd:.3f}, benchmark total '
          f'${_TOTAL_COST[0]:.2f}' if spec['query'] and monitor is not None else ''), flush=True)
    return status, log_folder


def record_trial(args, controller, noise, trial, status, log_folder):
    """Extracts the trial's metrics into its log folder, records its status
    there (trial_result.yaml), and regenerates the condition's CSVs."""
    try:
        m, _ = metrics_lib.extract(log_folder, pipeline=CONTROLLERS[controller]['pipeline'],
                                   verbose=False)
    except Exception as e:  # noqa: BLE001
        # No metrics: the folder counts as incomplete and the trial is rerun.
        print(f'[{controller}/{noise} trial {trial:02d}] metric extraction failed '
              f'({e}); the trial will be rerun', flush=True)
        return
    with open(op.join(log_folder, TRIAL_RESULT_FILE), 'w') as f:
        yaml.safe_dump({'trial': trial, 'status': status,
                        'recorded': time.strftime('%Y-%m-%d %H:%M:%S')}, f)
    sync_condition(args, controller, noise)
    tight = m['tolerances']['tight']
    cost = _usage(m).get('cost_usd')
    print(f'[{controller}/{noise} trial {trial:02d}] '
          f'{"" if cost is None else "LLM cost $%.4f, " % cost}{m["summary"]["completed_repositions"]} '
          f'repositions, {len(m["queries"])} queries, tight tolerance '
          f'{"reached at %.1f s" % tight["first_reached_sim_s"] if tight["reached"] else "not reached"}; '
          f'final error {m["final_errors"]["position_m"] * 100:.1f} cm', flush=True)


PROC_LOG_KEEP_BYTES = 2_000_000


def truncate_proc_logs(procdir, keep=PROC_LOG_KEEP_BYTES):
    """Keeps the last `keep` bytes of each process log (crash messages are at
    the end). The OSC prints every trajectory it receives, hundreds of MB per
    PD trial."""
    for name in os.listdir(procdir):
        path = op.join(procdir, name)
        size = op.getsize(path)
        if size <= keep:
            continue
        with open(path, 'rb') as f:
            f.seek(size - keep)
            tail = f.read()
        with open(path, 'wb') as f:
            f.write(f'[run_benchmark: kept the last {keep / 1e6:.0f} MB of '
                    f'{size / 1e6:.0f} MB]\n'.encode())
            f.write(tail)


def check_disk(path, min_free_gb):
    free = shutil.disk_usage(path).free / 1e9
    if free < min_free_gb:
        raise SystemExit(f'Only {free:.1f} GB free under {path} (< {min_free_gb} GB); stopping.')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--controllers', nargs='+', default=list(CONTROLLERS), choices=list(CONTROLLERS))
    ap.add_argument('--noise', nargs='+', default=list(NOISE), choices=list(NOISE))
    ap.add_argument('--set-size', '--trials', dest='set_size', type=int, default=5,
                    help='Trials per condition in each set (default 5: 45 trials per set). '
                         'Each run of this script finishes the current set, or starts the '
                         'next one if every set so far is complete.')
    ap.add_argument('--max-repositions', type=int, default=15)
    ap.add_argument('--goal-seed-offset', type=int, default=0,
                    help='Trial k of every condition uses --goal_seed=<offset + k>')
    ap.add_argument('--stop-tolerance', type=float, nargs=2, default=list(TIGHT),
                    metavar=('POS_M', 'ROT_RAD'),
                    help='End a trial once the jack is within this 3D position / orientation '
                         'error of the goal (default: the jack tight tolerance 0.0133 0.1)')
    ap.add_argument('--trial-timeout', type=float, default=0,
                    help='Wall-clock limit per trial in s (0: 5400 for LLM, 480 for sampling C3)')
    ap.add_argument('--stall-timeout', type=float, default=60,
                    help='Treat the trial as crashed after this long without controller output')
    ap.add_argument('--query-drain-timeout', type=float, default=900,
                    help='After a stop, wait up to this long for an in-flight LLM query '
                         'to finish so its cost is logged')
    ap.add_argument('--max-retries', type=int, default=2,
                    help='Reruns of a crashed trial before recording it as crashed')
    ap.add_argument('--order', choices=('round-robin', 'sequential'), default='round-robin',
                    help='round-robin: trial k of every condition before trial k+1')
    ap.add_argument('--log-root', default='/mnt/LLM_C3_logs/trifinger_jack')
    ap.add_argument('--data-root', default=op.join(REPO, 'examples', 'trifinger_LLM', 'jack', 'data'))
    ap.add_argument('--lcm-url', default='udpm://239.255.76.67:7691?ttl=0')
    ap.add_argument('--no-visualizer', action='store_true')
    ap.add_argument('--first-max-tokens', type=int, default=20000,
                    help='Maximum output tokens, thinking included, for the first prompt in '
                         'a context (default 20000; passed to both query clients)')
    ap.add_argument('--max-tokens', type=int, default=10000,
                    help='Maximum output tokens, thinking included, for every later prompt '
                         'in the context (default 10000; passed to both query clients)')
    ap.add_argument('--llm-args', default='',
                    help='Extra query-script arguments, e.g. "--provider anthropic --model ..."')
    ap.add_argument('--dummy-llm', action='store_true',
                    help='Use dummy_llm.py (local, no API calls) instead of a real LLM')
    ap.add_argument('--dummy-port', type=int, default=11501)
    ap.add_argument('--dummy-delay', type=float, default=1.0)
    ap.add_argument('--min-free-gb', type=float, default=3.0)
    ap.add_argument('--sync-only', action='store_true',
                    help='Regenerate the data CSVs from the log root, then exit')
    ap.add_argument('--plan', action='store_true',
                    help='Print the set and the trials this run would execute, then exit')
    args = ap.parse_args()
    args.log_root = op.abspath(args.log_root)
    args.data_root = op.abspath(args.data_root)

    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)
    atexit.register(_reap_all)

    for path in (args.log_root, args.data_root):
        try:
            os.makedirs(path, exist_ok=True)
            probe = op.join(path, '.write_test')
            open(probe, 'w').close()
            os.remove(probe)
        except OSError as e:
            raise SystemExit(f'Cannot write to {path}: {e}\n'
                             f'(e.g. sudo chown -R $USER:$USER {path})')
    missing = [b for b in ('trifinger_sim', 'trifinger_osc_controller', 'trifinger_visualizer',
                           *{CONTROLLERS[c]['controller'][0] for c in args.controllers})
               if not op.isfile(op.join(BIN, b))]
    if missing:
        raise SystemExit(f'Missing binaries (bazel build //examples/trifinger_LLM:all): {missing}')

    service_dir = op.join(args.log_root, 'benchmark_services')
    os.makedirs(service_dir, exist_ok=True)
    services = {}

    def ensure_services():
        if not args.no_visualizer and ('vis' not in services or not services['vis'].alive()):
            services['vis'] = Proc('visualizer', [
                op.join(BIN, 'trifinger_visualizer'), TASK, f'--lcm_url={args.lcm_url}'],
                service_dir)
            # Meshcat takes the next free port; report the URL it prints.
            vis_log = op.join(service_dir, 'visualizer.log')
            url_found = None
            for _ in range(50):
                time.sleep(0.1)
                with open(vis_log, errors='replace') as f:
                    found = re.search(r'http://\S+:\d+', f.read())
                if found:
                    url_found = found.group(0)
                    break
            print(f'[benchmark] Visualizer: {url_found or "see " + vis_log}', flush=True)
        if args.dummy_llm and ('dummy' not in services or not services['dummy'].alive()):
            services['dummy'] = Proc('dummy_llm', [
                PYTHON, op.join(HERE, 'dummy_llm.py'), '--lcm-url', args.lcm_url,
                '--port', str(args.dummy_port), '--delay', str(args.dummy_delay)], service_dir)
            time.sleep(0.5)

    conditions = [(c, n) for c in args.controllers for n in args.noise]
    if not args.plan:
        # One benchmark at a time: the sync deletes incomplete log folders.
        lock = open(op.join(args.log_root, '.run_benchmark.lock'), 'w')
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('[benchmark] Another run_benchmark.py is using '
                             f'{args.log_root}; stop it first.')
    params = {cn: condition_params(args, *cn) for cn in conditions}
    # The log root decides what is done: completed trials are the log folders
    # with metrics; the data CSVs are regenerated to match (--plan: preview).
    done = {}
    for c, n in conditions:
        done[(c, n)], changes = sync_condition(args, c, n, write=not args.plan)
        for change in changes:
            print(f'[benchmark] {c}/{n}: {"would " if args.plan else ""}{change}', flush=True)
    if args.sync_only:
        print('[benchmark] Data CSVs synced with ' + args.log_root, flush=True)
        return
    set_number, trials = plan_set(done, args.set_size)
    if args.order == 'round-robin':
        schedule = [(t, c, n) for t in trials for c, n in conditions]
    else:
        schedule = [(t, c, n) for c, n in conditions for t in trials]
    todo = [(t, c, n) for t, c, n in schedule if t not in done[(c, n)]]
    print(f'[benchmark] Set {set_number}: trials {(set_number - 1) * args.set_size + 1:02d}-'
          f'{set_number * args.set_size:02d} of {len(conditions)} conditions '
          f'({args.set_size * len(conditions)} trials per set); '
          f'{len(todo)} to run. '
          f'LLM: {"dummy (no API)" if args.dummy_llm else (args.llm_args or "query default")}; '
          f'LCM {args.lcm_url}', flush=True)

    if args.plan:
        for c, n in conditions:
            left = [t for t, c2, n2 in todo if (c2, n2) == (c, n)]
            print(f'  {c:14s} {n:5s} done {len(done[(c, n)]):3d}  to run: '
                  + (', '.join(f'{t:02d}' for t in left) or '-'))
        return

    consecutive_crashes = 0
    for i, (trial, controller, noise) in enumerate(todo):
        print(f'\n[benchmark] ({i + 1}/{len(todo)}) {controller} / {noise} / trial {trial:02d}',
              flush=True)
        for attempt in range(args.max_retries + 1):
            check_disk(args.log_root, args.min_free_gb)
            ensure_services()
            status, log_folder = run_trial(args, controller, noise, trial, params[(controller, noise)])
            if status != 'crash':
                consecutive_crashes = 0
                break
            consecutive_crashes += 1
            if consecutive_crashes >= 3 * (args.max_retries + 1):
                raise SystemExit('[benchmark] Too many consecutive crashes; see the procs/ '
                                 f'logs, e.g. {op.join(log_folder, "procs")}')
            if attempt < args.max_retries:
                # The retry gets a new numbered folder; drop the crashed one.
                shutil.rmtree(log_folder, ignore_errors=True)
                print(f'[benchmark] crashed; deleted {log_folder}; retrying '
                      f'({attempt + 1}/{args.max_retries})', flush=True)
        record_trial(args, controller, noise, trial, status, log_folder)
        _CURRENT_TRIAL.update(log_folder=None, csv=None)

    for p in services.values():
        p.kill()
    print('\n[benchmark] Done. Per-condition results: '
          + ', '.join(op.join(args.data_root, c, n, 'summary.csv') for c, n in conditions),
          flush=True)


if __name__ == '__main__':
    main()
