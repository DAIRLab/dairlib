#!/usr/bin/env python3
"""record.py <outdir> <lcm_url>: forces C3 mode and records a trial.

Publishes lcmt_radio_out on SAMPLING_C3_RADIO at 20 Hz with channel[12] = 1
(the Xbox "force C3 mode" button), so LLMC3Controller starts C3 at once and
never switches to repositioning (no LLM samples are involved). All other
channels stay 0 (no teleop, force tracking on).

Before C3's first plan it also publishes a hold-in-place EE target (see
hold_msg). Records, until SIGTERM, to <outdir>/run.npz:
  cube_t, cube (N x 7 wxyz xyz), cube_v (N x 6)      sim object state (20 Hz)
  act_t, act (N x 19)       C3_ACTUAL: measured LCS state per solve
  plan_t, plan_x (N x 19 x K), plan_lam (N x 36 x K), plan_u (N x 3 x K)
  dbg_t, dbg_c3 (is_c3_mode), dbg_forced
"""
import signal
import sys
import threading
import time

import lcm
import numpy as np

sys.path.insert(0, '/home/ericcui/dairlib/bazel-bin/lcmtypes')
sys.path.insert(0, '/home/ericcui/dairlib/examples/sampling_c3/block_ramp/test/c3lcm')
from c3 import lcmt_output  # the c3 package's C3OutputGenerator message
from dairlib import (lcmt_c3_state, lcmt_metadata, lcmt_object_state,
                     lcmt_radio_out, lcmt_sampling_c3_debug,
                     lcmt_timestamped_saved_traj, lcmt_trajectory_block)
import yaml

HERE = '/home/ericcui/dairlib/examples/sampling_c3/block_ramp/test'

out, url = sys.argv[1], sys.argv[2]
lc = lcm.LCM(url)
D = {k: [] for k in ['cube_t', 'cube', 'cube_v', 'act_t', 'act', 'plan_t',
                     'plan_x', 'plan_lam', 'plan_u', 'dbg_t', 'dbg_c3',
                     'dbg_forced', 'tgt_t', 'tgt']}


def on_cube(_, data):
    m = lcmt_object_state.decode(data)
    D['cube_t'].append(m.utime * 1e-6)
    D['cube'].append(list(m.position))
    D['cube_v'].append(list(m.velocity))


def on_act(_, data):
    m = lcmt_c3_state.decode(data)
    D['act_t'].append(m.utime * 1e-6)
    D['act'].append(list(m.state))


def on_tgt(_, data):
    m = lcmt_c3_state.decode(data)
    D['tgt_t'].append(m.utime * 1e-6)
    D['tgt'].append(list(m.state))


def on_plan(_, data):
    m = lcmt_output.decode(data)
    s = m.solution
    D['plan_t'].append(m.utime * 1e-6)
    D['plan_x'].append(np.array(s.x_sol, np.float32))
    D['plan_lam'].append(np.array(s.lambda_sol, np.float32))
    D['plan_u'].append(np.array(s.u_sol, np.float32))


def on_dbg(_, data):
    m = lcmt_sampling_c3_debug.decode(data)
    D['dbg_t'].append(m.utime * 1e-6)
    D['dbg_c3'].append(m.is_c3_mode)
    D['dbg_forced'].append(m.is_forced_into_c3)


# Until C3 publishes its first tracking trajectory, the OSC would track its
# neutral pose (osc_params.neutral_position) and lunge into the cube. Hold the
# stage's initial EE pose instead (utime 1 marks these messages).
stage = open(f'{out}/stage').read().strip()
st = yaml.safe_load(open(f'{HERE}/stages/{stage}/stage.yaml'))
c3_started = threading.Event()


def block(name, data, t):
    b = lcmt_trajectory_block()
    b.trajectory_name = name
    b.num_points = len(t)
    b.num_datatypes = len(data)
    b.time_vec = list(t)
    b.datapoints = [[float(v)] * len(t) for v in data]
    b.datatypes = ['double'] * len(data)
    return b


def hold_msg():
    m = lcmt_timestamped_saved_traj()
    m.utime = 1
    s = m.saved_traj
    s.metadata = lcmt_metadata()
    s.metadata.name = 'hold'
    t = [0.0, 1000.0]
    blocks = [block('end_effector_position_target', st['ee_start'], t),
              block('end_effector_force_target', [0, 0, 0], t),
              block('end_effector_orientation_target', st['ee_quat_wxyz'], t)]
    s.trajectories = blocks
    s.num_trajectories = len(blocks)
    s.trajectory_names = [b.trajectory_name for b in blocks]
    return m.encode()


def on_track(_, data):
    if lcmt_timestamped_saved_traj.decode(data).utime != 1:
        c3_started.set()


lc.subscribe('TRACKING_TRAJECTORY_ACTOR', on_track)
lc.subscribe('OBJECT_CUBE_STATE_SIMULATION', on_cube)
lc.subscribe('C3_ACTUAL', on_act)
lc.subscribe('C3_TARGET', on_tgt)
lc.subscribe('C3_DEBUG_CURR', on_plan)
lc.subscribe('SAMPLING_C3_DEBUG', on_dbg)

running = True


def radio():
    msg = lcmt_radio_out()
    msg.radioReceiverSignalGood = True
    msg.receiverMedullaSignalGood = True
    msg.channel = [0.0] * 16
    msg.channel[12] = 1.0
    pub = lcm.LCM(url)
    hold = hold_msg()
    k = 0
    while running:
        if not c3_started.is_set():
            pub.publish('TRACKING_TRAJECTORY_ACTOR', hold)
        if k % 10 == 0:
            pub.publish('SAMPLING_C3_RADIO', msg.encode())
        k += 1
        time.sleep(0.005)


def save(*_):
    global running
    running = False
    np.savez_compressed(f'{out}/run.npz', **{k: np.array(v) for k, v in
                                             D.items()})
    sys.exit(0)


signal.signal(signal.SIGTERM, save)
signal.signal(signal.SIGINT, save)
threading.Thread(target=radio, daemon=True).start()
while True:
    lc.handle_timeout(100)
