#!/usr/bin/env python3
"""Stand-in "LLM" for testing the trifinger jack benchmark without any API calls.

Serves Ollama's /api/chat locally, so the real query scripts run unchanged with
  --provider ollama --ollama-url http://127.0.0.1:<port> --model dummy
It reads the fingertips, jack pose and final goal from LCM (C3_ACTUAL,
C3_FINAL_TARGET) and answers with a naive proposal: three fingertip samples
around the jack (each near its finger's side, random radius, height and
+/-30 degree angle jitter), and a subgoal 2 cm from the jack toward the goal
with the goal orientation. Candidates are checked with the query's own
validate_proposal (workspace, clearance, IK, reposition path) and redrawn until
one passes, so the query accepts it. When the prompt asks for spline knots, it
adds a trajectory that presses each fingertip 2 cm toward the jack over 2 s and
holds.

This is a pipeline test fixture, not a planner.
"""
import argparse
import json
import math
import os.path as op
import random
import re
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import lcm
import numpy as np

DAIRLIB_DIR = op.abspath(op.join(op.dirname(__file__), '..', '..', '..', '..'))
sys.path.append(op.join(DAIRLIB_DIR, 'bazel-bin', 'lcmtypes'))
sys.path.append(op.join(DAIRLIB_DIR, 'examples', 'trifinger_LLM'))
import dairlib  # noqa: E402
from model import RobotModel, validate_proposal  # noqa: E402

N_EE = 9                  # three XYZ fingertips lead the C3 state
PRESS = 0.02              # spline: fingertip travel toward the jack (m)
PRESS_KNOTS = 8           # ... over 8 knots (2 s at knot_dt 0.25)
DEFAULT_KNOTS = 32


class State:
    def __init__(self, lcm_url):
        self.lock = threading.Lock()
        self.actual = None    # (tips (9,), q_wxyz, p)
        self.goal = None      # (q_wxyz, p)
        self.lc = lcm.LCM(lcm_url)
        self.lc.subscribe('C3_ACTUAL', self._actual)
        self.lc.subscribe('C3_FINAL_TARGET', self._final)
        threading.Thread(target=self._spin, daemon=True).start()

    def _spin(self):
        while True:
            self.lc.handle_timeout(100)

    @staticmethod
    def _state(data):
        return np.asarray(dairlib.lcmt_c3_state.decode(data).state, dtype=float)

    def _actual(self, channel, data):
        x = self._state(data)
        with self.lock:
            self.actual = (x[:N_EE], x[N_EE:N_EE + 4], x[N_EE + 4:N_EE + 7])

    def _final(self, channel, data):
        x = self._state(data)
        with self.lock:
            self.goal = (x[N_EE:N_EE + 4], x[N_EE + 4:N_EE + 7])

    def snapshot(self):
        with self.lock:
            return self.actual, self.goal


def fmt(v):
    return '[' + ', '.join(f'{x:.4f}' for x in v) + ']'


def proposal(state, model, spline, knot_count, tries=300):
    actual, goal = state.snapshot()
    initial = model.initial.reshape(3, 3)
    if actual is None:
        tips, q, c = initial.reshape(9), np.array([1.0, 0, 0, 0]), np.zeros(3)
    else:
        tips, q, c = actual
    q_goal, p_goal = goal if goal is not None else (q, c)
    q_goal = q_goal / np.linalg.norm(q_goal)
    d = p_goal[:2] - c[:2]
    dist = float(np.linalg.norm(d))
    d = d / dist if dist > 1e-6 else np.array([1.0, 0.0])
    # The subgoal takes the goal orientation, so it also takes the goal's
    # height (resting on the ground in that orientation).
    subgoal = np.array([c[0], c[1], p_goal[2]])
    subgoal[:2] += min(0.02, dist) * d
    actual_dict = {'objects': [{'quaternion_wxyz': list(q), 'position_xyz': list(c)}],
                   'ee_positions': list(tips)}
    samples = None
    for _ in range(tries):
        candidate = np.zeros((3, 3))
        for i in range(3):
            angle = math.atan2(initial[i, 1], initial[i, 0]) + math.radians(random.uniform(-30, 30))
            r = random.uniform(0.06, 0.09)
            candidate[i] = [c[0] + r * math.cos(angle), c[1] + r * math.sin(angle),
                            random.uniform(0.03, 0.07)]
        candidate = np.clip(candidate, model.sample_lower, model.sample_upper)
        parsed = {'samples_xyz': candidate.tolist(), 'objects_quat': [list(q_goal)],
                  'objects_pos': [list(subgoal)]}
        try:
            validate_proposal(parsed, model, actual=actual_dict)
        except Exception:  # noqa: BLE001 - redraw
            continue
        samples = candidate
        break
    if samples is None:   # let the query reject it and reprompt
        samples = initial
    lines = (f'sample locations: [{", ".join(fmt(s) for s in samples)}]\n'
             f'object 0 goal orientation: {fmt(q_goal)}\n'
             f'object 0 goal position: {fmt(subgoal)}')
    if not spline:
        return lines
    knots, seed = [], None
    for k in range(knot_count):
        s = min(k / PRESS_KNOTS, 1.0) * PRESS
        p = samples.copy()
        for i in range(3):
            toward = c[:2] - p[i, :2]
            n = np.linalg.norm(toward)
            if n > 1e-6:
                p[i, :2] += s * toward / n
        p = np.clip(p, model.lower + 1e-4, model.upper - 1e-4)
        if k:
            try:
                seed = model.solve_ik(p.reshape(9), seed)
            except Exception:  # noqa: BLE001 - unreachable press: hold the previous knot
                p = np.asarray(knots[-1]['position']).reshape(3, 3)
        knots.append({'t': round(k * 0.25, 2), 'position': [round(x, 4) for x in p.reshape(9)]})
    knots[0]['position'] = [round(x, 4) for x in samples.reshape(9)]
    return ('```json\n' + json.dumps({'knot_dt': 0.25, 'knots': knots}) + '\n```\n' + lines)


def make_handler(state, model, delay):
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            text = ' '.join(str(m.get('content', '')) for m in body.get('messages', []))
            time.sleep(delay)
            match = re.search(r'exactly (\d+) spline knots', text)
            content = proposal(state, model, spline='knot_dt' in text,
                               knot_count=int(match.group(1)) if match else DEFAULT_KNOTS)
            out = json.dumps({'model': body.get('model', 'dummy'),
                              'message': {'role': 'assistant', 'content': content},
                              'done': True, 'prompt_eval_count': 0,
                              'eval_count': 0}).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(out)))
            self.end_headers()
            self.wfile.write(out)

        def log_message(self, *args):
            pass
    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--lcm-url', required=True)
    ap.add_argument('--port', type=int, default=11501)
    ap.add_argument('--delay', type=float, default=1.0,
                    help='Simulated response latency per request (s)')
    args = ap.parse_args()
    state = State(args.lcm_url)
    model = RobotModel('jack')
    server = ThreadingHTTPServer(('127.0.0.1', args.port), make_handler(state, model, args.delay))
    print(f'[dummy_llm] Serving /api/chat on 127.0.0.1:{args.port} (no external API)',
          flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
