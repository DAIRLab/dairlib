#!/usr/bin/env python3
"""Stand-in "LLM" for testing the block_ramp benchmark without any API calls.

Serves Ollama's /api/chat locally, so the real query scripts run unchanged with
  --provider ollama --ollama-url http://127.0.0.1:<port> --model dummy
It reads the cube pose and final goal from LCM (C3_ACTUAL, C3_FINAL_TARGET)
and answers with a naive push: a subgoal 10 cm from the cube toward the goal,
a sample behind the cube on the opposite side, and (when the prompt asks for
spline knots) a 32-knot, 8 s trajectory that pushes 15 cm and holds. The push
direction gets a random +/-25 degree perturbation per request so that a
reprompt after a rejected proposal gets a different one.

This is a pipeline test fixture, not a planner: it does not try to get the
cube up the ramp.
"""
import argparse
import json
import math
import os.path as op
import random
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import lcm
import numpy as np

DAIRLIB_DIR = op.abspath(op.join(op.dirname(__file__), '..', '..', '..', '..'))
sys.path.append(op.join(DAIRLIB_DIR, 'bazel-bin', 'lcmtypes'))
import dairlib  # noqa: E402

SPLINE_KNOTS = 32       # block_ramp: 8 s at knot_dt 0.25 (query_LLM_pd.py)
CUBE_HALF = 0.04
EE_RADIUS = 0.02
X_LIMITS = (0.25, 0.73)
Y_LIMITS = (-0.50, 0.50)
RADIUS_LIMITS = (0.25, 0.73)


class State:
    def __init__(self, lcm_url):
        self.lock = threading.Lock()
        self.cube = None   # (q_wxyz, p)
        self.goal = None
        self.lc = lcm.LCM(lcm_url)
        self.lc.subscribe('C3_ACTUAL', self._actual)
        self.lc.subscribe('C3_FINAL_TARGET', self._final)
        threading.Thread(target=self._spin, daemon=True).start()

    def _spin(self):
        while True:
            self.lc.handle_timeout(100)

    @staticmethod
    def _pose(data):
        m = dairlib.lcmt_c3_state.decode(data)
        x = np.asarray(m.state, dtype=float)
        n_ee = (len(x) - 13) // 2
        return x[n_ee:n_ee + 4], x[n_ee + 4:n_ee + 7]

    def _actual(self, channel, data):
        with self.lock:
            self.cube = self._pose(data)

    def _final(self, channel, data):
        with self.lock:
            self.goal = self._pose(data)

    def snapshot(self):
        with self.lock:
            return self.cube, self.goal


def clip_xy(p):
    p = np.array(p, dtype=float)
    p[0] = np.clip(p[0], *X_LIMITS)
    p[1] = np.clip(p[1], *Y_LIMITS)
    r = math.hypot(p[0], p[1])
    r_clip = np.clip(r, *RADIUS_LIMITS)
    if r > 1e-9 and r != r_clip:
        p[:2] *= r_clip / r
    return p


def proposal(state, spline):
    cube, goal = state.snapshot()
    if cube is None:
        q, c = np.array([1.0, 0, 0, 0]), np.array([0.355, 0.20, 0.011])
    else:
        q, c = cube
    g = goal[1] if goal is not None else np.array([0.53, -0.28, 0.179])
    d = g[:2] - c[:2]
    d = d / max(np.linalg.norm(d), 1e-9)
    a = math.radians(random.uniform(-25.0, 25.0))
    d = np.array([d[0] * math.cos(a) - d[1] * math.sin(a),
                  d[0] * math.sin(a) + d[1] * math.cos(a)])
    z = max(c[2], 0.011) + 0.015
    sample = clip_xy([c[0] - (CUBE_HALF + EE_RADIUS + 0.03) * d[0],
                      c[1] - (CUBE_HALF + EE_RADIUS + 0.03) * d[1], z])
    subgoal = np.array([c[0] + 0.10 * d[0], c[1] + 0.10 * d[1], c[2]])
    q = q / np.linalg.norm(q)
    fmt = lambda v: '[' + ', '.join(f'{x:.4f}' for x in v) + ']'
    lines = (f'sample location: {fmt(sample)}\n'
             f'object 0 goal orientation: {fmt(q)}\n'
             f'object 0 goal position: {fmt(subgoal)}')
    if not spline:
        return lines
    knots = []
    for k in range(SPLINE_KNOTS):
        s = min(k / 16.0, 1.0) * 0.15   # push 15 cm over 4 s, then hold
        p = clip_xy([sample[0] + s * d[0], sample[1] + s * d[1], sample[2]])
        knots.append({'t': round(k * 0.25, 2), 'position': [round(x, 4) for x in p]})
    knots[0]['position'] = [round(x, 4) for x in sample]
    return ('```json\n' + json.dumps({'knot_dt': 0.25, 'knots': knots}) +
            '\n```\n' + lines)


def make_handler(state, delay):
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            text = ' '.join(str(m.get('content', '')) for m in body.get('messages', []))
            time.sleep(delay)
            content = proposal(state, spline='knot_dt' in text)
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
    ap.add_argument('--port', type=int, default=11500)
    ap.add_argument('--delay', type=float, default=1.0,
                    help='Simulated response latency per request (s)')
    args = ap.parse_args()
    state = State(args.lcm_url)
    server = ThreadingHTTPServer(('127.0.0.1', args.port), make_handler(state, args.delay))
    print(f'[dummy_llm] Serving /api/chat on 127.0.0.1:{args.port} (no external API)',
          flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
