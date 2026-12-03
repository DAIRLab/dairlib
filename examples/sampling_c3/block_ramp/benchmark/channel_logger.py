#!/usr/bin/env python3
"""Logs selected LCM channels to an LCM log file with per-channel rate limits.

A space-saving alternative to lcm-logger for long benchmarks: a full block_ramp
log is ~3.4 MB/s, dominated by OSC debug, robot input and C3 plan channels the
metrics never read. Event timestamps are receive times (as lcm-logger's), so
examples/sampling_c3/extract_llm_metrics.py reads these logs unchanged.

Usage:
  channel_logger.py --lcm-url URL --out LOGFILE --channel NAME[:MAX_HZ[:changes]] ...

MAX_HZ 0 (or omitted) logs every message. With ":changes", a message is also
logged whenever its payload differs from the last logged one (for slowly
changing, frequently re-broadcast channels). With ":modes" (for
lcmt_sampling_c3_debug), a message is also logged whenever is_c3_mode,
llm_sample_is_valid or mode_switch_reason changes, so mode switches keep their
exact times. SIGINT/SIGTERM close the log.
"""
import argparse
import re
import signal
import sys
import time

import os.path as op

import lcm

sys.path.append(op.join(op.dirname(op.abspath(__file__)), '..', '..', '..', '..',
                        'bazel-bin', 'lcmtypes'))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--lcm-url', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--channel', action='append', required=True,
                    help='NAME[:MAX_HZ[:changes]] (repeatable)')
    args = ap.parse_args()

    period = {}
    on_change = set()
    on_mode = set()
    for spec in args.channel:
        parts = spec.split(':')
        name = parts[0]
        hz = float(parts[1]) if len(parts) > 1 and parts[1] else 0.0
        period[name] = 1.0 / hz if hz > 0 else 0.0
        if len(parts) > 2 and parts[2] == 'changes':
            on_change.add(name)
        if len(parts) > 2 and parts[2] == 'modes':
            on_mode.add(name)
    if on_mode:
        import dairlib  # noqa: F401  (lcmt_sampling_c3_debug)
        debug_type = sys.modules['dairlib'].lcmt_sampling_c3_debug

    log = lcm.EventLog(args.out, 'w', overwrite=True)
    last_time = {}
    last_data = {}
    counts = dict.fromkeys(period, 0)
    running = [True]

    last_mode = {}

    def handle(channel, data):
        now = time.time()
        p = period.get(channel, 0.0)
        changed = channel in on_change and data != last_data.get(channel)
        if channel in on_mode:
            m = debug_type.decode(data)
            key = (m.is_c3_mode, m.llm_sample_is_valid, m.mode_switch_reason)
            changed = key != last_mode.get(channel)
            last_mode[channel] = key
        if p and now - last_time.get(channel, -1e9) < p and not changed:
            return
        last_time[channel] = now
        if channel in on_change:
            last_data[channel] = data
        log.write_event(int(now * 1e6), channel, data)
        counts[channel] += 1

    def stop(signum, frame):
        running[0] = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    lc = lcm.LCM(args.lcm_url)
    for name in period:
        lc.subscribe('^' + re.escape(name) + '$', handle)
    print(f'[channel_logger] Logging {len(period)} channels to {args.out}', flush=True)
    while running[0]:
        try:
            lc.handle_timeout(100)
        except OSError:      # interrupted by the stop signal
            pass
    log.close()
    print('[channel_logger] Closed; messages per channel: ' +
          ', '.join(f'{k}={v}' for k, v in counts.items()), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
