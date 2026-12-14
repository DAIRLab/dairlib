#!/usr/bin/env python3
"""Single jack tip (topple) with the TriFinger, NO LLM: stands in for
trifinger_manual_start for trifinger_LLM_c3_controller --manual.

    trifinger_jack_tip_driver.py [--arm 0|1|2] [--lcm_url URL]

The controller's --manual final goal topples the jack over --topple_arm (use
the same arm here). This publishes that arm's fingertip sample (the pivot
samples of the fixed-goal tuning suite) on LLM_SAMPLE and pulses Start
(SAMPLING_C3_RADIO channel 12); C3 then runs in receding horizon from the
fingertips' settled positions. Whenever a C3 stage ends before the jack is on
its goal (the controller leaves C3 when it stops making progress), Start is
pulsed again after the fingers resettle, up to --max_starts times, so C3 keeps
working on the one goal.
"""
import argparse
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "bazel-bin/lcmtypes"))
import lcm  # noqa: E402
from dairlib import lcmt_c3_state, lcmt_radio_out, lcmt_sampling_c3_debug  # noqa: E402

# Fingertip samples (3 x XYZ) that pivot the jack over each arm.
SAMPLES = {
    0: [-0.0257, 0.0489, 0.0648, 0.104, -0.06, 0.08, -0.0552, -0.0021, 0.0648],
    1: [0, 0.12, 0.08, 0.0295, -0.0467, 0.0648, -0.0295, -0.0467, 0.0648],
    2: [0.0257, 0.0489, 0.0648, 0.0552, -0.0021, 0.0648, -0.104, -0.06, 0.08],
}


def state_message(values):
    m = lcmt_c3_state()
    m.utime = int(time.time() * 1e6)
    m.num_states = len(values)
    m.state = [float(v) for v in values]
    m.state_names = [f"x_{i}" for i in range(len(values))]
    return m


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--arm", type=int, default=1, choices=(0, 1, 2))
    parser.add_argument("--lcm_url", default="udpm://239.255.76.67:7667?ttl=0")
    parser.add_argument("--max_starts", type=int, default=20)
    args = parser.parse_args()
    bus = lcm.LCM(args.lcm_url)
    latest = {}
    bus.subscribe("SAMPLING_C3_DEBUG",
                  lambda _, d: latest.update(debug=lcmt_sampling_c3_debug.decode(d)))
    sample = SAMPLES[args.arm]
    print(f"[jack tip driver] arm {args.arm}, sample {sample}", flush=True)
    starts, start_until, next_start = 0, 0.0, time.monotonic() + 2.0
    was_c3, pressed, next_sample = False, False, 0.0
    while True:
        bus.handle_timeout(20)
        now = time.monotonic()
        debug = latest.get("debug")
        c3 = bool(debug.is_c3_mode) if debug else False
        if was_c3 and not c3:
            # Done if the controller reports the goal reached.
            if debug.current_pos_error < 0.02 and debug.current_rot_error < 0.1:
                print("[jack tip driver] jack on its goal", flush=True)
                starts = args.max_starts
            else:
                print(f"[jack tip driver] C3 stage ended (reason {debug.mode_switch_reason}, "
                      f"pos {debug.current_pos_error:.3f} m, rot {debug.current_rot_error:.2f} rad)",
                      flush=True)
                next_start = now + 1.5
        was_c3 = c3
        if not c3 and starts < args.max_starts and now >= next_start:
            starts += 1
            start_until = now + 0.6
            next_start = float("inf")
            print(f"[jack tip driver] start {starts}", flush=True)
        if now >= next_sample:
            next_sample = now + 0.1
            bus.publish("LLM_SAMPLE", state_message(sample).encode())
        # Hold Start longer than a C3 solve, then release once (rising edges).
        radio = lcmt_radio_out()
        if now < start_until:
            radio.channel[12] = 1
            bus.publish("SAMPLING_C3_RADIO", radio.encode())
            pressed = True
        elif pressed:
            bus.publish("SAMPLING_C3_RADIO", radio.encode())
            pressed = False


if __name__ == "__main__":
    main()
