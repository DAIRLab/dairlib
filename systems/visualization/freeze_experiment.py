#!/usr/bin/env python3
"""Freezes (SIGSTOP) or resumes (SIGCONT) an experiment's processes.

Used by the figure pmds and the visualizers' figure mode to pause an
experiment at any moment for screenshots, then continue it.

    freeze_experiment.py {freeze,resume,toggle} PROGRAM [PROGRAM ...]

A PROGRAM matches a process whose program path is PROGRAM or ends in
/PROGRAM: argv[0] for binaries (bazel-bin/examples/trifinger_LLM/trifinger_sim
matches trifinger_LLM/trifinger_sim) and the script for python processes
(python3 systems/llm/query_LLM.py matches llm/query_LLM.py). Only the program
is matched, never the arguments, so a visualizer launched with these names on
its command line is not frozen. Child processes of a match are signalled too.

Freezing signals the programs in the order given (list the simulator first so
it stops publishing before the controllers stop); resuming signals them in
reverse (the simulator last, after the controllers are listening again).
`toggle` resumes if any matched process is stopped and freezes otherwise.

A PROGRAM written pause:PROGRAM is paused instead of stopped: it gets SIGUSR1
to freeze and SIGUSR2 to resume, and keeps running (e.g. wuji_sim stops
simulating but still serves LCM, so the figure visualizer can edit its state
while frozen). Only use it for programs that handle those signals; the default
action of both is to terminate. The script waits briefly after pausing (so the
simulator stops before the controllers do) and before resuming (so the
controllers have drained what was published while they were stopped).

The simulators reset their real-time pacing after a pause, so a resumed
experiment continues in real time instead of fast-forwarding. An LLM query in
flight during a long freeze may time out on resume.
"""

import argparse
import os
import signal
import sys
import time

PAUSE_PREFIX = "pause:"


def read_process(pid):
    """Returns (argv, parent pid, state) for a pid, or None if it is gone."""
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            argv = [a.decode(errors="replace") for a in f.read().split(b"\0") if a]
        with open(f"/proc/{pid}/stat") as f:
            stat = f.read()
    except OSError:
        return None
    # The command name (field 2) may contain spaces; it ends at the last ')'.
    fields = stat[stat.rfind(")") + 2:].split()
    return argv, int(fields[1]), fields[0]


def program(argv):
    """The program a process runs: its script for python, else argv[0]."""
    if not argv:
        return ""
    if os.path.basename(argv[0]).startswith("python"):
        script = [a for a in argv[1:] if not a.startswith("-")]
        return script[0] if script else ""
    return argv[0]


def matches(path, name):
    return path == name or path.endswith("/" + name)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("action", choices=["freeze", "resume", "toggle"])
    parser.add_argument("programs", nargs="+")
    args = parser.parse_args()

    processes = {}
    for entry in os.listdir("/proc"):
        if entry.isdigit():
            info = read_process(int(entry))
            if info is not None:
                processes[int(entry)] = info

    # Never signal this script or whatever launched it (the visualizer or
    # procman), even though their command lines name the programs.
    excluded = set()
    pid = os.getpid()
    while pid > 1 and pid in processes and pid not in excluded:
        excluded.add(pid)
        pid = processes[pid][1]

    children = {}
    for pid, (_, ppid, _) in processes.items():
        children.setdefault(ppid, []).append(pid)

    def tree(root):
        pids, stack = [], [root]
        while stack:
            pid = stack.pop()
            if pid not in excluded:
                pids.append(pid)
                stack.extend(children.get(pid, []))
        return pids

    groups = []  # (program name, pids, paused not stopped), in the order given.
    for name in args.programs:
        soft = name.startswith(PAUSE_PREFIX)
        if soft:
            name = name[len(PAUSE_PREFIX):]
        roots = [pid for pid, (argv, _, _) in processes.items()
                 if pid not in excluded and matches(program(argv), name)]
        # A paused program's children are left alone.
        pids = sorted(roots) if soft else [p for root in sorted(roots) for p in tree(root)]
        if pids:
            groups.append((name, pids, soft))
    if not groups:
        print("freeze_experiment: none of the programs is running:",
              " ".join(args.programs))
        return 1

    action = args.action
    if action == "toggle":
        stopped = any(processes[p][2] == "T"
                      for _, pids, soft in groups if not soft for p in pids)
        action = "resume" if stopped else "freeze"
    freeze = action == "freeze"
    for name, pids, soft in groups if freeze else reversed(groups):
        if soft:
            sig = signal.SIGUSR1 if freeze else signal.SIGUSR2
            if not freeze:
                time.sleep(0.1)
        else:
            sig = signal.SIGSTOP if freeze else signal.SIGCONT
        for pid in pids:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        if soft and freeze:
            time.sleep(0.05)
        verb = ("pause" if freeze else "unpause") if soft else action
        print(f"freeze_experiment: {verb} {name} (pids {pids})")
    print(f"freeze_experiment: experiment {'FROZEN' if action == 'freeze' else 'RESUMED'}")
    sys.stdout.flush()
    return 0


if __name__ == "__main__":
    sys.exit(main())
