#!/usr/bin/env bash
# Run one closed-loop simulated dough-shaping experiment without procman or a
# display, log it with start_logging.py, and stop everything after a wall-clock
# duration.
#
# Usage (from anywhere; run inside tmux, since runs take minutes):
#   examples/deform/run_sim_headless.sh <wall_seconds> [--visualizer] [--note "<text>"]
#
# Mirrors franka_sim.pmd's start_experiment script: OSC, then sampling C3, then
# (50 ms later) the MPM simulator, plus the LCM logger.  Every process's stdout
# and stderr go to <run dir>/proc_<name>.txt.  The simulator is started with
# `bazel run` from elastoplastic_drake inside the mpm_drake_env conda env, as
# the procman deputy does; build it first so the run starts at once.
set -u

WALL_SECONDS=${1:?usage: run_sim_headless.sh <wall_seconds> [--visualizer] [--note text]}
shift
VISUALIZER=0
NOTE=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --visualizer) VISUALIZER=1 ;;
    --note) NOTE="$2"; shift ;;
    *) echo "unknown argument $1"; exit 2 ;;
  esac
  shift
done

DAIRLIB=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
SIMREPO=${SIMREPO:-$HOME/mpm_drake/elastoplastic_drake}
LOGROOT=${LOGROOT:-/home/bibit/logs}
cd "$DAIRLIB"

PIDS=()
cleanup() {
  echo "[run_sim_headless] stopping processes"
  for pid in "${PIDS[@]}"; do
    # Each process runs in its own process group (setsid); kill the group.
    kill -INT -- "-$pid" 2>/dev/null
  done
  sleep 3
  for pid in "${PIDS[@]}"; do
    kill -KILL -- "-$pid" 2>/dev/null
  done
}
trap cleanup EXIT INT TERM

# 1. Logger: prints the run directory on its first line.
LOGGER_OUT=$(mktemp)
setsid python3 examples/deform/start_logging.py sim "$LOGROOT" >"$LOGGER_OUT" 2>&1 &
PIDS+=($!)
for _ in $(seq 50); do
  RUNDIR=$(head -n 1 "$LOGGER_OUT")
  [[ -d "$RUNDIR" ]] && break
  sleep 0.2
done
if [[ ! -d "${RUNDIR:-}" ]]; then
  echo "[run_sim_headless] logger failed:"; cat "$LOGGER_OUT"; exit 1
fi
echo "[run_sim_headless] run directory: $RUNDIR"
{
  echo "started: $(date -Iseconds)"
  echo "wall_seconds: $WALL_SECONDS"
  echo "note: $NOTE"
} >"$RUNDIR/run_info.txt"

start() {  # start <name> <command...>: run in its own process group
  local name=$1; shift
  setsid "$@" >"$RUNDIR/proc_$name.txt" 2>&1 &
  PIDS+=($!)
}

# 2. Controllers, then the simulator.
[[ $VISUALIZER == 1 ]] && start visualizer \
  bazel-bin/examples/deform/franka_visualizer --is_simulation=true
start franka_osc bazel-bin/examples/deform/franka_osc_controller --is_simulation=true
start sampling_c3 bazel-bin/examples/deform/franka_deform_controller --is_simulation=true
sleep 0.05
# bash -i so ~/.bashrc sets PATH and LD_LIBRARY_PATH as in the interactive
# shell where the build ran; a different environment makes bazel rebuild Drake.
start simulator bash -ic "conda activate mpm_drake_env && cd $SIMREPO && \
  exec bazel run examples/multibody/deformable/elastoplastic --config=omp --"

# 3. Wait, stopping early if a controller or the simulator dies.
END=$((SECONDS + WALL_SECONDS))
while (( SECONDS < END )); do
  sleep 5
  for i in "${!PIDS[@]}"; do
    if ! kill -0 "${PIDS[$i]}" 2>/dev/null; then
      echo "[run_sim_headless] process ${PIDS[$i]} exited early"
      echo "early_exit_pid: ${PIDS[$i]} at ${SECONDS}s" >>"$RUNDIR/run_info.txt"
      END=$SECONDS
    fi
  done
done
echo "ended: $(date -Iseconds)" >>"$RUNDIR/run_info.txt"
echo "[run_sim_headless] done: $RUNDIR"
