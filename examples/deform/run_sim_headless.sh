#!/usr/bin/env bash
# Run one closed-loop simulated dough-shaping experiment without procman or a
# display, log it with start_logging.py, and stop everything after a wall-clock
# duration.
#
# Usage (from anywhere; run inside tmux, since runs take minutes):
#   examples/deform/run_sim_headless.sh <wall_seconds> [--visualizer] [--lockstep <dt>] [--plan-delay] [--sim-end <s>] [--c3-params <yaml>] [--gdb-controller] [--seed <n>] [--lcm-port <port>] [--omp-threads <n>] [--driver "<cmd>"] [--sim-param "key: value"]... [--start <k>] [--tool-radius <m>] [--note "<text>"]
#
# <wall_seconds> is a wall-clock cap.  With --sim-end <s> (lockstep only) the
# simulator exits after <s> seconds of sim time, which ends the run early, so
# runs sharing the machine still cover the same sim horizon.
#
# --omp-threads <n>: OMP_NUM_THREADS for the simulator (default: all cores).
# Needed when runs share the machine: several 32-thread OpenMP sims
# oversubscribe the cores and each runs ~5x slower.
#
# --lcm-port <port>: put every process (and the logger) on its own LCM
# multicast port, udpm://239.255.76.67:<port>?ttl=0, so several runs can share
# the machine (default 7667, the usual LCM URL).  See run_sweep.sh.
#
# --lockstep <dt>: the simulator pauses every <dt> simulated seconds until the
# sampling C3 controller has published its update for that time, so results do
# not depend on controller speed (needs elastoplastic_drake with --lockstep_dt).
#
# --plan-delay (after --lockstep <dt>): send every plan one lockstep period late
# and timestamp it accordingly, i.e. a controller that plans back to back with
# a latency of <dt> (T-051).
#
# --sim-param "key: value" (repeatable): replace a key of the simulator's
# elastoplastic_sim_params.yaml or mpm_params.yaml for this run only.  The
# run's copies are in <run dir>/sim_res/ (T-068, T-069).
# --tool-radius <m>: radius of the simulated spherical tip (T-073).  Use a
# parameter set whose reduced_model_params.yaml has the same ee_radius.
# --tool-roller "<radius> <length> <yaw>": a horizontal roller with round ends
# instead, its axis <length> m long and <yaw> rad from world x (T-090).  Needs
# the same ee_radius and ee_roller: [<length>, <yaw>] in that file.
# --start <k>: random starting condition k of analysis/start_conditions.py.
#
# --seed <n>: seed the controller's sampling random engine (default: random).
# The MPM sim itself is not bit-deterministic (OpenMP), so runs with the same
# seed can still drift apart.
#
# --gdb-controller: run the sampling C3 controller under gdb.  If the simulator
# reports a lockstep timeout (controller hung), the runner sends the controller
# SIGABRT; gdb then prints every thread's backtrace into proc_sampling_c3.txt
# and the run stops.  (Attaching gdb later is not allowed: ptrace_scope = 1.)
#
# Sweep snapshots: run this script from a snapshot made by snapshot_sweep.py
# (<snap>/dairlib/examples/deform/run_sim_headless.sh, or that run_sweep.sh)
# to use frozen binaries and parameters; <snap>/dairlib/snapshot_env.sh then
# points the simulator at its frozen copy.
#
# Mirrors franka_sim.pmd's start_experiment script: OSC, then sampling C3, then
# (50 ms later) the MPM simulator, plus the LCM logger.  Every process's stdout
# and stderr go to <run dir>/proc_<name>.txt.  The simulator binary runs
# inside the mpm_drake_env conda env, as under the procman deputy; build it
# first (see below).
set -u

WALL_SECONDS=${1:?usage: run_sim_headless.sh <wall_seconds> [--visualizer] [--note text]}
shift
VISUALIZER=0
NOTE=""
# --write_files=false: otherwise the sim dumps test<frame>.obj into its cwd
# every frame (about 15 KB each).
SIM_ARGS="--write_files=false"
C3_ARGS=""
C3_PARAMS=""
GDB_CONTROLLER=0
DRIVER=""
LCM_PORT=7667
SIM_ENV=""
SIM_PARAMS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --visualizer) VISUALIZER=1 ;;
    --note) NOTE="$2"; shift ;;
    --lockstep) SIM_ARGS="$SIM_ARGS --lockstep_dt=$2"; C3_ARGS="$C3_ARGS --lockstep"; LOCKSTEP_DT=$2; shift ;;
    --plan-delay) C3_ARGS="$C3_ARGS --lockstep_delay_plan --lockstep_solve_time=${LOCKSTEP_DT:?--plan-delay needs --lockstep first}" ;;
    --c3-params) C3_PARAMS="$2"; C3_ARGS="$C3_ARGS --controller_params=$2"; shift ;;
    --gdb-controller) GDB_CONTROLLER=1 ;;
    --seed) C3_ARGS="$C3_ARGS --seed=$2"; shift ;;
    --sim-end) SIM_ARGS="$SIM_ARGS --lockstep_end_time=$2"; shift ;;
    --lcm-port) LCM_PORT="$2"; shift ;;
    --omp-threads) SIM_ENV="OMP_NUM_THREADS=$2"; shift ;;
    --driver) DRIVER="$2"; shift ;;
    --sim-param) SIM_PARAMS+=("$2"); shift ;;
    --tool-radius) SIM_PARAMS+=("tool_radius: $2"); shift ;;
    --tool-roller) SIM_PARAMS+=("tool_roller: $2"); shift ;;
    --start) mapfile -t -O ${#SIM_PARAMS[@]} SIM_PARAMS < <(python3 "$(dirname "${BASH_SOURCE[0]}")/analysis/start_conditions.py" "$2"); shift ;;
    *) echo "unknown argument $1"; exit 2 ;;
  esac
  shift
done

DAIRLIB=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
SIMREPO=${SIMREPO:-$HOME/mpm_drake/elastoplastic_drake}
LOGROOT=${LOGROOT:-/home/bibit/logs}
cd "$DAIRLIB"
LCM_URL="udpm://239.255.76.67:${LCM_PORT}?ttl=0"
# lcm-logger (and anything else using the default URL) reads LCM_DEFAULT_URL.
export LCM_DEFAULT_URL=$LCM_URL
LCM_ARG="--lcm_url=$LCM_URL"

PIDS=()
cleanup() {
  # Ignore SIGPIPE: if whatever reads our stdout is gone, an echo must not kill
  # this handler before it has stopped the processes.
  trap '' PIPE
  echo "[run_sim_headless] stopping processes" 2>/dev/null
  for pid in "${PIDS[@]}"; do
    # Each process runs in its own process group (setsid); kill the group.
    kill -INT -- "-$pid" 2>/dev/null
  done
  sleep 3
  for pid in "${PIDS[@]}"; do
    kill -KILL -- "-$pid" 2>/dev/null
  done
}
trap cleanup EXIT INT TERM HUP PIPE

# 1. Logger: prints the run directory on a line of its own.
LOGGER_OUT=$(mktemp)
setsid python3 examples/deform/start_logging.py sim "$LOGROOT" >"$LOGGER_OUT" 2>&1 &
PIDS+=($!)
for _ in $(seq 50); do
  # Not simply line 1: Python warnings can come first (stderr is in there too).
  RUNDIR=$(grep -m 1 "^/.*/[0-9_]*/[0-9]*$" "$LOGGER_OUT")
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
  echo "sim_args: $SIM_ARGS"
  echo "c3_args: $C3_ARGS"
  echo "lcm_url: $LCM_URL"
  echo "sim_env: $SIM_ENV"
  for p in "${SIM_PARAMS[@]}"; do echo "sim_param: $p"; done
  echo "dairlib: $DAIRLIB"
  [[ -f $DAIRLIB/snapshot_env.sh ]] && echo "snapshot: $(dirname "$DAIRLIB")"
} >"$RUNDIR/run_info.txt"

# start_logging.py copied the default parameter files; also keep the override's
# directory (the override yaml and the files it points to).
if [[ -n $C3_PARAMS ]]; then
  mkdir -p "$RUNDIR/c3_params_override"
  cp "$(dirname "$C3_PARAMS")"/*.yaml "$RUNDIR/c3_params_override/"
fi

start() {  # start <name> <command...>: run in its own process group
  local name=$1; shift
  setsid "$@" >"$RUNDIR/proc_$name.txt" 2>&1 &
  PIDS+=($!)
}

# 2. Controllers, then the simulator.
[[ $VISUALIZER == 1 ]] && start visualizer \
  bazel-bin/examples/deform/franka_visualizer --is_simulation=true  # LCM_DEFAULT_URL
OSC_ARGS=""
# T-091: a planner that turns the tool also sends the arm its orientation.
if [[ -n $C3_PARAMS ]] && grep -q "^ee_roller_yaws:" "$(dirname "$C3_PARAMS")/reduced_model_params.yaml"; then
  OSC_ARGS="--track_orientation"
fi
start franka_osc bazel-bin/examples/deform/franka_osc_controller --is_simulation=true "$LCM_ARG" $OSC_ARGS
C3_CMD=(bazel-bin/examples/deform/franka_deform_controller --is_simulation=true "$LCM_ARG" $C3_ARGS)
# --driver "<cmd>": run <cmd> (given --lcm_url=...) instead of the C3
# controller, e.g. a scripted EE motion (analysis/press_test.py, T-029).
[[ -n $DRIVER ]] && C3_CMD=($DRIVER "$LCM_ARG")
if [[ $GDB_CONTROLLER == 1 ]]; then
  C3_CMD=(gdb -q -batch -ex "handle SIGPIPE nostop noprint pass" -ex run \
          -ex "thread apply all bt" --args "${C3_CMD[@]}")
fi
start sampling_c3 "${C3_CMD[@]}"
C3_PID=${PIDS[-1]}
sleep 0.05
# Run the built binary directly rather than `bazel run`: bazel's cache depends
# on the calling shell's PATH and LD_LIBRARY_PATH, so `bazel run` from a
# different shell can silently rebuild all of Drake (~10 min).  Build it first:
#   bash -ic 'conda activate mpm_drake_env && cd ~/mpm_drake/elastoplastic_drake \
#     && bazel build examples/multibody/deformable/elastoplastic --config=omp'
SIMBIN=$SIMREPO/bazel-bin/examples/multibody/deformable/elastoplastic
SIM_SNAP_ENV=""
if [[ -f $DAIRLIB/snapshot_env.sh ]]; then
  # Frozen simulator: its own copy of the binary, its bazel shared libraries
  # (searched before the binary's RUNPATH) and its parameter yamls.
  source "$DAIRLIB/snapshot_env.sh"
  SIM_SNAP_ENV="LD_LIBRARY_PATH=$SIM_LIB:\$LD_LIBRARY_PATH DRAKE_RESOURCE_ROOT=$SIM_RESOURCE_ROOT"
fi
if (( ${#SIM_PARAMS[@]} )); then
  # This run's own simulator parameters.
  python3 examples/deform/sim_param_override.py \
    "${SIM_RESOURCE_ROOT:-$(realpath "$SIMBIN").runfiles}" "$RUNDIR/sim_res" \
    "${SIM_PARAMS[@]}" || exit 1
  SIM_SNAP_ENV="$SIM_SNAP_ENV DRAKE_RESOURCE_ROOT=$RUNDIR/sim_res"
fi
[[ -x $SIMBIN ]] || { echo "[run_sim_headless] build $SIMBIN first"; exit 1; }
start simulator bash -ic "conda activate mpm_drake_env && cd $SIMREPO && \
  exec env $SIM_ENV $SIM_SNAP_ENV $SIMBIN $SIM_ARGS '$LCM_ARG'"

# 3. Wait, stopping early if a controller or the simulator dies.
END=$((SECONDS + WALL_SECONDS))
while (( SECONDS < END )); do
  sleep 5
  if [[ $GDB_CONTROLLER == 1 && -z ${ABORTED:-} ]] && \
      grep -q "no controller update" "$RUNDIR/proc_simulator.txt"; then
    ABORTED=1
    echo "[run_sim_headless] lockstep timeout: dumping controller stacks"
    echo "gdb_abort: at ${SECONDS}s after a lockstep timeout" >>"$RUNDIR/run_info.txt"
    pkill -ABRT -P "$C3_PID"
  fi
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
