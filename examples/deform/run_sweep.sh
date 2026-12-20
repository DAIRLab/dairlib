#!/usr/bin/env bash
# Run a seed sweep of run_sim_headless.sh, several runs at a time, each on its
# own LCM port so the runs cannot hear each other.
#
# Usage (inside tmux; a sweep takes a while):
#   examples/deform/run_sweep.sh -j <parallel> -s "<seed> <seed> ..." [-p <base_port>] [-t <omp threads per sim>] -- <run_sim_headless.sh args...>
# Example:
#   examples/deform/run_sweep.sh -j 3 -s "$(seq -s ' ' 20 29)" -- \
#     600 --lockstep 0.25 --sim-end 80 --gdb-controller --note "T-015 sweep"
#
# Worker k (0-based) uses LCM port <base_port>+k (default base 7700) and takes
# seeds k, k+j, k+2j, ... of the list.  "--seed <s>" is appended to the runner
# arguments, and the note gets " [seed <s>, worker k/j]".  Use --sim-end
# (lockstep) so every run covers the same sim time however the machine is
# shared; the runner's wall-clock argument is then only a cap.  Each sim gets
# OMP_NUM_THREADS = -t (default 32 / j): in lockstep the sim and its controller
# take turns, so this keeps the cores busy without oversubscribing them.
# Worker k's runner output goes to <sweep log dir>/sweep_<start time>_w<k>.txt
# (the directory of $SWEEP_LOG_DIR, default /home/bibit/Documents/deformable/auto/logs).
# Stop a sweep with Ctrl-C (each runner then stops its own processes).
set -u
JOBS=2
SEEDS=""
BASE_PORT=7700
THREADS=""
LOGDIR=${SWEEP_LOG_DIR:-/home/bibit/Documents/deformable/auto/logs}
STAMP=$(date +%m%d_%H%M%S)
while [[ $# -gt 0 ]]; do
  case "$1" in
    -j) JOBS=$2; shift 2 ;;
    -s) SEEDS=$2; shift 2 ;;
    -p) BASE_PORT=$2; shift 2 ;;
    -t) THREADS=$2; shift 2 ;;
    --) shift; break ;;
    *) echo "unknown argument $1"; exit 2 ;;
  esac
done
[[ -n $SEEDS ]] || { echo "usage: run_sweep.sh -j N -s \"seeds\" -- <runner args>"; exit 2; }
RUNNER_ARGS=("$@")
# Pull the note out so the seed can be appended to it.
NOTE=""
ARGS=()
for ((i = 0; i < ${#RUNNER_ARGS[@]}; i++)); do
  if [[ ${RUNNER_ARGS[$i]} == --note ]]; then
    NOTE=${RUNNER_ARGS[$((i + 1))]}; i=$((i + 1))
  else
    ARGS+=("${RUNNER_ARGS[$i]}")
  fi
done

[[ -n $THREADS ]] || THREADS=$((32 / JOBS))
DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
read -r -a SEED_LIST <<<"$SEEDS"

worker() {
  local k=$1 port=$((BASE_PORT + $1))
  for ((idx = k; idx < ${#SEED_LIST[@]}; idx += JOBS)); do
    local s=${SEED_LIST[$idx]}
    local out="$LOGDIR/sweep_${STAMP}_w$k.txt"
    echo "[run_sweep] worker $k port $port: seed $s ($(date +%T)), output in $out"
    "$DIR/run_sim_headless.sh" "${ARGS[@]}" --seed "$s" --lcm-port "$port" \
      --omp-threads "$THREADS" --note "$NOTE [seed $s, worker $k/$JOBS]" \
      >>"$out" 2>&1
    grep "run directory" "$out" | tail -n 1 | sed "s/^/[w$k] /"
  done
}

PIDS=()
# Background workers (and their runners) ignore SIGINT, so on Ctrl-C send TERM
# to each worker's runner (it stops its own processes), then to the worker.
stop() {
  for p in "${PIDS[@]}"; do pkill -TERM -P "$p"; kill -TERM "$p" 2>/dev/null; done
  wait
  echo "[run_sweep] stopped ($(date +%T))"
  exit 130
}
trap stop INT TERM HUP
for ((k = 0; k < JOBS; k++)); do
  worker "$k" &
  PIDS+=($!)
  sleep 5  # stagger start-up (logger directory numbers, initial load)
done
wait
echo "[run_sweep] all done ($(date +%T))"
