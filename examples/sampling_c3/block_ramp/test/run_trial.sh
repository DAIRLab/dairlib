#!/usr/bin/env bash
# Headless block_ramp C3 trial on an isolated LCM port.
# Usage: run_trial.sh <a|b> <c3_options.yaml> <c3_seconds> <outdir>
# Same binaries/params as franka_LLM_sim_block_ramp.pmd (franka_sim,
# franka_osc_controller, franka_LLM_c3_controller --demo_name=block_ramp); only
# the sim's initial state (stages/<s>/sim_params.yaml), the goal
# (stages/<s>/goal_params.yaml) and the C3 options file differ. record.py
# forces C3 mode (radio channel 12) and records.
set -u
STAGE=$1; OPTS=$(realpath "$2"); DUR=$3; mkdir -p "$4"; OUT=$(realpath "$4")
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=/home/ericcui/dairlib
URL="udpm://239.255.76.67:${PORT:-7671}?ttl=0"
P=examples/sampling_c3/block_ramp/parameters
cp "$OPTS" "$OUT/c3_options.yaml"; echo "$STAGE" > "$OUT/stage"
sed -e "s#^sampling_c3_options_file:.*#sampling_c3_options_file: $OUT/c3_options.yaml#" \
    -e "s#^sim_params_file:.*#sim_params_file: $HERE/stages/$STAGE/sim_params.yaml#" \
    -e "s#^goal_params_file:.*#goal_params_file: $HERE/stages/$STAGE/goal_params.yaml#" \
    "$ROOT/$P/sampling_c3_controller_params.yaml" > "$OUT/controller_params.yaml"
cd "$ROOT"
B=bazel-bin/examples/sampling_c3
FLAGS="--demo_name=block_ramp --lcm_url=$URL"
python3 "$HERE/record.py" "$OUT" "$URL" > "$OUT/record.log" 2>&1 &
REC=$!
$B/franka_LLM_c3_controller $FLAGS --controller_params_file="$OUT/controller_params.yaml" > "$OUT/c3.log" 2>&1 &
C3=$!
$B/franka_osc_controller $FLAGS > "$OUT/osc.log" 2>&1 &
OSC=$!
sleep 3
$B/franka_sim $FLAGS --controller_params_file="$OUT/controller_params.yaml" > "$OUT/sim.log" 2>&1 &
SIM=$!
sleep "$DUR"
sleep 1
kill $C3 $OSC $SIM 2>/dev/null; sleep 0.3; kill -TERM $REC 2>/dev/null
wait 2>/dev/null
echo "done $OUT"
