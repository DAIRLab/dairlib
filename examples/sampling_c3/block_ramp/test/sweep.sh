#!/usr/bin/env bash
# sweep.sh <reps> <opts.yaml> ...: runs stages a and b <reps> times per
# options file (sequentially; trials share CPU-sensitive real-time sims) and
# prints analyze.py's summary. Runs go to runs/<opts name>/<stage>_<rep>.
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
REPS=$1; shift
for O in "$@"; do
  N=$(basename "$O" .yaml)
  for r in $(seq 0 $((REPS - 1))); do
    for s in ${STAGES:-a b}; do
      D="$HERE/runs/$N/${s}_$r"
      [ -f "$D/run.npz" ] && continue
      T=${DUR:-$(python3 -c "import yaml; print(yaml.safe_load(open('$HERE/stages/$s/stage.yaml')).get('duration') or 10)")}
      "$HERE/run_trial.sh" "$s" "$O" "$T" "$D" > /dev/null
    done
  done
  python3 "$HERE/analyze.py" "$HERE"/runs/"$N"/*_*
done
