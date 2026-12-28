#!/bin/bash
# T-091: the planners with a roller (make_roller_configs.sh, suffix _roll<mm>) that also choose the
# direction of the roller with each start location.
#   make_turning_roller_configs.sh <suffix of the roller> <number of directions>
# writes <target>_..._<suffix>y<n>, with n directions evenly over 180 degrees, one of them along y
# (the direction at the start).  Run with the same --tool-roller as the roller's.
set -e
cd "$(dirname "$0")/../../.."
YAWS=$(python3 -c "
import math
n = $2
print([round(math.pi / 2 - math.pi * ((i + n // 2) % n - n // 2) / n, 12) for i in range(n)])")
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  for b in ${t}_surf22_noc3_12_$1 ${t}_surf22_noc3_12_c3only3c_s6u10_$1; do
    python3 examples/deform/analysis/make_config.py $b ${b}y$2 \
      --model-opt "ee_roller_yaws: $YAWS   # T-091" &
  done
done
wait
