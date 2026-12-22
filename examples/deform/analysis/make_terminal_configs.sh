#!/bin/bash
# T-061: <to> = <from> + shape cost at the plan's last knot only + the EE starts
# at rest in every sample but the current location.
#   make_terminal_configs.sh surf20 surf21
set -e
cd "$(dirname "$0")/../../.."
for t in flat75x3 groove_x3 cross_y3 bowl_xy25 flat75 groove cross bowl; do
  python3 examples/deform/analysis/make_config.py ${t}_$1_noc3_12 ${t}_$2_noc3_12 \
    --opt "full_shape_terminal_cost: true   # T-061" \
    --opt "samples_start_at_rest: true   # T-061"
done
