#!/bin/bash
# T-074, for the four moved targets:
#   _drag        surf21 with drags (candidate_drag_forces)
#   _cemel2      the cross-entropy baseline (make_cem_configs.sh)
# both with the far-field rule only for strokes that start beside the dough.
set -e
cd "$(dirname "$0")/../../.."
mk() { python3 examples/deform/analysis/make_config.py "$@"; }
F="full_shape_push_slide_beside_only: true   # T-074"
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  b=${t}_surf21_noc3_12
  mk $b ${b}_drag --opt "$F" --opt "candidate_drag_forces: [2.0]   # T-074" --opt "candidate_drag_directions: 8"
  [ -d examples/deform/parameters/${b}_k1000_cemel ] || continue
  mk ${b}_k1000_cemel ${b}_k1000_cemel2 --opt "$F"
done
