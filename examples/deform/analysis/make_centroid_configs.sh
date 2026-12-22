#!/bin/bash
# T-075, for the four moved targets: surf21 with the squared centroid offset
# added to the full-shape error, weight 1 (_cen1) or 3 (_cen3).
set -e
cd "$(dirname "$0")/../../.."
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  b=${t}_surf21_noc3_12
  for w in 1 3; do
    python3 examples/deform/analysis/make_config.py $b ${b}_cen$w \
      --opt "full_shape_centroid_weight: $w.0   # T-075"
  done
done
