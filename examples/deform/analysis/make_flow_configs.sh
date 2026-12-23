#!/bin/bash
# T-076, for the four moved targets: the fitted flow field (flow_field_study.py,
# seeds 20-22 of E-220 to E-223) in the predicted shape, on surf21 (_flow) and
# on surf21 with the centroid term and lower side pushes (_cen1_low_flow).
set -e
cd "$(dirname "$0")/../../.."
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  b=${t}_surf21_noc3_12
  for c in $b ${b}_cen1_low; do
    python3 examples/deform/analysis/make_config.py $c ${c}_flow \
      --opt "full_shape_flow_field: [2.28, 3.53, 2.97, 1.01, 1.54, 3.18, 7.1e-5]   # T-076"
  done
done
