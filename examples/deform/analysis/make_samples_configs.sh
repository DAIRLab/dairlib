#!/bin/bash
# T-097: SC3 with 36 instead of 12 new start locations per plan; nothing else changes.
# Run from the dairlib root.
cd examples/deform/parameters
# E-389: 36 is better (mean T -0.50 mm [-0.84, -0.21] over 25 pairs) and adopted, also
# for the fixed strokes (S2) it is compared with.
for t in flat75x3 groove_x3 cross_y3 bowl_xy25 bar20L bar20U bar16L bar20Z bar20V; do
 for v in _surf22_noc3_12_c3only3c_s6u10 _surf22_noc3_12; do
  a=$t$v; b=${a}_n36
  mkdir -p $b
  for f in $a/*; do sed "s#parameters/$a/#parameters/$b/#" $f > $b/$(basename $f); done
  sed -i -E 's/^(num_additional_samples_(repos|c3)): 12 .*/\1: 36   # T-097/' $b/sampling_params.yaml
 done
done
