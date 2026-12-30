#!/bin/bash
# T-097: SC3 with 36 instead of 12 new start locations per plan; nothing else changes.
# Run from the dairlib root.
cd examples/deform/parameters
for t in groove_x3 cross_y3 bar20L bar20U bar16L; do
  a=${t}_surf22_noc3_12_c3only3c_s6u10; b=${a}_n36
  mkdir -p $b
  for f in $a/*; do sed "s#parameters/$a/#parameters/$b/#" $f > $b/$(basename $f); done
  sed -i -E 's/^(num_additional_samples_(repos|c3)): 12 .*/\1: 36   # T-097/' $b/sampling_params.yaml
done
