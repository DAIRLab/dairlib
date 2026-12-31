#!/bin/bash
# T-097: SC3 with 36 instead of 12 new start locations per plan; nothing else changes.
# Run from the dairlib root.
cd examples/deform/parameters
# E-389: 36 is better (mean T -0.50 mm [-0.84, -0.21] over 25 pairs) and adopted, also
# for the fixed strokes (S2) it is compared with.
n36() {
 local a=$1 b=${1}_n36
 mkdir -p $b
 for f in $a/*; do sed "s#parameters/$a/#parameters/$b/#" $f > $b/$(basename $f); done
 sed -i -E 's/^(num_additional_samples_(repos|c3)): 12 .*/\1: 36   # T-097/' $b/sampling_params.yaml
}
S2=_surf22_noc3_12; SC3=${S2}_c3only3c_s6u10
for t in flat75x3 groove_x3 cross_y3 bowl_xy25 bar20L bar20U bar16L bar20Z bar20V bar_x10_wall; do
 n36 $t$SC3; n36 $t$S2
done
# E-397 to E-400: what the finals are compared with, so that one planner runs through the paper
for t in flat75 groove cross bowl; do n36 $t$SC3; done
n36 bar_x10_wall${SC3}_blind
for t in bar20L bar20U bar16L; do for v in rigiddent k1; do n36 $t${SC3}_$v; done; done
for t in flat75x3 groove_x3; do
 for v in 8node rigiddent elastic9 elastic k8 k2 k1 onegoal tablepress force50 noflow geomonly nocen nodecost; do
  n36 $t${SC3}_$v
 done
done
