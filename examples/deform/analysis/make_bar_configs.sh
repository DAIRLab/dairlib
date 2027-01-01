#!/bin/bash
# T-107: flat bars to be bent into an L or a U.  Each configuration of the slab target
# with another target mesh and its node targets; nothing else changes.
# Run from the dairlib root.
for v in _surf22_noc3_12_c3only3c_s6u10{,_k1,_rigiddent} _surf22_noc3_12; do
  for b in bar20L:bar20_L bar20U:bar20_U bar16L:bar16_L; do
    python3 examples/deform/analysis/make_config.py flat75x3$v ${b%%:*}$v \
      --mesh targets/${b##*:}.obj
  done
done
# More bends: a Z (left, then right), a C (one even turn of 180 degrees) and a V (120 degrees)
for v in _surf22_noc3_12_c3only3c_s6u10 _surf22_noc3_12; do
  for b in Z C V; do
    python3 examples/deform/analysis/make_config.py flat75x3$v bar20$b$v --mesh targets/bar20_$b.obj
  done
done
# T-112: letters: a J (180 degrees at one end), an S (150 left, 150 right) and a C (one even turn of 230 degrees)
for v in _surf22_noc3_12_c3only3c_s6u10_n36 _surf22_noc3_12_n36; do
  for b in J S C230; do
    python3 examples/deform/analysis/make_config.py flat75x3$v bar20$b$v --mesh targets/bar20_$b.obj
  done
done
