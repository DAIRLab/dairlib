#!/bin/bash
# T-067: does the plasticity of the reduced model matter?  surf21 with
#   k1, k2, k1000  sim_to_control_stiffness_multiplier 1, 2 or 1000 instead of 8
#                  (modulus and yield stress of the joints between the 8 nodes)
#   rigiddent      1000, and p's dent about 50 times too hard to yield
# for the four moved targets.  Offline counterpart: plasticity_study.py.
set -e
cd "$(dirname "$0")/../../.."
mk() { python3 examples/deform/analysis/make_config.py "$@"; }
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  b=${t}_surf21_noc3_12
  for k in 1 2 1000; do
    mk $b ${b}_k$k --model-opt "sim_to_control_stiffness_multiplier: $k.0   # T-067"
  done
  mk ${b}_k1000 ${b}_rigiddent --model-opt "ninth_vertex_contact_pressure: 100000   # T-067"
done
