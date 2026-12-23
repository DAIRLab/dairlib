#!/bin/bash
# T-071: the planner with the 16 strokes (surf22), but with every stroke scored by
# the learned particle model (particle_net.h) in place of the reduced model.
#   learned   weights in LEARNED (default: trained on all states of the oracle study)
set -e
cd "$(dirname "$0")/../../.."
W=${LEARNED:-/home/bibit/logs/learned_study/gnn_all.bin}
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  b=${t}_surf22_noc3_12
  python3 examples/deform/analysis/make_config.py $b ${b}_learned --opt "learned_model_file: $W   # T-071" > /dev/null
done
