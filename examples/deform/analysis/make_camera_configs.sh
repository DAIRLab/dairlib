#!/bin/bash
# T-086: SC3 and S2 of the paper, with a depth image of the free surface in place of the particles
# (depth_observation.h).  Suffix _cam<noise in mm>.  Nothing else changes.
#   make_camera_configs.sh <noise in mm>
set -e
cd "$(dirname "$0")/../../.."
N=$(python3 -c "print($1 / 1000)")
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  for b in ${t}_surf22_noc3_12 ${t}_surf22_noc3_12_c3only3c_s6u10; do
    python3 examples/deform/analysis/make_config.py $b ${b}_cam$1 --model-opt "depth_camera_noise: $N   # T-086"
  done
done
