#!/bin/bash
# T-083: predictive sampling (Howell et al. 2022) at every sampled location, in
# place of the catalogue of strokes (see ps_samples in
# elastoplastic_sc3_options.h).  Model, prediction, cost and sampled locations
# as in surf22; no C3 plans.
#   ps32    32 samples per location, straight strokes (one knot)
#   ps32k2  32 samples, two knots, so a plan can change direction
set -e
cd "$(dirname "$0")/../../.."
mk() { python3 examples/deform/analysis/make_config.py "$@" > /dev/null; }
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  b=${t}_surf22_noc3_12
  # k1000: with softer joints the network sags at some locations, and a free
  # search finds them (T-066).
  mk $b ${b}_ps32 --model-opt "sim_to_control_stiffness_multiplier: 1000.0   # T-083" --opt "ps_samples: 32   # T-083" --opt "ps_knots: 1" --opt "ps_noise: 0.03" --opt "ps_force_noise: 2.0"
  mk ${b}_ps32 ${b}_ps32k2 --opt "ps_knots: 2"
done
