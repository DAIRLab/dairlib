#!/bin/bash
# T-066 baseline: surf21 with the cross-entropy method in place of its sampled
# locations and its catalogue of strokes (see cem_rounds in
# elastoplastic_sc3_options.h), for the four moved targets.  Based on the k1000
# sets (make_plasticity_configs.sh, run it first): with multiplier 8 a thin
# bar of the squashed network can yield under the dough's own weight, so that
# holding still looks bad at some samples, and a free search seeks those out.
#   cem     one Gaussian refitted to the elites
#   cemel   draws around each elite (keeps several modes)
#   (cemel2, with the corrected far-field rule: make_drag_configs.sh)
set -e
cd "$(dirname "$0")/../../.."
mk() { python3 examples/deform/analysis/make_config.py "$@"; }
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  b=${t}_surf21_noc3_12_k1000
  mk $b ${b}_cem --opt "cem_rounds: 3   # T-066" --opt "cem_population: 64" --opt "cem_elites: 8"
  mk ${b}_cem ${b}_cemel --opt "cem_around_elites: true   # T-066"
done
