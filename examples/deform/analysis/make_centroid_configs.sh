#!/bin/bash
# T-075, for the four moved targets: surf21 with the squared centroid offset
# added to the full-shape error, weight 1 (_cen1) or 3 (_cen3).
set -e
cd "$(dirname "$0")/../../.."
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  b=${t}_surf21_noc3_12
  for w in 1 3; do
    python3 examples/deform/analysis/make_config.py $b ${b}_cen$w \
      --opt "full_shape_centroid_weight: $w.0   # T-075"
  done
done
# _cen1_low: also side samples 2.1 instead of 2.5 cm above the lowest particle.
# 8% of the dough ends as a skirt outside the target, mostly below 1.5 cm,
# where a sphere of 1.95 cm radius centred at 2.5 cm hardly reaches.
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  python3 examples/deform/analysis/make_config.py ${t}_surf21_noc3_12_cen1 ${t}_surf21_noc3_12_cen1_low \
    --opt "surface_side_height: 0.021   # T-075"
done
# On top of _cen1_low: _drag (T-074); and the cross-entropy baseline with the
# same cost, _k1000_cemel3 (its search chooses its own heights).
F="full_shape_push_slide_beside_only: true   # T-074"
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  b=${t}_surf21_noc3_12
  python3 examples/deform/analysis/make_config.py ${b}_cen1_low ${b}_cen1_low_drag --opt "$F" \
    --opt "candidate_drag_forces: [2.0]   # T-074" --opt "candidate_drag_directions: 8"
  [ -d examples/deform/parameters/${b}_k1000_cemel2 ] || continue
  python3 examples/deform/analysis/make_config.py ${b}_k1000_cemel2 ${b}_k1000_cemel3 \
    --opt "full_shape_centroid_weight: 1.0   # T-075"
done
