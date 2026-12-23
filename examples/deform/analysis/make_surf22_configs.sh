#!/bin/bash
# T-076: surf22 = surf21 + centroid term and lower side pushes (T-075) + flow
# field (T-076), i.e. <target>_surf21_noc3_12_cen1_low_flow under its own name,
# for all eight targets, the fine-grid targets (T-018) and, for flat75x3 and
# groove_x3, one component less each:
#   those of make_ablation_configs.sh and make_plasticity_configs.sh.  With the
#   flow field, geomonly means: flow field and imprint, no reduced model
#   noflow    the old prediction (slide rule and radial press flow)
#   nocen     no centroid term
# and for the four moved targets the cross-entropy baseline (k1000_cemel) with
# the same prediction and cost.  Run after the surf21 generators.
set -e
cd "$(dirname "$0")/../../.."
P=examples/deform/parameters
mk() { python3 examples/deform/analysis/make_config.py "$@" > /dev/null; }
CEN=(--opt "full_shape_centroid_weight: 1.0   # T-075")
LOW=(--opt "surface_side_height: 0.021   # T-075")
FLOW=(--opt "full_shape_flow_field: [2.28, 3.53, 2.97, 1.01, 1.54, 3.18, 7.1e-5]   # T-076")
MOVED="flat75x3 groove_x3 cross_y3 bowl_xy25"
for t in $MOVED flat75 groove cross bowl; do
  mk ${t}_surf21_noc3_12 ${t}_surf22_noc3_12 "${CEN[@]}" "${LOW[@]}" "${FLOW[@]}"
done
for t in $MOVED; do
  for v in fine k1000_cemel; do
    mk ${t}_surf21_noc3_12_$v ${t}_surf22_noc3_12_$v "${CEN[@]}" "${LOW[@]}" "${FLOW[@]}"
  done
done
for t in flat75x3 groove_x3; do
  a=${t}_surf21_noc3_12; b=${t}_surf22_noc3_12
  for v in 8node oldmodel geomonly surfcost nodecost sumcost noentry few c3few \
           k1 k2 k1000 rigiddent; do
    mk ${a}_$v ${b}_$v "${CEN[@]}" "${LOW[@]}" "${FLOW[@]}"
  done
  mk $a ${b}_noflow "${CEN[@]}" "${LOW[@]}"
  mk $a ${b}_nocen "${LOW[@]}" "${FLOW[@]}"
done
