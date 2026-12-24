#!/bin/bash
# T-082: SC3 (C3 as the only planner) for the final experiments.
#   make_sc3_configs.sh <version, e.g. s5u10>
# From <target>_surf22_noc3_12_c3only3c_<version> of the four moved targets:
#   the centred targets flat75, groove, cross, bowl with the same parameters, and
#   ablations for flat75x3 and groove_x3, one component less each:
#   _onegoal     one goal per sampled location (no c3_goal_fractions)
#   _tablepress  C3 may push the tool into the table
#   _force50     force limit 50 N instead of 10 N
#   _geomonly    particles moved by geometry only, no motion of the network
#   _nodecost    cost of the node targets instead of the predicted full shape
set -e
cd "$(dirname "$0")/../../.."
v=c3only3c_$1; P=examples/deform/parameters
mk() { python3 examples/deform/analysis/make_config.py "$@" > /dev/null; }
opt() { grep -m1 "^$1:" $P/$2/elastoplastic_sc3_options.yaml; }
for pair in flat75:flat75x3 groove:groove_x3 cross:cross_y3 bowl:bowl_xy25; do
  t=${pair%%:*}_surf22_noc3_12; src=${pair##*:}_surf22_noc3_12_$v
  mk $src ${t}_$v --opt "$(opt target_mesh_file $t)"
  cp $P/$t/goal_params.yaml $P/${t}_$v/goal_params.yaml
done
for t in flat75x3 groove_x3; do
  b=${t}_surf22_noc3_12_$v
  mk $b ${b}_onegoal --opt "c3_goal_fractions: [1.0]   # ablation"
  mk $b ${b}_tablepress --opt "no_downward_force_at_table: false   # ablation"
  mk $b ${b}_force50 --opt "u_horizontal_limits: [-50, 50]   # ablation" \
    --opt "u_vertical_limits: [-50, 50]   # ablation"
  mk $b ${b}_geomonly --opt "full_shape_node_motion: false   # ablation" \
    --opt "full_shape_push_slide: [0.1, 0.016]   # ablation" \
    --opt "full_shape_push_slide_adds: false   # ablation"
  mk $b ${b}_nodecost --opt "shape_ranking_cost_scale: 0   # ablation" \
    --opt "full_shape_ranking_cost: false   # ablation"
done
