#!/bin/bash
# T-059: configs of the final experiments, all derived from the surf12 family:
#   make_final_configs.sh <new generation, e.g. surf19> [entry limit in m]
# Writes <target>_<gen>_noc3_12 for all eight targets and, for flat75x3 and
# groove_x3, the variants
#   <gen>              C3 plans too, few samples
#   <gen>_noc3         no C3 plans, the same few samples
#   ..._12_8node       no ninth vertex
#   ..._12_nodecost    node-target cost instead of the predicted full shape
#   ..._12_surfcost    surface cost of the 9-node shape
#   ..._12_nodemotion  full shape predicted with the reduced model's node motion
#   ..._12_noentry     pushes may go into the target region
set -e
cd "$(dirname "$0")/../../.."
gen=$1; entry=$2
opts=(--opt "candidate_push_to_target_forces: [0.0, 2.0]   # T-057"
      --opt "surface_side_overhang_fraction: 0.5   # T-057"
      --opt "full_shape_push_slide: [0.1, 0.016]   # T-057"
      --opt "full_shape_node_motion: false   # T-057")
limit=(); [ -n "$entry" ] && limit=(--opt "push_max_target_entry: $entry   # T-058")
mk() { python3 examples/deform/analysis/make_config.py "$@" > /dev/null; }
for t in flat75x3 groove_x3 cross_y3 bowl_xy25 flat75 groove cross bowl; do
  mk ${t}_surf12_noc3_12 ${t}_${gen}_noc3_12 "${opts[@]}" "${limit[@]}"
done
for t in flat75x3 groove_x3; do
  for v in "" _noc3 _noc3_12_8node _noc3_12_nodecost; do
    mk ${t}_surf12$v ${t}_${gen}$v "${opts[@]}" "${limit[@]}"
  done
  b=${t}_${gen}_noc3_12
  mk $b ${b}_surfcost --opt "full_shape_ranking_cost: false   # ablation"
  mk $b ${b}_nodemotion --opt "full_shape_node_motion: true   # ablation" \
    --opt "full_shape_push_slide: null   # ablation"
  mk $b ${b}_noentry --opt "push_max_target_entry: null   # ablation"
done
