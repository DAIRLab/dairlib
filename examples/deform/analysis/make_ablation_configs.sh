#!/bin/bash
# T-059: ablations of the final version, one component less each:
#   make_ablation_configs.sh <generation: surf20 or surf21>
# for flat75x3 and groove_x3, named <target>_<gen>_noc3_12_<variant>:
#   c3few     C3 plans too, few samples (compare with few)
#   few       few samples, no C3 plans
#   8node     no ninth vertex
#   nodecost  node-target cost instead of the predicted full shape
#   surfcost  surface cost of the 9-node shape
#   geomonly  particles moved by geometry only, no node motion (as surf19)
#   oldmodel  node motion from the reduced model without the T-060 repairs
#   noentry   pushes may go into the target region
#   sumcost   shape cost summed over the knots, samples inherit the EE velocity
#             (surf21 only)
set -e
cd "$(dirname "$0")/../../.."
gen=$1; P=examples/deform/parameters; A=examples/deform/analysis
mk() { python3 $A/make_config.py "$@" > /dev/null; }
last=()
if [ "$gen" = surf21 ]; then
  last=(--opt "full_shape_terminal_cost: true   # T-061"
        --opt "samples_start_at_rest: true   # T-061")
fi
for t in flat75x3 groove_x3; do
  b=${t}_${gen}_noc3_12
  mk $b ${b}_few
  sed -i -E 's/^num_additional_samples_repos: .*/num_additional_samples_repos: 3/; s/^num_additional_samples_c3: .*/num_additional_samples_c3: 4/' \
    $P/${b}_few/sampling_params.yaml
  mk ${b}_few ${b}_c3few --opt "ablate_c3_plan: false   # ablation"
  $A/make_model_configs.sh ${t}_surf19_noc3_12_8node ${b}_8node > /dev/null
  mk ${b}_8node ${b}_8node "${last[@]}" \
    --model-opt "ninth_vertex_contact_pressure: 0   # ablation: no p"
  mk $b ${b}_nodecost --opt "shape_ranking_cost_scale: 0   # ablation" \
    --opt "full_shape_ranking_cost: false   # ablation"
  mk $b ${b}_surfcost --opt "full_shape_ranking_cost: false   # ablation"
  mk $b ${b}_geomonly --opt "full_shape_node_motion: false   # ablation" \
    --opt "full_shape_push_slide: [0.1, 0.016]   # ablation" \
    --opt "full_shape_push_slide_adds: false   # ablation"
  mk ${t}_surf19_noc3_12_nodemotion ${b}_oldmodel "${last[@]}" \
    --opt "full_shape_push_slide: [0.1, 1.0]   # T-060: far field of a dent only" \
    --opt "full_shape_push_slide_adds: true   # T-060"
  mk $b ${b}_noentry --opt "push_max_target_entry: null   # ablation"
  if [ "$gen" = surf21 ]; then
    mk $b ${b}_sumcost --opt "full_shape_terminal_cost: false   # ablation" \
      --opt "samples_start_at_rest: false   # ablation"
  fi
done
