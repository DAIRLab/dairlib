#!/bin/bash
# T-078: does C3 shape the dough in closed loop when it is the only planner?
# surf22 without the sampled strokes: every plan comes from C3, at the current
# location and at the samples.  For flat75, flat75x3 and groove_x3:
#   c3only      60 ADMM iterations, rho_scale 1.15 (plans that satisfy the LCS)
#   c3only3     3 iterations, rho_scale 3, as in the original SC3 (plans that
#               violate the LCS; they only have to work in closed loop)
#   c3only3p    the same, and C3 keeps its location for up to 17 plans (4.25 s)
#               instead of leaving once the rollout predicts no gain
#   c3only3b    c3only3, and p's goal in C3's cost is where the tool would touch
#               the target straight below it, not the closest target point
#   c3only3b5   the same, with 5 times the weight on p
#   c3and3b     c3only3b beside the sampled strokes (the better plan wins)
#   c3only3c    c3only3b5, and p's yield force stays above its weight in rollouts
#   c3and3c     c3only3c beside the sampled strokes
#   c3ref3c     c3and3c, and C3 also starts from the best stroke of each sample and
#               replaces it when its plan is better (T-062)
# (c3only3b, b5, c and c3and3b, c, c3ref3c also for cross_y3 and bowl_xy25.)
set -e
cd "$(dirname "$0")/../../.."
P=examples/deform/parameters
mk() { python3 examples/deform/analysis/make_config.py "$@" > /dev/null; }
OFF=(--opt "candidate_press_forces: []   # T-078: no strokes"
     --opt "candidate_push_forces: []   # T-078"
     --opt "candidate_push_to_target_forces: []   # T-078"
     --opt "ablate_c3_plan: false   # T-078")
for t in flat75 flat75x3 groove_x3; do
  b=${t}_surf22_noc3_12
  mk $b ${b}_c3only "${OFF[@]}"
  sed -i -E 's/^num_additional_samples_repos: .*/num_additional_samples_repos: 3/; s/^num_additional_samples_c3: .*/num_additional_samples_c3: 4/' \
    $P/${b}_c3only/sampling_params.yaml   # as in _few, for the solve time
  mk $b ${b}_c3only3 "${OFF[@]}" --opt "admm_iter: 3   # T-078" --opt "rho_scale: 3   # T-078"
  mk ${b}_c3only3 ${b}_c3only3p --opt "reposition_when_plan_holds: null   # T-078"
  sed -i -E 's/^(num_control_loops_to_wait(_position)?): .*/\1: 17/' $P/${b}_c3only3p/progress_params.yaml
done
Y=(--model-opt "ninth_vertex_min_yield: 0.3   # T-078")
B=(--opt "ninth_vertex_target_below_ee: true   # T-078")
IT=(--opt "ablate_c3_plan: false   # T-078" --opt "admm_iter: 3   # T-078" --opt "rho_scale: 3   # T-078")
for t in flat75 flat75x3 groove_x3 cross_y3 bowl_xy25; do
  b=${t}_surf22_noc3_12
  mk $b ${b}_c3only3b "${OFF[@]}" "${IT[@]}" "${B[@]}"
  mk ${b}_c3only3b ${b}_c3only3b5 --opt "ninth_vertex_cost_scale: 5.0   # T-078"
  mk $b ${b}_c3and3b "${IT[@]}" "${B[@]}"
  mk ${b}_c3only3b5 ${b}_c3only3c "${Y[@]}"
  mk ${b}_c3and3b ${b}_c3and3c --opt "ninth_vertex_cost_scale: 5.0   # T-078" "${Y[@]}"
  mk ${b}_c3and3c ${b}_c3ref3c --opt "c3_refines_primitive: 1.0   # T-078"
done
