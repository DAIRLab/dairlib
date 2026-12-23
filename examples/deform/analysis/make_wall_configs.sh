#!/bin/bash
# T-079: the bar target beside a wall along its far side, for surf22 (strokes)
# and C3 beside the strokes (c3and3c).  The simulator needs the same wall:
#   run_sim_headless.sh ... --sim-param "walls: [[0.28, 0.285, 0.1, 0.48, 0.31, 0.16]]"
#   bar_x10_wall_surf22_noc3_12          planner that knows the wall
#   bar_x10_wall_surf22_noc3_12_blind    planner that does not (same wall in the simulator)
set -e
cd "$(dirname "$0")/../../.."
P=examples/deform/parameters
W="walls: [[0.28, 0.285, 0.1, 0.48, 0.31, 0.16]]   # T-079"
mk() { python3 examples/deform/analysis/make_config.py "$@" > /dev/null; }
for v in "" _c3and3c; do
  d=bar_x10_wall_surf22_noc3_12$v
  mk flat75x3_surf22_noc3_12$v ${d}_blind --mesh targets/bar_x10_wall.obj
  mk ${d}_blind $d --model-opt "$W" \
    --opt "object_contacts_fixed_boxes: true   # T-079"
  sed -i -E 's/^mu_per_pair_type: .*/mu_per_pair_type: [0.4165, 1, 0.78, 0.78]   # T-060, T-079/
             s/^resolve_contacts_to_lists: \[\[0, 1, 5, 0\]/resolve_contacts_to_lists: [[0, 1, 5, 4]/
             s/^( +)\[1, 1, 8, 0\]/\1[1, 1, 8, 4]/' $P/$d/elastoplastic_sc3_options.yaml
  python3 examples/deform/analysis/extend_c3_weights.py $P/$d/elastoplastic_sc3_options.yaml 40
done
