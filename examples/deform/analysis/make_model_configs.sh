#!/bin/bash
# T-060: surf20 = surf19 with the repaired reduced model (node motion back in
# the full-shape prediction).  See analysis/node_motion_study.py.
set -e
cd "$(dirname "$0")/../../.."
#   make_model_configs.sh              surf20 for all eight targets
#   make_model_configs.sh <src> <dst>  the same changes to one other config
repair() {
  local src=$1 dst=$2
  python3 examples/deform/analysis/make_config.py $src $dst \
    --opt "rest_ground_contacts: true   # T-060" \
    --opt "plastic_flow_damping: 1.0   # T-060: the MPM dough is rate independent" \
    --opt "mu_per_pair_type: [0.4165, 1, 0.78]   # T-060: 1.5 N slides the 1.9 N dough" \
    --opt "full_shape_node_motion: true   # T-060" \
    --opt "full_shape_push_slide: [0.1, 1.0]   # T-060: far field of a dent only" \
    --opt "full_shape_push_slide_adds: true   # T-060" \
    --model-opt "ninth_vertex_contact_pressure: 1800   # T-060: 2.2 N press plateau / sphere cross-section" \
    --model-opt "ninth_vertex_softness: 0.004   # T-060"
  # 5 ground contacts in the planning LCS: p and all 4 bottom nodes
  sed -i 's/^resolve_contacts_to_lists: \[\[0, 1, 4, 0\],/resolve_contacts_to_lists: [[0, 1, 5, 0],/' \
    examples/deform/parameters/$dst/elastoplastic_sc3_options.yaml
  # ... and C3's weights for the 5th contact (only used when C3 solves)
  python3 examples/deform/analysis/extend_c3_weights.py \
    examples/deform/parameters/$dst/elastoplastic_sc3_options.yaml
}
if [ $# = 2 ]; then repair "$1" "$2"; exit; fi
for t in flat75x3 groove_x3 cross_y3 bowl_xy25 flat75 groove cross bowl; do
  repair ${t}_surf19_noc3_12 ${t}_surf20_noc3_12
done
