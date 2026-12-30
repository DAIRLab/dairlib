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
#   _nocen       no centroid term
#   _noflow      the old prediction (slide rule and radial press flow)
#   _rigiddent   rigid ninth node: nothing in the model is plastic
#   _k8          network 8 times as strong as the dough (the setting of the
#                strokes); it hardly yields
#   _k1, _k2     network as strong as the dough and twice as strong: it yields
#                (T-099)
#   _8node       no ninth node, plastic network
#   _fine        targets for the fine MPM grid (T-018), all four moved targets
#   _exact       C3 QPs solved exactly (T-085), all four moved targets
#   and the bar beside the wall (T-079): bar_x10_wall_..., its _blind version
#   (wall not in the model), and _leave8 (visits end after 2 s; T-084).  See
#   make_wall_configs.sh for the simulator option.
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
  mk $b ${b}_nocen --opt "full_shape_centroid_weight: 0.0   # ablation"
  mk $b ${b}_noflow
  sed -i '/^full_shape_flow_field:/d' $P/${b}_noflow/elastoplastic_sc3_options.yaml
  mk $b ${b}_rigiddent --model-opt "ninth_vertex_contact_pressure: 100000   # ablation"
  K8="sim_to_control_stiffness_multiplier: 8.0   # ablation"
  mk $b ${b}_k8 --model-opt "$K8"
  for k in 1 2; do  # T-099: joints that really yield
    mk $b ${b}_k$k --model-opt "sim_to_control_stiffness_multiplier: $k.0   # ablation"
  done
  # T-100: springs instead of plastic joints, at p only or everywhere (then with
  # the dough's own stiffness; 1000 times that would be rigid)
  mk $b ${b}_elastic9 --model-opt "elastic_joints: ninth   # ablation"
  mk $b ${b}_elastic --model-opt "elastic_joints: all   # ablation" \
    --model-opt "sim_to_control_stiffness_multiplier: 1.0   # ablation"
  mk $b ${b}_8node --model-opt "$K8" --model-opt "use_ninth_vertex: false   # ablation" \
    --model-opt "ee_contacts_ninth_vertex_only: false   # ablation" \
    --model-opt "ninth_vertex_contact_pressure: 0   # ablation: no p"
  python3 - $P/${b}_8node/elastoplastic_sc3_options.yaml <<'EOF'
# shorten the weight lists: 18 instead of 22 joints, 8 instead of 9 nodes
import re, sys
s = open(sys.argv[1]).read()
def cut(key, fn):
    global s
    m = re.search(rf"(?m)^{key}: \[([^\]]*)\]", s)
    v = [x for x in re.split(r"[,\s]+", re.sub(r"#.*", "", m.group(1))) if x]
    s = s[:m.start()] + f"{key}: [" + ", ".join(fn(v)) + "]" + s[m.end():]
for p in ("g", "u", "g_eta", "u_eta"):
    cut(f"{p}_internal_slack", lambda v: v[:18])
    cut(f"{p}_internal_sigma", lambda v: v[:36])
cut("q_vector", lambda v: v[:27] + v[30:57])
for key in ("g_x", "u_x"):
    cut(key, lambda v: v[:54])
open(sys.argv[1], "w").write(s)
EOF
done
# T-018: the same parameters with targets for the fine MPM grid (_fine; simulator options as in E-299)
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  src=${t}_surf22_noc3_12_$v; dst=${src}_fine; ref=${t}_surf22_noc3_12_fine
  mk $src $dst --opt "$(opt target_mesh_file $ref)"
  cp $P/$ref/goal_params.yaml $P/$dst/goal_params.yaml
done
W="walls: [[0.28, 0.285, 0.1, 0.48, 0.31, 0.16]]   # T-079"
d=bar_x10_wall_surf22_noc3_12_$v
mk flat75x3_surf22_noc3_12_$v ${d}_blind --mesh targets/bar_x10_wall.obj
mk ${d}_blind $d --model-opt "$W" --opt "object_contacts_fixed_boxes: true   # T-079"
sed -i -E 's/^mu_per_pair_type: .*/mu_per_pair_type: [0.4165, 1, 0.78, 0.78]   # T-060, T-079/
           s/^resolve_contacts_to_lists: \[\[0, 1, 5, 0\]/resolve_contacts_to_lists: [[0, 1, 5, 4]/
           s/^( +)\[1, 1, 8, 0\]/\1[1, 1, 8, 4]/' $P/$d/elastoplastic_sc3_options.yaml
python3 examples/deform/analysis/extend_c3_weights.py $P/$d/elastoplastic_sc3_options.yaml 40
# T-084: a visit without a clear drop of the node cost ends after 8 plans (2 s) instead of 35
mk $d ${d}_leave8
sed -i -E 's/^progress_enforced_over_n_loops: 35.*/progress_enforced_over_n_loops: 8   # T-084/' $P/${d}_leave8/progress_params.yaml
# T-085: the same parameters, with C3's QPs solved exactly instead of by OSQP at 1e-4
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  mk ${t}_surf22_noc3_12_$v ${t}_surf22_noc3_12_${v}_exact --opt "c3_riccati_qp: true   # T-085"
done
