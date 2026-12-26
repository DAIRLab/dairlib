#!/bin/bash
# T-080: surf22 with the constants of the reduced model scaled to another
# material (oracle_study.py --material): friction x0.5 and x2 (both contacts of
# the dough), yield stress x0.5 and x2 (joints and dent).
set -e
cd "$(dirname "$0")/../../.."
mk() { python3 examples/deform/analysis/make_config.py "$@" > /dev/null; }
# T-069: the same for SC3, in closed loop (E-354).
for t in flat75x3 groove_x3; do for b in ${t}_surf22_noc3_12 ${t}_surf22_noc3_12_c3only3c_s6u10; do
  mk $b ${b}_friction05 --opt "mu_per_pair_type: [0.20825, 1, 0.39]   # T-080"
  mk $b ${b}_friction2 --opt "mu_per_pair_type: [0.833, 1, 1.56]   # T-080"
  mk $b ${b}_yield05 --model-opt "sim_yield_stress: 5e2   # T-080" \
    --model-opt "ninth_vertex_dent_yield: 1.1   # T-080" \
    --model-opt "ninth_vertex_contact_pressure: 900   # T-080"
  mk $b ${b}_yield2 --model-opt "sim_yield_stress: 2e3   # T-080" \
    --model-opt "ninth_vertex_dent_yield: 4.4   # T-080" \
    --model-opt "ninth_vertex_contact_pressure: 3600   # T-080"
done; done
# A slide rule in place of the node motion and the flow field: a push dents the dough by up to
# $d mm, the rest of its way moves the whole dough.  The rule is only used without the flow
# field, so these start from _noflow (_geomonly keeps the field: no node motion, no slide rule).
for t in flat75x3 groove_x3; do
  b=${t}_surf22_noc3_12
  for d in 2 4 8 12 16 24 32; do
    mk ${b}_noflow ${b}_slide$d --opt "full_shape_push_slide: [0.1, $(python3 -c "print($d/1000)")]   # T-080" \
      --opt "full_shape_node_motion: false   # T-080" --opt "full_shape_push_slide_adds: false   # T-080"
  done
done
