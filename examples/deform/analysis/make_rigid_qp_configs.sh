#!/bin/bash
# T-109: why does the rigid support body carve less (E-403, E-406)?  Its QPs are solved exactly.
# OSQP with the stiff joint network stops far from the solution and returns smaller forces, as a
# force cost would (replay of 15 groove states: horizontal force 5.8 N in the mean, exact 10.4 N,
# rigid body 9.8 N; with r = 0.3 instead of 0.01, 6.5 N).
#   <set>_rigid_r03  exact QPs and the force cost r = 0.3 (E-412)
#   <set>_exact      joint network with exact QPs, r = 0.01 (E-413)
# Run from the dairlib root.
for t in groove_x3 cross_y3 bar20L bar20U bar16L; do
  b=${t}_surf22_noc3_12_c3only3c_s6u10_n36
  python3 examples/deform/analysis/make_config.py ${b}_rigid ${b}_rigid_r03 --opt "r_vector: [0.3, 0.3, 0.3]   # T-109"
done
for t in groove_x3 cross_y3; do
  b=${t}_surf22_noc3_12_c3only3c_s6u10_n36
  python3 examples/deform/analysis/make_config.py $b ${b}_exact --opt "c3_riccati_qp: true" --opt "constant_smooth_dynamics: true"
done
# <set>_rigid_r03_10hz  the same with 10 plans per second (E-414, --lockstep 0.1); waits in the same seconds
for t in groove_x3 cross_y3 bar20L bar20U bar16L; do
  b=${t}_surf22_noc3_12_c3only3c_s6u10_n36_rigid_r03
  python3 examples/deform/analysis/make_config.py $b ${b}_10hz
  cp examples/deform/parameters/${t}_surf22_noc3_12_c3only3c_s6u10_n36_rigid_10hz/progress_params.yaml examples/deform/parameters/${b}_10hz/progress_params.yaml
done
