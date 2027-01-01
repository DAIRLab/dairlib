#!/bin/bash
# T-107: flat bars to be bent into an L or a U.  Each configuration of the slab target
# with another target mesh and its node targets; nothing else changes.
# Run from the dairlib root.
for v in _surf22_noc3_12_c3only3c_s6u10{,_k1,_rigiddent} _surf22_noc3_12; do
  for b in bar20L:bar20_L bar20U:bar20_U bar16L:bar16_L; do
    python3 examples/deform/analysis/make_config.py flat75x3$v ${b%%:*}$v \
      --mesh targets/${b##*:}.obj
  done
done
# More bends: a Z (left, then right), a C (one even turn of 180 degrees) and a V (120 degrees)
for v in _surf22_noc3_12_c3only3c_s6u10 _surf22_noc3_12; do
  for b in Z C V; do
    python3 examples/deform/analysis/make_config.py flat75x3$v bar20$b$v --mesh targets/bar20_$b.obj
  done
done
# T-112: letters: a J (180 degrees at one end), an S (150 left, 150 right) and a C (one even turn of 230 degrees)
for v in _surf22_noc3_12_c3only3c_s6u10_n36 _surf22_noc3_12_n36; do
  for b in J S C230; do
    python3 examples/deform/analysis/make_config.py flat75x3$v bar20$b$v --mesh targets/bar20_$b.obj
  done
done
# T-112: skinnier letters from a 28 cm bar, for the fine MPM grid (_fine; domain_bits 7, cell_side_length 0.008).
# The bar lies along y: along x, its near end is too close to the robot for start locations beside it (E-407)
T="python3 examples/deform/analysis/target_meshes.py bent --bar 0.28 0.028 0.0275 --center-xy 0.42 0.25 --along-y"
$T --places 0 --angles 250 --arc 0.28 --out examples/deform/targets/bar28_C_fine.obj
$T --places -0.07 0.07 --angles 200 -200 --arc 0.125 --out examples/deform/targets/bar28_S_fine.obj
$T --places -0.065 --angles 180 --arc 0.12 --out examples/deform/targets/bar28_J_fine.obj
$T --places -0.05 0.05 --angles 90 90 --arc 0.075 --out examples/deform/targets/bar28_U_fine.obj
for v in _surf22_noc3_12_c3only3c_s6u10_n36 _surf22_noc3_12_n36; do
  for b in C S J U; do
    python3 examples/deform/analysis/make_config.py flat75x3$v bar28$b${v}_fine --mesh targets/bar28_${b}_fine.obj
  done
done
# T-112, second set: a gentler S (150 degrees each way), N, L and V from the same 28 cm bar (E-409)
$T --places -0.07 0.07 --angles 150 -150 --arc 0.125 --out examples/deform/targets/bar28_S150_fine.obj
$T --places -0.05 0.05 --angles -130 130 --arc 0.05 --out examples/deform/targets/bar28_N_fine.obj
$T --places -0.03 --angles 90 --arc 0.05 --out examples/deform/targets/bar28_L_fine.obj
$T --places 0 --angles 120 --arc 0.05 --out examples/deform/targets/bar28_V_fine.obj
for v in _surf22_noc3_12_c3only3c_s6u10_n36 _surf22_noc3_12_n36; do
  for b in S150 N L V; do
    python3 examples/deform/analysis/make_config.py flat75x3$v bar28$b${v}_fine --mesh targets/bar28_${b}_fine.obj
  done
done
# T-112: the same letters with a 15 mm tip (E-410); the changes are those of make_tool_configs.sh 15 2800 w.
# Run with --tool-radius 0.015
for b in C S J U; do
  python3 examples/deform/analysis/make_config.py bar28${b}_surf22_noc3_12_c3only3c_s6u10_n36_fine \
    bar28${b}_surf22_noc3_12_c3only3c_s6u10_n36_r15w_fine \
    --model-opt "ninth_vertex_contact_pressure: 2800   # T-073: test press with this tip" \
    --model-opt "ee_radius: 0.015   # T-073" --opt "surface_side_height: 0.0165   # T-073" \
    --opt "workspace_limits: [[1, 0, 0, 0.15, 0.65],
                   [0, 1, 0, 0.0, 0.5],
                   [0, 0, 1, 0.0955, 0.32]]   # T-087"
done
