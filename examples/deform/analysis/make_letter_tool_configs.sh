#!/bin/bash
# T-112: the letters of the 28 cm bar with a 15 mm tip (E-410, E-415; finals E-416 and, for S2, E-417); same changes as
# make_tool_configs.sh 15 2800 w.  Run from the dairlib root, and the runs with --tool-radius 0.015.
set -e
W="workspace_limits: [[1, 0, 0, 0.15, 0.65],
                   [0, 1, 0, 0.0, 0.5],
                   [0, 0, 1, 0.0955, 0.32]]   # T-087"
for l in C S J U S150 L V; do
  for b in bar28${l}_surf22_noc3_12_c3only3c_s6u10_n36 bar28${l}_surf22_noc3_12_n36; do   # SC3, S2
  python3 examples/deform/analysis/make_config.py ${b}_fine ${b}_r15w_fine \
    --model-opt "ninth_vertex_contact_pressure: 2800   # T-073: test press with this tip" \
    --model-opt "ee_radius: 0.015   # T-073" --opt "surface_side_height: 0.0165   # T-073" --opt "$W"
  done
done
