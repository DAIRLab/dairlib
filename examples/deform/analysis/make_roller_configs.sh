#!/bin/bash
# T-090: the planners of the paper with a horizontal roller (round ends) instead of the sphere, on
# the four moved targets.
#   make_roller_configs.sh <axis length in mm> <contact pressure in Pa> [<suffix>]
# From SC3 (<target>_surf22_noc3_12_c3only3c_s6u10) and S2 (<target>_surf22_noc3_12), suffix
# _roll<mm>.  Radius 19.5 mm as the sphere, axis along world y (the groove's direction).  Only the
# tool's geometry and the measured contact pressure change.  The pressure comes from one test press
# (E-364) over the area that the planner counts (ToolContactArea), not over the full
# cross-section: the roller is longer than the block is wide.
# Run with run_sim_headless.sh --tool-roller "0.0195 <length in m> 1.5707963267948966".
set -e
cd "$(dirname "$0")/../../.."
L=$(python3 -c "print($1 / 1000)")
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  for b in ${t}_surf22_noc3_12 ${t}_surf22_noc3_12_c3only3c_s6u10; do
    python3 examples/deform/analysis/make_config.py $b ${b}_roll$1$3 \
      --model-opt "ninth_vertex_contact_pressure: $2   # T-090: test press with this tool" \
      --model-opt "ee_roller: [$L, 1.5707963267948966]   # T-090" &
  done
done
wait
