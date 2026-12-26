#!/bin/bash
# T-073: the planners of the paper with another tip radius, on the four moved targets.
#   make_tool_configs.sh <radius in mm>
# From SC3 (<target>_surf22_noc3_12_c3only3c_s6u10) and S2 (<target>_surf22_noc3_12), suffix _r<mm>.
# Only what the geometry of the tip fixes changes: its radius, and the height at which
# samples beside the dough start (1.5 mm above the table, as with the 19.5 mm tip).  The dent force
# follows from the contact pressure and the radius.  Nothing is tuned for the new tip.
# Run with run_sim_headless.sh --tool-radius <radius in m>.
set -e
cd "$(dirname "$0")/../../.."
R=$(python3 -c "print($1 / 1000)"); H=$(python3 -c "print(round($1 / 1000 + 0.0015, 5))")
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  for b in ${t}_surf22_noc3_12 ${t}_surf22_noc3_12_c3only3c_s6u10; do
    python3 examples/deform/analysis/make_config.py $b ${b}_r$1 \
      --model-opt "ee_radius: $R   # T-073" --opt "surface_side_height: $H   # T-073"
  done
done
