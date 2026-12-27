#!/bin/bash
# T-073: the planners of the paper with another tip radius, on the four moved targets.
#   make_tool_configs.sh <radius in mm> [<contact pressure in Pa> <suffix>]
# From SC3 (<target>_surf22_noc3_12_c3only3c_s6u10) and S2 (<target>_surf22_noc3_12), suffix _r<mm>.
# Only what the geometry of the tip fixes changes: its radius, and the height at which
# samples beside the dough start (1.5 mm above the table, as with the 19.5 mm tip), and the lower
# workspace limit, by as much as the radius (T-087: samples less than 20 mm above that limit are
# rejected, so with the old limit no start beside the dough was ever sampled in E-350, E-351 and E-353).  The dent force
# follows from the contact pressure and the radius.  The pressure comes from one test press with the
# tip, as for the 19.5 mm tip (2.2 N plateau / cross-section = 1.8 kPa).  With the 15 mm tip the plateau
# is 2.0 N (E-352: 2.2 N at the bottom, 1.8 N when held), so 2.8 kPa:  make_tool_configs.sh 15 2800 p
# Without the second argument the old pressure stays (E-350).
# Run with run_sim_headless.sh --tool-radius <radius in m>.
set -e
cd "$(dirname "$0")/../../.."
R=$(python3 -c "print($1 / 1000)"); H=$(python3 -c "print(round($1 / 1000 + 0.0015, 5))")
Z=$(python3 -c "print(round(0.1 + $1 / 1000 - 0.0195, 5))")
W="workspace_limits: [[1, 0, 0, 0.15, 0.65],
                   [0, 1, 0, 0.0, 0.5],
                   [0, 0, 1, $Z, 0.32]]   # T-087"
P=()
[ -n "$2" ] && P=(--model-opt "ninth_vertex_contact_pressure: $2   # T-073: test press with this tip")
for t in flat75x3 groove_x3 cross_y3 bowl_xy25; do
  for b in ${t}_surf22_noc3_12 ${t}_surf22_noc3_12_c3only3c_s6u10; do
    python3 examples/deform/analysis/make_config.py $b ${b}_r$1$3 "${P[@]}" \
      --model-opt "ee_radius: $R   # T-073" --opt "surface_side_height: $H   # T-073" --opt "$W"
  done
done
