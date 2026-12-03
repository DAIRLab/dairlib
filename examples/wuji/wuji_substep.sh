#!/usr/bin/env bash
# wuji_substep.sh <sim|osc|c3|vis> <yaw deg> [layout] [extra flags for that binary]
# One process of the 15-deg substep test (test/fingertip_c3/substeps.sh), for
# wuji_substep_sim.pmd: the cube starts at <yaw deg> (0, 15, ..., 165) in the
# shelf grasp fitted to it, calibration/right_shelf_grasp_<layout>_yaw<deg>.json
# (layout: user (default; hand-set in wuji_grasp_edit.pmd), rest (fit_rest_grasp.py: cube half on the palm, half on the
# finger first links, fingertips on its sides), pinwheel, contact (fit_contact_grasp.py), lm, or "" for the plain
# shelf_yaw<deg> fits), and joint-space C3 turns it GOAL_DEG further (one
# stage, no regrasps; prints SUCCESS within 5.73 deg). Same flags as the
# substep harness, on the default LCM URL. C3's finger contacts: first link +
# fingertip (thumb: middle + tip); OSQP: parameters/osqp_options_joint_c3.yaml.
# Parameters: C3 from
# parameters/sampling_c3plus_options.yaml (sampling_c3_controller_params.yaml's
# sampling_c3_options_file), the joint PD from parameters/osc_params.yaml
# (joint_pd_kp, joint_pd_kd, joint_pd_damping_limit). Meshcat: the sim (true contacts,
# green force arrows) at localhost:7000; vis (wuji_visualizer) at
# localhost:7002 draws C3's view: the goal cube (blue), the planned cube and
# hand at the plan's last knot (orange), and the cube's angular velocity,
# planned (orange arrow) and measured (green arrow), 1 cm per rad/s.
set -eu
ROLE=$1; YAW=$2; LAYOUT=${3-user}; shift $(( $# < 3 ? $# : 3 ))
GOAL_DEG=15
GRASP=shelf${LAYOUT:+_$LAYOUT}_yaw$YAW
cd "$(dirname "$(readlink -f "$0")")/../.."
B=bazel-bin/examples/wuji
FILE=examples/wuji/calibration/right_shelf_grasp${LAYOUT:+_$LAYOUT}_yaw$YAW.json
[ -f "$FILE" ] || { echo "no grasp file $FILE" >&2; exit 1; }
case $ROLE in
  sim)
    exec $B/wuji_sim --hand=right --yaw_mpc --tip_standoff=0.005 --object=cube \
      --publish_rate=1000 --grasp=$GRASP --cube_drop_height=0.002 \
      --cube_yaw_degrees=$YAW --realtime_rate=1 --meshcat --meshcat_port=7000 "$@" ;;
  osc)
    exec $B/wuji_osc_controller --hand=right --yaw_mpc --force_tracking=false \
      --grasp=$GRASP --torque_feedforward --joint_pd "$@" ;;
  c3)
    exec $B/wuji_fingertip_c3_controller --hand=right --yaw_mpc \
      --yaw_degrees=$GOAL_DEG --tip_standoff=0.005 --object=cube \
      --model=joint --joint_contacts=spheres \
      --lcs_palm=tiles --lookahead_angle=0.26 --position_feedback=1 \
      --contact_gap=0.001 --plan_clock=measurement --initial_reposition=none \
      --joint_contact_links=proximal_abd,distal --joint_thumb_contact_links=middle,distal \
      --osqp_settings_file=examples/wuji/parameters/osqp_options_joint_c3.yaml \
      --grasp=$GRASP "$@" ;;
  vis)
    exec $B/wuji_visualizer --hand=right --meshcat_port=7002 --show_tip_boxes=none "$@" ;;
  *) echo "usage: $0 <sim|osc|c3|vis> <yaw deg> [layout]" >&2; exit 1 ;;
esac
