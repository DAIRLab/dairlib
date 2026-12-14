# C3 inspector: test C3's final rollout + mode-fixed QP

C3 (`do_final_rollout`, c3 `core/c3_with_rollout.h`) can follow its solve with a
rollout of its inputs through the relinearized LCS and a QP with the contact
mode fixed by that rollout. These pmds run C3 in receding horizon on three
tasks, with no LLM, and draw every solution of every solve.

| pmd | task | controller |
| --- | --- | --- |
| `trifinger_jack_tip.pmd` | TriFinger topples the jack over arm 1 | `trifinger_LLM_c3_controller --manual --topple_arm=1` |
| `wuji_cube_yaw30.pmd` | Wuji turns the cube 30° in hand (`cube/palm_up`) | `wuji_LLM_c3_controller --task=cube/palm_up` |
| `push_t.pmd` | Franka pushes the T 5 cm in +x | `franka_LLM_c3_controller --demo_name=push_t` |

Each pmd has the scripts `start_test_rollout` (`--do_final_rollout=true`),
`start_test_no_rollout` (`--do_final_rollout=false`) and `end_test`. Start the
`visualizer` once and leave it running. `drivers/` stand in for the LLM (no API
calls): each sends one fixed goal and its sample, and sends a new sample whenever
a C3 stage ends, so C3 keeps working on the same goal.

## Turning the rollout on

- **From the command line:** pass `--do_final_rollout=true|false` (empty keeps the YAML)
  and `--rollout_slack_cost=<c>` (one slack cost for every contact variable) to
  any of the three controllers.
- **In YAML:** set `do_final_rollout: true` and `rollout_slack_costs: [c]` (one
  entry, or one per contact variable) in the task's sampling C3 options. The
  other knobs are `rollout_active_lambda_tolerance` and
  `rollout_quaternion_indices/weight/regularizer_fraction`.

The mode-fixed QP uses the same OSQP settings as C3's QPs.

## What the visualizer shows

With `--c3_inspection_channel=C3_INSPECTION` on both the controller and the
visualizer, the Meshcat Scene tree has `/c3_inspector` with four layers. Each
layer shows the object at every knot (a translucent copy), the actor at every
knot (fingertip/end-effector spheres; the Wuji hand as a skeleton), the paths
through the knots, and one force arrow per contact and knot, drawn from the
contact point.

| layer | color | contents |
| --- | --- | --- |
| C3 solution | blue | C3's solution before the rollout replaces it |
| LCS rollout | orange | C3's inputs rolled out through the LCS |
| mode-fixed QP | green | the plan C3 returns with the rollout |
| selected step | magenta | the solution the slider selects |

Overlay any combination with the layers' checkboxes. Without the rollout, LCS
rollout and mode-fixed QP draw nothing.

Controls in the Meshcat panel:
- **`C3 inspector step` slider:** previous/next buttons, keys J and K. It steps
  through each ADMM iteration's QP, the final QP, then the C3 solution, LCS
  rollout and mode-fixed QP. The visualizer prints the step's name.
- **`freeze / resume (C3 inspector)`, key P:** stops the sim, OSC, controller and
  driver (`systems/visualization/freeze_experiment.py`), so you can step through
  the last solve while nothing moves.
- **`C3 force scale (m/N)`:** arrow length per newton.

Every Scene checkbox belongs to you: drawings are created once and afterwards
only moved or shrunk to nothing, so nothing turns a box back on or off. This
also holds for the TriFinger and Franka visualizers' own drawings.

## Contact forces

Each arrow is the net force on the contact pair's geometry B: its contact
variables times their force basis, with slack variables excluded.
- **C3's own solutions** (the ADMM QPs and the C3 solution): C3's LCS is
  linearized at the plan's start, so the basis comes from that state. The
  contact point is the start's witness point, carried with B's body to each knot.
- **The rollout and the mode-fixed QP:** both come from the rollout's
  linearization at each step.
