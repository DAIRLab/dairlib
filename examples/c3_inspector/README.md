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
visualizer, the Meshcat Scene tree has `/c3_inspector`. Each layer shows:
- the object at every knot, as a translucent copy;
- the actor at every knot: fingertip or end-effector spheres, and the Wuji hand
  as a skeleton;
- the paths through the knots;
- in the C3 solution, LCS rollout and mode-fixed QP layers: at every resolved
  contact point of every knot, a marker, plus an arrow in the layer's color for
  the contact force from that layer's λ, starting at the point.

| layer | color | contents |
| --- | --- | --- |
| C3 solution | blue | C3's solution before the rollout replaces it |
| LCS rollout | orange | C3's inputs rolled out through the LCS |
| mode-fixed QP | green | the plan C3 returns with the rollout |
| selected step | magenta | the solution the step slider selects (off by default) |
| recorded state | gray | during playback: the measured state of the solve shown |

Overlay any combination with the checkboxes. Force arrows are on by default in
the three overlays; the selected step and the recorded state draw no forces
(the step printout still lists the selected step's λ). Without the rollout, LCS rollout and mode-fixed QP draw nothing.
If the rollout's LCP or the mode-fixed QP fails, C3 falls back as for a failed
QP: it holds the state with the previous solve's inputs and reports the solve
as failed, and the controller ends the stage. For that solve the inspector
draws neither layer after an LCP failure, and only the LCS rollout after a
failed mode-fixed QP.

Controls in the Meshcat panel:
- **`C3 inspector step` slider:** previous/next buttons, keys J and K. It steps
  through each ADMM iteration's QP, the final QP, then the C3 solution, LCS
  rollout and mode-fixed QP. Each change prints that solution's contact
  variables (λ) and the net force of every contact, grouped by contact pair
  type, at the selected knot:

      [C3 inspector] step 2/9: ADMM QP 2, solve 298 at 28.908 s, knot all
        knot 0:
          fingertip_1 / jack:
            c0 fingertip_1 / capsule_1  lambda [0.0207 ...]  f [0.014 -0.0087 0.0098] |f| 0.0192 N
          ground / jack:
            c3 capsule_1 / ground  lambda [0.163 ...]  f [-0.0062 -0.0203 0.499] |f| 0.5 N
- **`C3 plan knot (-1: all)` slider:** previous/next buttons, keys N and M. It
  draws one knot of every plan, or all of them.
- **`C3 force scale (m/N)`:** arrow length per newton.
- **`freeze / resume (C3 inspector)`, key P:** stops the sim, OSC, controller and
  driver (`systems/visualization/freeze_experiment.py`).
- **Recording and playback:**
  - `start / stop recording (R)` records every solve between the two presses.
  - Stopping switches to playback. The `C3 recorded solve` slider steps through
    the recording, and the step and knot sliders still apply.
  - `play / pause recording (Space)` plays it at the `C3 playback speed`, a
    fraction of recorded time (0.25 by default).
  - `back to live (L)` returns to live solves.
  - Playback runs from the recording, so it also works with the experiment
    frozen.

Every Scene checkbox belongs to you: drawings are created once and afterwards
only moved or shrunk to nothing, so nothing turns a box back on or off. This
also holds for the TriFinger and Franka visualizers' own drawings.

## Contact forces

Each arrow is a contact's net force: its contact variables times their force
basis, with slack variables excluded. For anitescu, contact variable j is the
force n + μ d_j, with d = {t1, −t1, t2, −t2} for two friction directions. This
is the conversion in iC3's `GetLambdaFromContacts`, read in reverse, and n is
the contact normal. The tangents are the ones C3's LCS dynamics use:
t1 = `RotationMatrix::MakeFromOneVector(n, 0)`'s second column, t2 = t1 × n.
c3's `LCSContactDescription::force_basis` gets t2 with the wrong sign and
normalizes each ray, so it is not used for anitescu.
`Trifinger.C3InspectionReportsAdmmIteratesRolloutAndModeFixedQP` checks that
the drawn forces give the object the generalized force of C3's LCS. The force
acts on the object: the pair's body
in a model instance with a floating base (the jack, the cube, the T), otherwise
the pair's second geometry.
- **C3's own solutions** (the ADMM QPs and the C3 solution): C3's LCS is
  linearized at the plan's start, so the basis comes from that state. The
  contact point is the start's witness point, carried with the body to each
  knot.
- **The rollout and the mode-fixed QP:** both come from the rollout's
  linearization at each step.
- **The recorded state** is the plans' first knot. While repositioning, the
  controller plans from the sample, so the actor there is the sample, not the
  measured actor.
