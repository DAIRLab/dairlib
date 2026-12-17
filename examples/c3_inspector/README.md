# C3 inspector: test C3's final rollout + mode-fixed QP

C3 (`do_final_rollout`, c3 `core/c3_with_rollout.h`) can follow its solve with a
rollout of its inputs through the relinearized LCS and a QP with the contact
mode fixed by that rollout. These pmds run C3 in receding horizon on three
tasks, with no LLM, and draw every solution of every solve.

| pmd | task | controller |
| --- | --- | --- |
| `trifinger_jack_tip.pmd` | TriFinger topples the jack over arm 1 | `trifinger_LLM_c3_controller --manual --topple_arm=1` |
| `wuji_cube_yaw30.pmd` | Wuji turns the cube 45° in hand (`cube/palm_up`) | `wuji_LLM_c3_controller --task=cube/palm_up` |
| `wuji_cube_push_up.pmd` | Wuji pushes the cube from mid-palm (y 70 mm, `wuji_cube_push_up_start.yaml`) back up to the task's saved default pose (`cube_pose_default.yaml`) | `wuji_LLM_c3_controller --task=cube/palm_up` |
| `push_t.pmd` | Franka pushes the T 5 cm in +x | `franka_LLM_c3_controller --demo_name=push_t` |

Each pmd has the scripts `start_test_rollout` (`--do_final_rollout=true`),
`start_test_no_rollout` (`--do_final_rollout=false`) and `end_test`. Start the
`visualizer` once and leave it running. The Wuji pmds can also choose where the cube starts:
with only the `visualizer` running, move its `cube x (mm)`, `cube y (mm)` and
`cube roll/pitch/yaw (deg)` sliders (`wuji_visualizer --cube_pose_edit`). The
visualizer draws the cube at that x, y and orientation (the start orientation
turned about the world axes) with its height locked to where it touches the
palm plus 0.5 mm (`CubePlacer`, `wuji_cube_placement.h`), and 0.2 s after the
sliders stop it moves the fingers to the posture nearest the start posture
that clears the cube (IK on a worker thread). A pose not over the palm is not
drawn (the visualizer prints it). The Meshcat button `save cube pose as default` writes the sliders to the
task's `parameters/cube_pose_default.yaml` (`--cube_pose_default_file`); the
visualizer starts with the sliders there (so the next sim starts there too),
and `reset cube pose to default` puts the sliders back on it. Delete the file
to go back to the task's start. Then run `start_test_no_rollout` (or any
script that starts `wuji_sim`): `wuji_sim --start_pose_from_visualizer` takes
that cube pose and finger posture as its start (the visualizer offers it at
10 Hz while the sliders are off the task's start; the sim waits up to 0.5 s
for it and otherwise starts as usual) and tells the controllers, which start
from it. The sliders also work while the sim runs: each change moves the
sim's cube at once (simulated time holds while you drag; the fingers move
clear 0.2 s after the sliders stop), and the next sim starts there too.
`start_test_rollout` blows the sim up on this task with or without a moved
cube (the known rollout divergence); `start_test_no_rollout` works. The driver turns the
cube's pose 45° about the world z axis from wherever it is when the driver starts (after it settles, so the goal follows the sliders), and its first
sample is the measured posture (`--first_sample=measured`).
`drivers/` stand in for the LLM (no API
calls): each sends one fixed goal and its sample, and sends a new sample whenever
a C3 stage ends, so C3 keeps working on the same goal.

## Turning the rollout on

- **From the command line:** pass `--do_final_rollout=true|false` (empty keeps the YAML)
  to any of the three controllers. `--rollout_lambda_slack_cost=<c>` and
  `--rollout_eta_slack_cost=<c>` override the mode constraints' lambda-slack and
  eta-slack costs (one value for every contact variable).
- **In YAML:** set `do_final_rollout: true`, `rollout_lambda_slack_costs: [c]`
  (lambda-slack ε_λ) and `rollout_eta_slack_costs: [c]` (eta-slack ε_η), each
  one entry or one per contact variable, in the task's sampling C3 options. The
  repo's YAMLs use 1e8 and 1e4: the lambda-slack is priced far higher, so the QP
  doesn't use lambda values the rollout's contact mode forbids. The other knobs
  are `rollout_active_lambda_tolerance` and
  `rollout_quaternion_indices/weight/regularizer_fraction`.

The mode-fixed QP uses the same OSQP settings as C3's QPs.

## What the visualizer shows

With `--c3_inspection_channel=C3_INSPECTION` on both the controller and the
visualizer, the Meshcat Scene tree has `/c3_inspector`. Each layer shows:
- the object at every knot, as a translucent outline (its bounding box's edges, as thin cylinders);
- the actor at every knot: fingertip or end-effector spheres; the Wuji hand
  as its links, translucent in the layer's color (decimated visual meshes,
  `<mesh>_inspector.obj` from `examples/wuji/helpers/make_inspector_meshes.py`);
- the paths through the knots;
- in the C3 solution, LCS rollout and mode-fixed QP layers: at every resolved
  contact point of every knot, a marker, plus an arrow in the layer's color for
  the contact force from that layer's λ on the object, ending at the point (so
  it pushes in from outside the object). Contacts sit between the hand and
  the object: with the Wuji visualizer, fade the hand with the `wuji α` slider
  to see them (its default force scale is 0.4 m/N).

| layer | color | contents |
| --- | --- | --- |
| C3 solution | blue | C3's solution before the rollout replaces it; off by default |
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
