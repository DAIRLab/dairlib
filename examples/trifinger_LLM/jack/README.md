# Jack reorientation

See the [shared README](../README.md) for build/run commands and controller details.

This directory owns the jack task's parameters, model prompts and procman files
(`trifinger_LLM_c3_sim.pmd`, `trifinger_LLM_pd_sim.pmd`). Run commands from the
repository root. It has no Optuna entry points.

- Object: `sampling_c3/jacktoy`'s jack models scaled to 2/3 size (capsule
  radius 0.0167 m, length 0.0833 m). The simulation and visualizer load
  `urdf/jack.sdf` (0.05 kg); C3 loads `urdf/jack_for_lcs.sdf`
  (sampling_c3's `jack_control.sdf`), whose capsule-end spheres provide ground
  contacts, with `base_names: [capsule_1]`. C3's model has 2x the
  simulated jack's mass and inertia (0.1 kg). With the real jack's mass, C3's LCS scaling
  inflated the complementarity rows about 20x (the jack's rotational inertia
  is tiny), and OSQP reported many C3 QPs infeasible or hit its iteration limit.
- Start: `kQuatAllUp` from `sampling_c3/goal_generator.h`, resting on three
  capsule ends at `[0, 0, 0.0407]`, with its upper arms pointing at the three
  fingers. Fingertips start at `[0,.12,.08]`, `[.104,-.06,.08]`,
  `[-.104,-.06,.08]`.
- Goal: `goal_mode: 0` (kRandom). Each C3/PD controller launch draws one of
  the eight stable jack orientations, plus a random world yaw, at a random XY
  in `[-0.03, 0.03]` m on the resting height. As in the goal generator, a goal
  on the starting support arms is yawed at least 90 degrees away. Pass
  `--goal_seed=<n>` to the controller to repeat a goal. The goal is printed and
  published on `C3_FINAL_TARGET`, where the query client reads it.
- Contacts: jacktoy's pairs (each fingertip against all three capsules, the six
  capsule ends against the ground), resolved each solve to each fingertip's
  closest capsule and the three ground-closest ends
  (`resolve_contacts_to_lists: [[1, 1, 1, 3]]`, 6 contacts, 24 rays). With all
  three capsules per fingertip, every C3 QP was primal infeasible.
- C3 costs follow the iC3 trifinger pivot example's structure (fingertip weight
  100, orientation weight 300000), with the shared trifinger QP settings in
  `../parameters/`. Lower orientation weights (<= 200000) left the jack unmoved.

## Manual start without the LLM

`trifinger_manual_c3_sim.pmd` runs the same simulation and C3 controller with
`trifinger_manual_start` in place of `query_LLM` (no API calls).

- `trifinger_LLM_c3_controller --task=jack --manual` picks one of the three
  single topples of the starting stance as the final goal (`--goal_seed` repeats
  it). The jack rolls over the edge between two of its three ground ends, whose
  hemispheres stay in place, onto the far end of its third arm. The goal stays
  at the resting height and is printed and drawn as the solid final-goal triad.
- `trifinger_manual_start` prints its Meshcat URL (the next free port, usually
  7001). It has nine sliders for the fingertip sample positions, which start at
  the initial fingertips and span the OSC workspace, and three buttons:
  - **Move fingertips (M)** publishes the sliders on `LLM_SAMPLE`. The
    controller withdraws to the bisector waypoints, then approaches the sample
    (yellow spheres in the visualizer).
  - **Start C3 (S)** also sends the sliders, then holds radio channel 12 for
    0.5 s.
  - **Reset sliders (R)** restores the initial fingertips.
- With `--manual`, C3 starts only after a rising edge on radio channel 12 and
  once every fingertip has settled on the sample. The Xbox Y button
  (`xbox` command, `sampling_c3/xbox_script.py`) works too. After C3 exits, the
  next run needs another sample and start.
