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
  in `[-0.03, 0.03]` m on the resting height. Goals on the initial support arms
  are excluded: every random goal requires changing tilt, beyond world yaw and
  XY translation. Pass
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
  the initial fingertips and span the OSC workspace, plus goal controls:
  - **Move fingertips (M)** publishes the sliders on `LLM_SAMPLE`. The
    controller moves out, along the offset segment and back in, to the sample
    (yellow spheres in the visualizer).
  - **Start C3 (S)** also sends the sliders, then holds radio channel 12 for
    0.5 s.
  - **Reset sliders (R)** restores the initial fingertips.
  - **Goal X (m)** and **Goal Y (m)** update the goal in world coordinates,
    over ±0.10 m on each axis.
  - **Match object orientation** copies the latest simulated object orientation
    into the goal. The goal keeps its selected XY and original height.
- With `--manual`, C3 starts only after a rising edge on radio channel 12 and
  once every fingertip has settled on the sample. The Xbox Y button
  (`xbox` command, `sampling_c3/xbox_script.py`) works too. After C3 exits, the
  next run needs another sample and start.

## Airborne goals at 8 cm

`trifinger_LLM_c3_air_sim.pmd` and `trifinger_LLM_pd_air_sim.pmd` keep the
original random XY goal generation, but set the jack's **model-origin world z
to 0.08 m** (not an additional 8 cm above its resting height). The simulation
still starts with the jack resting on the ground.

- `start_experiment_no_logs`: original random orientation and random XY at z=0.08.
- `start_experiment_no_logs_initial_orientation`: the same random XY generation,
  with the goal quaternion fixed to the simulated jack's initial quaternion.
- The PD file also provides `start_experiment_no_logs_spline` and
  `start_experiment_no_logs_spline_initial_orientation` for cubic spline playback.
- Matching `init_experiment*` scripts start the simulation and controllers without
  the query client. Each script stops the other variants before starting one.

The controller flags are `--goal_height=0.08` and, for the fixed-orientation
variant, `--goal_initial_orientation=true`. `--goal_seed=<n>` still repeats the
XY/orientation draw. Goals are published on `C3_FINAL_TARGET`; goal completion
checks include z. The new PMDs pass `--airborne-goals` to the query clients so
lifted intermediate poses are allowed while ground penetration is still rejected.
The existing grounded PMDs and default query behavior are unchanged.

## Logged experiments and metrics

`start_experiment_logs` (`trifinger_LLM_c3_sim.pmd`) and
`start_experiment_logs[_spline]` (`trifinger_LLM_pd_sim.pmd`) start
`start_logging` before the simulator; logs and a parameter snapshot go to
`/home/ericcui/logs/<YYYY>/<MM_DD_YY>/<NNNNNN>/`. The query client stops querying
once the jack first reaches the tight tolerance or after 15 completed
repositions (`--max-repositions`); failed or timed-out queries do not count.
The jack is the Franka jack at 2/3 scale, so block_ramp's position tolerances
are scaled by 2/3: loose 3.33 cm / 0.4 rad, tight 1.33 cm / 0.1 rad (3D
position). Extract metrics with

    python3 examples/sampling_c3/extract_llm_metrics.py <log folder>

## Sampling C3 baseline (no LLM)

`trifinger_LLM_c3_controller --task=jack --sampling` (`trifinger_sampling_c3_sim.pmd`)
replaces the LLM with sampling_c3's sampling-based selection
(`trifinger_sampling.{h,cc}`). New 9D samples are drawn per fingertip with
sampling_c3's mesh-normal strategy on a dense triangle mesh of the jack (built
from its capsule collision geometry) and projected along the face normal
until the fingertip surface is 5 mm from the jack. Candidates outside the
finger's workspace, too close to another tip, or with a stalk collision along
the staggered reposition schedule are filtered before scoring. Candidates (current tips, current
target, new samples) are scored by solving C3 from each, in parallel on a
background thread, with `progress_params`' cost type, travel cost and
hysteresis; the subgoal is sampling_c3's lookahead toward the final goal. The
chosen sample is published on `SAMPLING_C3_REPOSITION_TARGET` and drawn by the
visualizer.

