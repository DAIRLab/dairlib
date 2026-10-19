T_in_hole uses planar pushing to insert the long stem of a T-shaped peg into
a welded slot. The hole opens toward world +X, away from the Franka base, at
`x = 0.30`, centered on `y = 0`.

The supplied OBJ coordinates are in centimeters. `urdf/T_peg.obj` is a copy of
the peg supplied as `urdf/t_shape.obj`; generated assets in `urdf/T_peg/` and
`urdf/T_hole/` are in meters. The original `urdf/T_peg.sdf` is not used.
The rewrite script's exact box decomposition preserves the narrow slot instead
of rounding it during approximate convex decomposition.

`parameters/hole_pose.yaml` is the source of truth for the welded hole pose in
the simulator, visualizer, both LLM controllers, and query geometry checks.
Its model origin is `[0.20, 0, -0.009]`, rotated by yaw `-pi/2`. The local +Y
opening therefore lies at world x=0.30 and faces +X. The slot runs to x=0.14,
with side walls at y=+/-0.0202.

The moving peg starts at `[0.50, 0.15, -0.009]` with yaw `pi/4`. Its fixed goal
is `[0.27, 0, -0.009]` with identity orientation. At that pose its long local -X
stem fills x=0.14 through 0.30; its crossbar stays outside at x=0.30 through
0.34. The stem is 0.04 m wide and the slot is 0.0404 m wide. This gives 0.2 mm
of nominal side clearance and requires precise alignment before insertion.

Only the peg is a moving object or goal. The hole is welded scenery and has no
object-state channel. Contact groups are ordered as EE/ground, EE/peg, EE/hole,
peg/ground, peg/hole, with selected contact budgets `[1, 1, 1, 3, 2]`.
Workspace bounds and progress settings follow `anything`; C3 tuning starts
from that example. State and contact vectors are sized for one moving object
and the fixed hole.
The C3 controller SDF intentionally models the peg as 1 kg; the simulation
uses its separate generated mass and inertia.
C3 constrains EE height and vertical velocity inside the optimization as well
as in its output.
The final C3+ contact penalty uses lambda indices 4..7 for EE/peg; indices 0..3
belong to the additional EE/ground contact. The controller loads the configured
`osqp_settings_file` rather than the generic 200-iteration solver defaults.
Both controller variants keep the end-effector center at z=0.002 during C3
mode, with zero vertical velocity. Repositioning can rise above the obstacles.

Build the launch targets from the repository root:

```bash
bazel build //examples/sampling_c3:franka_sim //examples/sampling_c3:franka_visualizer //examples/sampling_c3:franka_LLM_c3_controller //examples/sampling_c3:franka_LLM_pd_controller //examples/sampling_c3:franka_osc_controller //examples/sampling_c3:franka_joint_osc_controller
```

Load `franka_LLM_sim_T_in_hole.pmd` for C3 or
`franka_LLM_pd_sim_T_in_hole.pmd` for PD in Procman. Both provide initialization,
experiment, shutdown, visualizer, and query commands. The PD launch disables
OSC force tracking and saves the trajectory JSON in this demo folder.

Both query scripts infer the planar T_in_hole prompt type from
`--demo-name=T_in_hole`. Their base prompts establish peg/fixture geometry;
updates retain context until the normal 260,000-token reset. Responses contain
one sample and one peg subgoal. PD additionally requires 100 states at 0.05 s,
starting at the sample after separate repositioning, with playback through
5.00 s.

Regenerate both models without overwriting the task parameters:

```bash
python3 examples/sampling_c3/multiyaml_rewrite.py --controller-params-file examples/sampling_c3/T_in_hole/parameters/sampling_c3_controller_params.yaml --geometry-only --geometry-models T_peg T_hole --mesh-scale 0.01 --exact-box-decomposition --recreate-sdf
```

Check C3 planning and the OSC trajectory receivers without starting LCM:

```bash
bazel test //examples/sampling_c3/test:t_in_hole_c3_diagnostics --test_output=errors
```

The regression first uses sample `[0.6083, 0.1878, 0.002]` and peg subgoal
`[0.47, 0.12, -0.009]` with identity orientation. It checks for horizontal
motion, constant optimized height and zero vertical velocity, and verifies
that OSC receives the planned position, velocity, and force. It also checks
positive and negative X and Y pushes from the corresponding pushing sides,
including zero orientation error. The diagnostic
binary also accepts `--sample_x`, `--sample_y`, `--goal_x`, `--goal_y`, and
`--goal_yaw` for other cases. Use `--verify=false` to inspect intentionally
stationary goals.
