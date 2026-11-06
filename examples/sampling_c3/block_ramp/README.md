# Franka cube-up-a-ramp example

This example follows the `3d_printer` setup with a different ramp and object:
an 8 cm cube starts on the table beside a fixed three-step ramp and must be
pushed onto the ramp's top platform, finishing yawed 180 degrees from its
initial orientation. It uses `franka_LLM_c3_controller` (or
`franka_LLM_pd_controller`) with `--demo_name=block_ramp`. All example-specific
YAML files live in `parameters/`; the models live in `urdf/`.

## Geometry

- Ramp (`urdf/ramp.obj`, `urdf/ramp.sdf`): 0.54 m long, 0.10 m wide, three
  15-degree inclines (run 0.08 m, rise 0.0214 m), each followed by a 0.10 m
  landing. Collision uses the exact convex decomposition
  `ramp_convex_0..5.obj`, one prism per profile segment. The ramp is welded at
  the pose in `parameters/ramp_pose.yaml`: yawed -90 degrees, so it runs uphill
  along world -y, spanning `x=[0.43, 0.53]`, `y=[-0.27, 0.27]`. The top
  platform covers `y=[-0.27, -0.17]` at `z=0.0353`.
- Cube (`urdf/cube/`): `cube.sdf` (simulation and visualizer, 0.1 kg) and
  `cube_controller.sdf` (C3, 1.0 kg like `cone_controller.sdf`). Both use a box
  plus eight corner spheres tangent to the faces. The simulation model has a
  red marker on its +x face and a green one on its +y face, so the 180-degree
  yaw is visible.
- Start: `[qw, qx, qy, qz, x, y, z] = [1, 0, 0, 0, 0.355, 0.20, 0.011]`,
  beside the ramp's low end.
- Goal (`goal_mode: 2`): `[0, 0, 0, 1, 0.48, -0.22, 0.0753]`, centered on the
  top platform.

## Friction

| Pair | Coefficient |
| --- | --- |
| cube / ramp | 0.2 |
| cube / table | 0.2 |
| end effector / cube | 0.3 |

Drake combines per-geometry friction as `2*mu1*mu2/(mu1+mu2)`. The end effector
keeps `mu=1`, the cube uses `3/17`, and the ramp uses `3/13`. The shared
`ground.urdf` also has `mu=1`, so `AddBlockRampToFrankaPlant` replaces the
table's friction with `ground_friction: 3/13` from `ramp_pose.yaml` (simulation
only). C3 uses `mu_per_pair_type: [0.375, 0.3, 0.2, 0.2]`, ordered
EE/environment, EE/cube, cube/table, cube/ramp.

Because `tan(15 deg) = 0.27 > 0.2`, an unpushed cube slides back down an
incline; it only rests on the landings.

## Running

```bash
bazel build //examples/sampling_c3:franka_sim \
  //examples/sampling_c3:franka_visualizer \
  //examples/sampling_c3:franka_joint_osc_controller \
  //examples/sampling_c3:franka_osc_controller \
  //examples/sampling_c3:franka_LLM_c3_controller \
  //examples/sampling_c3:franka_LLM_pd_controller
```

For simulation, open `franka_LLM_sim_block_ramp.pmd` (C3) or
`franka_LLM_pd_sim_block_ramp.pmd` (PD) in procman and run `init_experiment`,
followed by `start_experiment_no_logs` (vision LLM) or
`start_experiment_text_llm`.

For hardware, the external tracker must publish the cube pose as
`lcmt_object_state` on `OBJECT_CUBE_STATE`. Review the ramp pose and all
robot/workspace limits before running `franka_LLM_hardware_block_ramp.pmd` on a
real robot.
