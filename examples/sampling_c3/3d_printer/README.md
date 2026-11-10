# Franka cone-on-ramp example

This example ports the 3D-printer cone and ramp assets to the Franka control
stack and uses `franka_LLM_c3_controller`. All example-specific YAML files live
in `parameters/`; there is no separate cone or shared-parameter directory.

The original printer assets are translated into the Franka world and uniformly
The ramp is welded to the
table and spans approximately
`x=[0.4165, 0.5397]`,
`y=[-0.1536, 0.2156]`, and `z=[-0.0291, 0.0754]`. The cone starts at
`[0.3551, 0.1829, 0.021]`. Its fixed goal is the upside-down pose
`[qw, qx, qy, qz, x, y, z] = [0.5, -0.5, 0.5, 0.5, 0.4778, -0.1088, 0.0781]`
inside the conical hole at the high end of the ramp.

## C3 contacts

`resolve_contacts_to_lists: [[0, 1, 3, 3]]` (7 contacts per solve), with
`mu_per_pair_type: [0.823, 0.42, 0.46, 0.375]`:

1. EE/environment: the end effector against the table and every ramp piece,
   resolved to 0 contacts (the group is kept so it can be turned on).
2. EE/cone: the end effector against the cone (a convex hexagonal pyramid).
3. Cone/table: the 3 closest of the 7 corner spheres (six base corners and the
   apex). On its side the cone rests on the apex and two base corners; on its
   base, any 3 base corners support it.
4. Cone/ramp: the 7 corner spheres against every convex ramp piece, resolved to
   3 contacts with at most one per sphere
   (`LLMC3Controller::set_one_contact_per_object_geometry_groups`). Plain
   "N closest pairs" would resolve a sphere on a seam between two coplanar
   pieces twice; in drop tests that happened in 13 of 18 resting poses.

The ramp's collision pieces are exactly convex, so Drake's convex treatment of
`declare_convex` meshes adds no volume. `ramp9.obj` (a side wall with a raised
rim) is concave up to 4.3 mm, so its collision is the two exact pieces
`ramp9_convex_0/1.obj` from
`urdf/three_d_printer/ramp/decompose_ramp.py`. Every other piece is convex
within 0.2 mm and keeps its mesh. Visuals and the LLM prompts still use
`ramp1.obj`-`ramp14.obj`.

At the goal the cone is held by its six faces against the hole's walls; no
vertex sphere touches the ramp (the nearest is 5.6 mm away), so the vertex
contacts do not hold the cone in the hole in C3's model.

Build the Franka programs with:

```bash
bazel build //examples/sampling_c3:franka_3d_printer_sim \
  //examples/sampling_c3:franka_visualizer \
  //examples/sampling_c3:franka_joint_osc_controller \
  //examples/sampling_c3:franka_osc_controller \
  //examples/sampling_c3:franka_LLM_c3_controller
```

For simulation, open `franka_LLM_sim_3d_printer.pmd` in procman and run
`init_experiment`, followed by `start_experiment_no_logs` (vision LLM) or
`start_experiment_text_llm`.

For hardware, the external tracker must publish the cone pose as
`lcmt_object_state` on `OBJECT_CONE_STATE`. Review the translated ramp pose and
all robot/workspace limits before executing `franka_LLM_hardware_3d_printer.pmd`
on a real robot.
