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
`[qw, qx, qy, qz, x, y, z] = [0.5, -0.5, 0.5, 0.5, 0.4791, -0.1028, 0.0710]`
inside the conical hole at the high end of the ramp.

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
