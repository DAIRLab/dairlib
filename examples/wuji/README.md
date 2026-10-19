Wuji hand2_1 in-hand cube yaw reorientation, with selectable left/right hand (default right) and five independently controlled fingertips: thumb, index, middle, ring, pinky.

Build from the repository root:

```sh
bazel build //examples/wuji:all
```

Open `examples/wuji/wuji_LLM_sim.pmd` in procman and run `init_experiment` or `start_experiment_text_llm`. Its process groups and staged startup follow the sampling_c3 procman files. The left-hand launch file is `wuji_LLM_sim_left.pmd`. The query process uses the same API-key/model options as `examples/sampling_c3/query_LLM.py`; configure its command or environment as for the other LLM examples. To run processes individually:

```sh
bazel-bin/examples/wuji/wuji_sim --hand=right
bazel-bin/examples/wuji/wuji_visualizer --hand=right
bazel-bin/examples/wuji/wuji_osc_controller --hand=right
bazel-bin/examples/wuji/wuji_LLM_c3_controller --hand=right
bazel-bin/examples/wuji/query_wuji --hand=right
```

Use the same `--hand` and LCM URL in every process. The visualizer prints its Meshcat URL. `wuji_sim --meshcat` also embeds a visualizer. `wuji_osc_controller --force_tracking` adds a C3 Cartesian force tracking task; position tracking is always active. This is an inverse-dynamics QP with five translation tasks, a joint-posture task, URDF torque/position/velocity limits, acceleration bounds, and non-tip link/cube distance barriers.

The simulator, visualizer, OSC, and LLM C3 controller are native C++ executables, following the sampling_c3 and Trifinger examples. Only the LLM query and its geometric proposal checks run in Python. The simulator publishes standard `lcmt_robot_output` hand states and `lcmt_object_state` cube states; OSC commands use `lcmt_robot_input`. `WUJI_OSC_DEBUG` carries `lcmt_osc_output` with five named fingertip tracking records and one twenty-joint posture record, including measured and desired position/velocity, errors, commanded/solved acceleration, costs, and QP solution data.

The hand mount is welded at world translation zero. The per-hand calibrated mount rotation levels the broad URDF palm collision face toward +Z, with fingers extending toward +Y. The mount translation remains zero. Initial joints are curled while keeping the mounting housings clear of the cube. The cube begins with a full face resting on the palm; the fixed target preserves its position and commands quaternion WXYZ `[0,0,0,1]`, a +180-degree world-yaw change. Its colored faces distinguish this goal from the initial orientation.

The 50 mm cube rests with its center at `palm_top + 0.025 m`; the initial simulation pose is 50 micrometers above the palm to settle into contact. The reduced model has five XYZ-translating 8 mm fingertip spheres, a floating cube, and the fixed URDF wrist/palm collision hull. Contact groups are five tip/cube pairs and four selected cube/palm support patches. The full simulation retains the URDF link meshes and adds the same spherical tip patches. Simulation uses the URDF wrist collision mesh directly. C3 copies its shape, scale, collision pose, and welded world pose, using the same convex hull as Drake rigid contact; no extra support slab is added. Overlapping wrist/MCP housings in the source URDF are filtered as connected hardware.

On entering repositioning, OSC opens all fingers to the joint-limit-feasible posture nearest an extended palm-plane posture. After all joints settle, it plans one simultaneous fingertip approach from that measured posture. All approach knots pass bounded full-hand IK, tip/cube and tip/tip checks, non-tip mesh/cube clearance checks, and full-hand self-collision checks. OSC rechecks joint configurations against the measured cube between knots and penalizes measured distance-barrier violations without relaxing hardware limits. The `reposition_ready` input prevents C3 mode until the final reference waypoint and all five measured targets are reached within 0.2 mm. Invalid or unreachable proposals are rejected and retried by the query pipeline. Every subgoal is also checked for a horizontal cube face, support height, and a center at least 5 mm inside the actual horizontal palm support polygon, so releasing all fingers does not depend on a grasp for support.

The parameter files use the same schema, grouping, flow arrays, and gain matrices as `examples/sampling_c3/3d_printer/parameters`. See [the parameter audit](parameters/README.md) for the comparison and Wuji-specific values. OSC reads its actual Cartesian gains, joint gains, regularization, force weights, motion limits, and solver options from these files. Initial joints and cube pose are configured in `parameters/sim_params.yaml`. Stale feedback is dropped; command loss holds the measured posture.

Per-hand kinematics JSON files contain the hardware joint limits, opening posture, calibration samples, and workspace bounds derived from deterministic FK samples. These rectangular bounds are screening constraints, not a claim that their entire Cartesian product is reachable. Bounded IK is the final feasibility check for every LLM sample and every issued C3 reference. Rejected C3 references hold the last feasible target. The low-level QP also imposes hardware limits on the actual hand. This retains full joint feasibility while using the requested sphere-based planning model.

The shared controller defaults to one actor. Its overload accepts `num_end_effectors`, and state order is `[3E positions, 7O object poses, 3E velocities, 6O object velocities]`. Samples/forces use flattened XYZ blocks in the same order. Execution position/force trajectories have 3E rows; actor-plan trajectories contain 3E position then 3E velocity rows. The query scripts default to `--num-end-effectors=1`; multiple actors use `sample locations: [[x,y,z], ...]`. PD trajectory records use flat 3E-wide position/velocity arrays. Wuji uses the C3 controller; its PD prompt variants describe the same five-actor format.

When entering C3, OSC seeds its feasible reference from measured joints, retains joint posture tracking, and bounds joint and fingertip reference motion. Stale or geometrically invalid plans stop advancing the reference. Feedforward accelerations are disabled, as in the Trifinger OSC. Optional force tracking converts reduced sphere actuation into a desired contact reaction, removes sphere gravity compensation, and uses measured fingertip forces from `WUJI_FINGERTIP_CONTACT_FORCES` to adjust the target through a bounded admittance. Force feedback averages all 1 ms physics substeps in each published sample. Desired forces are projected into the contact friction cone. The controller approaches within 4 mm of cube contact at at most 5 mm/s. Measured reactions are recorded in native OSC QP debug; desired forces are never treated as support forces that already exist in inverse dynamics.

Verification commands:

```sh
bazel test //examples/wuji:all
bazel-bin/examples/wuji/wuji_LLM_c3_controller --steps=2 --lcm_url=memq://
bazel-bin/examples/wuji/wuji_sim --duration=.1 --realtime_rate=0 --lcm_url=memq://
```

A complete LLM-driven 180-degree manipulation needs an online model query and task tuning; the tests exercise the controller, message formats, stable-subgoal rejection, IK, and closed-loop opening/repositioning and transition into actual C3-generated plans, both with and without force tracking without making paid API calls.

`optuna_wuji.py` tunes the separate fixed +90-degree CCW yaw experiment. Run from the repository root (Python requires `optuna`, `PyYAML`, and `lcm`):

```sh
bazel build //examples/wuji:wuji_optuna_rollout //lcmtypes:lcmtypes_robot_py
python3 examples/wuji/optuna_wuji.py --trials=100 --hand=right
```

Use `--hand=left` for the other hand, `--output=PATH` to choose the results directory, and `--trial-timeout=600` to change the wall-clock timeout. Repeating the command resumes the SQLite study and adds the requested number of trials. A study refuses to resume if its fixed parameters, hand, or assets change. Use a new `--study-name` or output directory for a different experiment. Do not run multiple writers against the same study/artifact directory.

The native `wuji_optuna_rollout` executable builds the full URDF hand simulation and OSC, with the same physics and torque actuation as `wuji_sim`. After 0.5 seconds of posture settling, it executes exactly 20 simulated seconds of continuous C3 MPC. Planning pauses simulated time; OSC runs at 200 Hz and physics at 1 kHz. There are no LLM calls, sampling, opening, or repositioning phases. `optuna_scenario.yaml` fixes a cube centered on the actual leveled palm, five curled fingertips initially 2–3 mm from the cube, and a +90-degree world-yaw goal measured from the settled cube orientation. Both controllers use 15 actuated XYZ coordinates for five spheres and the same per-finger box constraints inside C3, derived from hardware-limited FK workspaces. Full-hand bounded IK and OSC hardware limits protect execution when a box point is unreachable.

Only eleven logical parameters vary. All other C3 options, OSC gains, time steps, horizons, geometry, joint limits, and initial configurations remain fixed. Trial options replace numeric tokens in a private YAML copy, preserving the original sampling_c3 formatting and comments. Ranges follow the [LCM example](https://github.com/DAIRLab/dairlib/blob/eric/iC3_tracking/examples/iC3/plate/optuna_franka_plate.py) and [multifinger example](https://github.com/cuie23/iC3/blob/MS-iC3/examples/resources/multifinger_hand/optuna_point_hand_pivot_pruning.py):

| Parameter | Range | Fields set |
| --- | --- | --- |
| `w_G` | 0.01–50, step 0.01 | Pose `w_G` |
| `w_R` | 10–1000, step 10 | Pose `w_R` |
| `ee_position_cost` | 100–5000, step 100 | First 15 `q_vector` entries |
| `cube_quaternion_cost` | 10000–1000000, step 10000 | Quaternion entries and active `q_quaternion_dependent_weight` |
| `cube_position_cost` | 100–10000, step 100 | Three cube position entries |
| `ee_velocity_cost` | 0.01–100, log scale | All 15 fingertip velocity entries |
| `cube_velocity_cost` | 0.01–100, log scale | All six cube angular/translational velocity entries, equal |
| `g_lambda` | 2–100, step 2 | Every `g_lambda*_list` entry, equal |
| `g_eta` | 2–100, step 2 | Every `g_eta*_list` entry, equal |
| `u_ratio_finger_cube` | Integer −200–199 | First five contacts in every `u_lambda*_list`/`u_eta*_list` |
| `u_ratio_cube_ground` | Integer −200–199 | Last four contacts in those lists (actual URDF palm) |

For signed ratio `r`, the multifinger conversion is `(u_lambda, u_eta) = (1, abs(r)/10)` when `r < 0`, otherwise `(1+r/10, 1)`. Each spatial contact has four friction rays, so the full ray lists split into 20 finger/cube entries and 16 cube/palm entries. The fixed `w_Q` still scales diagonal position/velocity weights; the enabled quaternion Hessian uses `q_quaternion_dependent_weight` directly. The goal starts in pose-cost mode and keeps that mode. Position-mode contact lists receive the same uniform contact weights; other position-mode costs remain fixed.

The objective is the final normalized quaternion angular distance in radians, invariant to quaternion sign. A fall adds 1000: the cube center drops more than 25 mm below the palm surface or moves over 200 mm from its initial center. Falls terminate the trial early. Process failures and wall-clock timeouts mark a trial failed and preserve its log; they are never scored as successful manipulation. Joint margins, OSC failures, and rejected references are recorded as diagnostics and do not alter the requested objective.

Default results are under `examples/wuji/optuna_results/`: `study.db` and `study.log`, plus a `wuji_right_yaw90/` (or left) directory containing `best_params.json`, `best_c3_options.yaml`, `trials.csv`, and the fixed baseline options. Each `trial_NNNNNN/` contains its options, `result.json`, native process log, `object_states.csv`, and `osc_tracking.csv` with all five fingertip position errors. The best parameter set is logged after each completed trial. Source parameter files are never overwritten.

To inspect a trial live, use its `lcm_url` Optuna attribute with the existing C++ visualizer, for example `bazel-bin/examples/wuji/wuji_visualizer --hand=right --lcm_url=URL`. To replay the best options through the native experiment:

```sh
bazel-bin/examples/wuji/wuji_optuna_rollout \
    --hand=right \
    --c3_options_file=examples/wuji/optuna_results/wuji_right_yaw90/best_c3_options.yaml \
    --result_file=/tmp/wuji_replay_result.json
```
