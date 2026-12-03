# Trifinger LLM cube manipulation examples


Both tasks use the current LLM → coordinated fingertip repositioning → C3 →
OSC pipeline. `yaw_180/` preserves the existing world-yaw half turn; `pivot/`
flips the cube 180 degrees about world X to WXYZ `[0, 1, 0, 0]`, at
`[0, 0, 0.052]`. `jack/` reorients sampling_c3's jacktoy jack to a randomized
stable pose; see [jack/README.md](jack/README.md). `anything/` does the same for
any single mesh object, with generated models and stable poses; see
[anything/README.md](anything/README.md). The simulation uses the existing 0.05 kg cube SDF for both cube tasks. Pivot C3
uses a separate reduced cube SDF with five times that mass and inertia; yaw C3
retains the original 0.05 kg reduced cube. Pivot keeps this repository's
LLM, C3 and OSC control scheme.

| Shared implementation | Task-specific files and behavior |
| --- | --- |
| `trifinger_sim.cc`, `trifinger_osc_controller.cc`, `trifinger_visualizer.cc` | Each accepts `--task=yaw_180` (default), `--task=pivot`, `--task=jack` or `--task=anything` and reads that folder's parameters. |
| `trifinger_LLM_c3_controller.cc`, `trifinger_LLM_pd_controller.cc`, `trifinger_utils.*` | Same state layout, reposition gate, C3/PD interfaces and OSC. The task selects initial joints, goals, workspace offsets, costs and contact counts. |
| `query_LLM.py`, `query_LLM_pd.py`, `model.py` | `--task` selects the task's four prompts, channels, geometry validation and fallback goal. Provider, retry and conversation handling come from the shared `systems/llm/query_LLM.py` and `query_LLM_pd.py`. |
| `optuna_trifinger.py`, `write_yaml_optuna_trifinger.py` | Thin entry scripts in each task folder select separate templates, databases, studies, and live export destinations. Process management and cost translation are shared. |
| `urdf/` and existing robot meshes | No per-task model copies. Yaw uses four bottom-corner ground contacts (28 rays); pivot uses all eight corners (44 rays). Jack loads local copies of sampling_c3's jack SDFs (24 rays). |

Each task owns a complete `parameters/` directory, four `model_prompt*.txt`
files, C3/PD `.pmd` files, and Optuna/export entry scripts. Even identical
parameters are copied so tuning one example cannot silently change the other.
`parameters/task_params.yaml` stores the per-finger lower/upper offsets and
the contacts C3 resolves per fingertip and for the ground, used by both C++ and Python. Existing yaw prompts
are moved unchanged; pivot prompts preserve their planning procedure with
changes to the task, bounds, horizon and tilted-cube support geometry.

To run pivot, build the shared binaries below, then start these in separate
terminals from the repository root:

```bash
bazel-bin/examples/trifinger_LLM/trifinger_osc_controller --task=pivot
bazel-bin/examples/trifinger_LLM/trifinger_LLM_c3_controller --task=pivot
bazel-bin/examples/trifinger_LLM/trifinger_sim --task=pivot
bazel-bin/examples/trifinger_LLM/trifinger_visualizer --task=pivot
python3 examples/trifinger_LLM/query_LLM.py --task=pivot
```

Pass the same task to every process. For PD use `trifinger_LLM_pd_controller`
and `query_LLM_pd.py`. Procman configurations are
`yaw_180/trifinger_LLM_{c3,pd}_sim.pmd` and
`pivot/trifinger_LLM_{c3,pd}_sim.pmd`, with their flags already set.
`--controller_parameters=<file>` overrides the selected controller YAML;
`--task` still selects its task workspace and execution/reposition settings.
All tasks use sampling_c3's LCM channel names, with `FRANKA` replaced by `TRIFINGER`, so run one task at a time on a bus.
All Python query CLI overrides still take precedence over task defaults.

Pivot uses the reference neutral tips `[0,.07,.05]`, `[.07,-.03,.05]`,
`[-.07,-.03,.05]`, with matching initial articulated joints solved by IK.
Finger 1 has XY offsets ±0.08 m; fingers 2/3 have ±0.06 m. All fingers have
Z offsets `[-0.01,+0.05]` m, with the same 3 mm inward sample margin.
Yaw retains its original ±0.06 m XY and ±0.01 m Z offsets. Tilted pivot
subgoals are validated against center height
`0.05 * sum(abs(R[2,:])) + 0.002` m, rather than requiring a flat yaw pose.
This accounts for the ground clearance and corner spheres in the shared SDF.

Tune and export pivot independently:

```bash
python3 examples/trifinger_LLM/pivot/optuna_trifinger.py --trials=100 --duration=20
python3 examples/trifinger_LLM/pivot/write_yaml_optuna_trifinger.py --best
```

Pivot defaults translate the linked
[pivot trial-0 YAML](https://github.com/cuie23/iC3/blob/MS-iC3/examples/resources/multifinger_hand/optuna_point_hand_pivot/optuna_yamls/optuna_ms_c3_tracking_options_pivot_0.yaml):
`N=3`, `dt=0.03`, `admm_iter=3`, `rho_scale=1.1`, quaternion weight 300000,
`w_Q=5`, `w_R=50`, `w_G=44.55`, `g_lambda=94`, `g_eta=74`,
and projection weights `(187,1)` for finger rays and `(1,89)` for ground rays.
The full 31-state weights, including cube Z=100, angular velocity=0.2 and
linear velocity=5, are retained in both cost modes. Unsupported MS-iC3
fields are omitted; the reference's additional change penalties have zero
weight, so `penalize_input_change` stays false here.
Pivot force bounds are ±3 N horizontal and ±2 N vertical, and velocity
bounds are ±0.12 m/s, following the reference pivot controller.

The pivot search uses the yaw ranges documented below, except `w_G` spans
1–5000 hundredths, ADMM spans 3–6 iterations, quaternion weight spans
10000–500000 in steps of 10000, and `N` is tuned as an integer from 3 through
6. Z and velocity costs stay fixed.
The pivot objective is final full quaternion angular error to `[0,1,0,0]`,
in radians; position error is recorded separately. The LLM-free tuner starts with a raised first fingertip and samples 6 mm
from surface contact, then sends exactly two world-X subgoals: 90 degrees
followed by 180 degrees. It advances to 180 degrees when orientation error
to the 90-degree subgoal is below 0.12 radians.
Live runs obtain their samples and subgoals from the LLM as usual.
Each task's SQLite study lives under its own `optuna_trifinger/` folder.
Existing yaw study artifacts were moved into `yaw_180/optuna_trifinger/`.

Verification: `bazel test //examples/trifinger_LLM:all` passes all five test
targets, including both tasks over LCM. These checks cover model dimensions,
C3/OSC execution, query validation, tuning/export and process cleanup. Short
pivot runs have not demonstrated a completed flip, and no live LLM request
was made during verification. The reference parameters are tuning baselines.

## Jack

`--task=jack` reuses every binary and query script; its procman files are
`jack/trifinger_LLM_{c3,pd}_sim.pmd`. The
simulator and visualizer load `urdf/jack.sdf`, and C3 loads
`urdf/jack_for_lcs.sdf`: copies of sampling_c3's `jack.sdf` and
`jack_control.sdf`. When the C3 model contains `capsule_1`,
`ReducedModel` builds jacktoy's contact groups: each fingertip against all
three capsules, and the six capsule-end spheres against the ground. C3
resolves them to `[1, 1, 1, 3]`, each fingertip's closest capsule. Each controller launch draws a random stable
final goal (`RandomizeFinalGoal`, from `goal_generator.h`'s jack orientations;
`--goal_seed` repeats one), which the query client reads from the final-target
channel. Fingers start 0.12 m from the center, outside the jack, and their
workspaces use the broad Cartesian envelope described below. The query client validates
samples against the capsules (signed distance to each centerline minus
0.0167 m) and requires subgoals to rest the lowest capsule end on the ground:
center z = `0.0417*max(abs(world-Z row of R))+0.0167` m. The four prompts are
pivot's with the task, bounds, contact model and capsule geometry changed.

Resolving all three capsules per fingertip (`[3, 3, 3, 3]`, as in jacktoy's
single-end-effector solve) made OSQP declare every C3 QP primal infeasible under
the shared trifinger QP settings, so C3 fell back to zero inputs.

## Anything

`--task=anything` reuses every binary and query script, like the jack; its
procman files are `anything/trifinger_LLM_{c3,pd}_sim.pmd`, and
`anything/object_rewrite.py` selects the object (`base_names`) and generates
its models. When the C3 model has neither `cube` nor `capsule_1`,
`ReducedModel` treats its mesh collisions as fingertip contacts and its spheres
as ground contacts, resolved to `[1, 1, 1, 8]`. `RandomizeFinalGoal` draws from
`anything/parameters/stable_poses.yaml` instead of the jack's orientations.
See [anything/README.md](anything/README.md).

The remainder describes the preserved yaw example and shared interfaces.

Rotate the reference 0.1 m, 0.05 kg cube from identity to quaternion
`[0, 0, 0, 1]` (180 degrees about world yaw), at center `[0, 0, 0.052]`.
Run commands from the repository root. This is a simulation example.

The native source layout follows `sampling_c3`: `trifinger_sim.cc`,
`trifinger_osc_controller.cc`, `trifinger_LLM_c3_controller.cc`,
`trifinger_LLM_pd_controller.cc`, and `trifinger_visualizer.cc`, with shared
model/configuration declarations in `trifinger_utils.h` and model utilities
in `trifinger_utils.cc`. Each executable owns its control implementation;
tests live under `test/`. Optuna uses the simulator's tuning mode.

## Build and run

```bash
bazel build //examples/trifinger_LLM:all
bazel test //examples/trifinger_LLM:trifinger_test //examples/trifinger_LLM:parameter_test \
  //examples/trifinger_LLM:query_test //examples/trifinger_LLM:process_test
```

Start each executable in a separate terminal, with OSC and the planner ready
before simulation:

```bash
bazel-bin/examples/trifinger_LLM/trifinger_osc_controller
bazel-bin/examples/trifinger_LLM/trifinger_LLM_c3_controller
bazel-bin/examples/trifinger_LLM/trifinger_sim
bazel-bin/examples/trifinger_LLM/trifinger_visualizer
python3 examples/trifinger_LLM/query_LLM.py
```

The visualizer prints its Meshcat URL. Alternatively use `trifinger_sim
--meshcat` and omit the separate visualizer. For PD, replace the planner with
`trifinger_LLM_pd_controller` and the query script with `query_LLM_pd.py`.
Each task's two `.pmd` files follow the `sampling_c3` procman layout, with
`simulations`, `operator`, `controllers`, and `debug` groups plus
`init_experiment`, `start_experiment_no_logs`, and `end_experiment` scripts.
Start the visualizer separately from the `operator` group. Run only one
planner and one query script at a time.
`end_experiment` followed by `start_experiment_no_logs` restarts the simulator,
OSC, planner, and query client with fresh state. The visualizer can stay
running: it accepts the simulation clock resetting to zero and clears the
previous run's samples, mode indicator, and execution paths.

Query scripts inherit the shared `systems/llm` query pipeline's OpenAI/Ollama options, retries, conversation
history, context resets, and token accounting. They read `OPENAI_API_KEY` by
default; `--provider=ollama --model=<model>` selects an existing local server.
`--help` lists the shared options. Python dependencies are listed in
`requirements.txt`; use the repository's Drake and generated dairlib LCM types.
No API calls are made by the tests or Optuna.

All native processes accept `--lcm_url`; query scripts accept `--lcm-url`.
Channels are sampling_c3's names with `FRANKA` replaced by `TRIFINGER` (e.g.
`TRIFINGER_STATE_SIMULATION`, `C3_ACTUAL`), in each task's
`parameters/lcm_channels_simulation.yaml`. The planners and OSC publish every
channel sampling_c3's LLM controllers and OSC publish. The simulator holds the reference
joint pose before the first OSC command and after commands are stale for 0.1 s.
OSC holds the last target when planner messages become stale.

## Models and controller interfaces

The models come from
[the reference yaw example](https://github.com/DAIRLab/dairlib/tree/eric/iC3_tracking/examples/iC3/trifinger).
The URDF and contact SDFs are vendored under `urdf/`; the four robot meshes
are reused from `examples/trifinger/robot_properties_fingers`. The mesh license
remains there. SDF sphere radii are normalized to scalar syntax. The reference
cube's visual XYZ axes distinguish a half turn from an unchanged pose.

The simulator and OSC use the full articulated nine-joint robot, with the
three reference spherical pads welded to its tips. OSC's neutral position
and the simulator's initial fingertip positions, in world meters, are:

| End-effector | Reference link | Initial XYZ |
| --- | --- | --- |
| fingertip_1 | finger_tip_link_0 | `[0, 0.07, 0.05]` |
| fingertip_2 | finger_tip_link_120 | `[0.07, -0.055, 0.05]` |
| fingertip_3 | finger_tip_link_240 | `[-0.07, -0.055, 0.05]` |

`sim_params.yaml` stores full-robot joint angles solved by inverse kinematics
for these positions. Startup verifies their forward kinematics against OSC's
neutral position; the regression checks all nine requested coordinates.
All tasks use an individual XY box centered on each finger's reference initial
position, extending +/-0.14 m in both X and Y (0.28 m side length). Their common
world Z range remains `[0.015, 0.121445855766]` m: the top of the resting jack
plus 4 cm. These boxes are separate from reposition paths;
query clients also check simultaneous joint IK, since box corners need not be
reachable. Tasks with `c3_position_constraints: true` impose the expanded bounds
as linear planning constraints. Active C3/PD outgoing position knots are
projected into these bounds before OSC receives them. Measured excursions
do not stop the controller. Repositioning may leave these workspaces; OSC
accepts its references without workspace rejection, projection, or Cartesian
workspace constraints in its QP. Physical articulated joint stops remain in
OSC's QP. Query clients retain a conservative 3 mm sample margin.

C3 uses `fingertips_lcs.sdf`: **three independent translating floating
end-effectors**, with nine force inputs, plus one quaternion-floating cube.
It has `nq=16`, `nv=15`, `nx=31`, and `nu=9`. Contact groups, in order, are
cube/finger1, cube/finger2, cube/finger3, then four bottom-corner/ground pairs.
No finger/finger or finger/ground pairs enter C3. The reference's `i < 4`
ground-contact loop omitted the fourth corner; this example includes it.
Two tangent directions yield four Anitescu force rays per contact (28 total).
The full simulation retains the original 0.05 kg URDF/SDF collision geometry.
Only pivot C3 loads `urdf/cube_for_lcs_pivot_heavy.sdf` (mass 0.25 kg;
inertia diagonal 0.0005 kg m^2). Yaw C3 and both simulations use their
original 0.05 kg cube SDFs.

Both controller executables wrap the shared `LLMC3Controller` / `LLMPDController`
multi-Cartesian interfaces. Measured fingertip velocities come from full-robot
kinematics. The reduced state and subgoal messages have this order:

```text
[p1_xyz, p2_xyz, p3_xyz, cube_qwxyz, cube_xyz,
 v1_xyz, v2_xyz, v3_xyz, cube_angular_xyz, cube_linear_xyz]
```

Samples contain nine numbers, in the same finger order. Repositioning moves
each finger along three sides of a rectangle. Its current-to-sample segment is
translated in XY by `outward_distance` (`radial_reposition_params.yaml`; 0.075 m,
jack 0.08 m) along the segment's perpendicular, on the side of the segment's line
opposite the measured object center (the left side if the center is on the line;
radially away from the object if the XY endpoints coincide). The translated
endpoints are two knots that keep the current and sample Z. Each finger moves
out to its first knot, along the translated segment to the second, then back in
to its sample. The knots are fixed when samples arrive and may leave the C3
workspace. The controller schedules batches of moves with at least 0.020 m
of nominal fingertip center separation and with every pair of lower links
("stalks", elbow to fingertip) apart. Each stalk is its elbow-out pose for the
fingertip (`ElbowOutKnee`), bounded by four capsules that cover Drake's convex
hull of the lower-link mesh (18.4 mm radius at the knee tapering to 10.7 mm at
the tip; `StalkClearance` never exceeds Drake's distance). It checks moving
segments and waiting corners, with stalks every 2 mm of fingertip travel, so
crossing sweeps, or a fingertip passing under another finger's stalk, run in
separate batches. A pair whose stalks already overlap at the start may separate
but not overlap further. `model.py` mirrors the search when it validates LLM
proposals. All fingers settle
between batches and must arrive at their samples before C3 or PD starts. The example overrides
the generic Franka repositioning trajectory with this measured three-leg
trajectory and gates the shared controller using its readiness input.
The shared C3 transition checks every fingertip's current measured XYZ against
its current sample; a previous projected trajectory's completion cannot start
C3 while a finger is still away. In live execution the repositioning reference
is published before the C3 solve, so solver latency cannot make the short
repositioning command stale before OSC receives it.

C3 replans from the newest measured state as soon as the previous solve
finishes. Its 0.05 s prediction timestep does not cap the execution rate;
PD retains its fixed cadence. To profile C3 without LCM or simulation, run:

```bash
bazel-bin/examples/trifinger_LLM/trifinger_LLM_c3_controller --profile_c3_steps=100
```

The profiler perturbs fingertip and cube states, discards five warmup updates,
and prints stage timings, latency percentiles, and compute rate. Automatic
OSQP penalty adaptation previously waited about 400 iterations in each fresh
QP, taking 68.4 ms/update on the development machine. An initial faster
configuration could exhaust OSQP's iteration budget after contact near a
workspace boundary; C3 then returned constant-position, zero-input fallback
plans despite remaining in C3 mode.

All tasks share one pair of QP settings files,
`parameters/trifinger_osqp_settings.yaml` (C3) and
`parameters/trifinger_osc_qp_settings.yaml` (OSC), copied from the iC3
trifinger example. The previously stalled contact pose
has a regression that requires a moving plan with nonzero inputs. A separate native process
test checks physical fingertip motion on two consecutive C3 entries, using
a private shorter progress watchdog. Throughput depends on contact geometry;
these checks do not establish completion of the full 180-degree rotation.

OSC tracks three Cartesian position/velocity tasks. Optional per-finger force
tracking is disabled by default (`execution_params.yaml`); PD uses zero force targets.
For C3 position-only plans, OSC derives velocity targets from consecutive knots.
No end-effector orientation task is needed for the spherical pads.

The parameter YAML files use the complete `sampling_c3` schemas and shared C++
loaders, including all OSC gains, regularization weights, simulation options,
visualizer settings, and LCM channels. For schema compatibility,
`q_init_franka`, `franka_publish_rate`, `franka_state_channel`, and
`franka_input_channel` retain their original names and refer to Trifinger.
Joint vectors have nine entries; `q_init_objects` contains one seven-value
cube pose. OSC's `EndEffectorKp`, `EndEffectorKd`, `EndEffectorW`, and
`LambdaEndEffectorW` are row-major 3x3 matrices applied to each of the three
fingertip tasks. `W_accel`, `W_input_reg`, and `neutral_position` have nine
entries in finger order. Spherical tips have no orientation or redundant
elbow task, so those task weights are zero. Teleoperation and optional
diagnostic-stream fields are retained from the shared schemas.
The visualizer reads camera pose, publish rate, model paths, workspace/sample
visibility, mode indicators, execution-plan visibility, and their colors.

`execution_params.yaml` holds Trifinger's reference timeout, joint-stop
prediction horizon (`workspace_horizon`), and optional force tracking. `radial_reposition_params.yaml`
holds the three-leg (rectangular) repositioning settings. These additions are separate
from the shared schemas. The parameter regression test compares the complete
field sets with `sampling_c3/3d_printer` and checks the resized vectors.

## LLM contract

The four prompt files are adapted from `sampling_c3/anything` with the planning
procedure preserved. Changes concern the three indexed fingertips, their
reference geometry/workspaces, and the corresponding trajectory arrays.
The query script fills current and final cube poses and each finger's limits.

C3 output:

```text
sample locations: [[x1,y1,z1],[x2,y2,z2],[x3,y3,z3]]
object 0 goal orientation: [w,x,y,z]
object 0 goal position: [x,y,z]
```

PD additionally returns one JSON code block with `dt: 0.05` and exactly 100
records `{t, position, velocity}`. Position and velocity are **flat nine-value
arrays** in finger order. `t[k]=k*0.05`; nonfinal velocities are forward
differences divided by 0.05; final velocity is nine zeros. The first position
equals the flattened samples. The client adds the final hold endpoint at 5 s,
then publishes the existing `lcmt_saved_traj` position and velocity blocks with
a unique plan identity. Repeated broadcasts do not restart a consumed plan.

The adapters validate all samples together, oriented-cube clearance (1.5 cm
center-to-surface), joint reachability, and the current three-leg reposition path.
PD also validates every knot's workspace, speed, and simultaneous joint IK.
The object subgoal must be a normalized yaw pose resting flat on the ground.
Future contact dynamics are estimated by the LLM, not verified by the client.

## Optuna

```bash
bazel build //examples/trifinger_LLM:trifinger_sim \
  //examples/trifinger_LLM:trifinger_osc_controller \
  //examples/trifinger_LLM:trifinger_LLM_c3_controller
python3 examples/trifinger_LLM/yaw_180/optuna_trifinger.py --trials=100 --duration=20
```

Each trial launches the normal `trifinger_sim` and `trifinger_osc_controller`
executables with private trial parameters and the standard Trifinger LCM
channels on `udpm://239.255.76.67:7667?ttl=0`.
The tuner waits for the cube and all three fingers to settle for 0.25 simulated
seconds, then launches `trifinger_LLM_c3_controller` as a third process. The
three processes run concurrently: sim publishes state, C3 publishes tracking
commands, and OSC publishes torques over LCM. The simulator targets real time
and continues advancing during C3 solves; C3 retains its normal solve-time
scheduling. There is no synchronous controller inside the simulator.
The normal `trifinger_visualizer` can stay running to watch each trial,
including the sample markers and LLM subgoal triad. For a different bus,
pass `--lcm-url` to the tuner and the same URL as `--lcm_url` to the visualizer.

The Python tuner publishes a fixed three-finger pre-contact sample set and
successive 45-degree yaw milestones on the normal LLM sample/subgoal channels,
without making LLM requests. Each milestone advances when orientation error is
below 0.12 radians. C3 uses its normal scheduled repositioning and progress
checks. Identical proposals are repeated to survive packet loss, startup, and
C3 exits that require another repositioning attempt.

`--duration` specifies simulated episode seconds after settling, including
controller startup and repositioning. `--timeout` (default 300) bounds the
entire trial in wall seconds; `--settle-timeout` defaults to 10 wall seconds.
Every trial starts fresh processes, and all three process groups are stopped
and reaped on completion, failure, Ctrl-C, or SIGTERM.

The score is only the cube's final wrapped yaw distance to world yaw 180
degrees, in radians (0 is best; pi is the maximum). Position, roll/pitch,
workspace excursions, and tracking time do not add penalties. Object
metrics come from LCM cube states; fingertip positions come from measured
joint states using FK at 100 Hz. The tuner also records observed active C3
update rate and counts of received C3 tracking and OSC torque messages.
Failed/nonfinite trials, missing control streams, and timeouts are pruned.
Only SQLite persists: each task's `optuna_trifinger/optuna_trifinger.db`
stores the study, trial parameters, complete evaluated options, metrics, and
failure reasons. Tuning writes no individual trial logs, best-trial text files,
or automatic YAML exports, and suppresses Optuna's per-trial console messages.
The console reports trial starts, scores, and pruning reasons; native
stdout/stderr are discarded. Before launching workers, the tuner checks for
existing state/torque publishers on the selected task's channels and exits if
the bus is occupied. Stop leftover sim/controller processes or use a separate
`--lcm-url` (and the same URL for the visualizer). Ctrl-C and SIGTERM record a
stop request; the Python loop handles it after native LCM/process calls return,
then stops and reaps all trial workers. Repeated signals cannot interrupt worker
cleanup or Optuna's SQLite finalization. Temporary trial YAML files are removed
after child processes stop, including after failures and interrupts. Use
`--storage` to choose the SQLite database and `--study` to select/resume a study.
The explicit `write_yaml_optuna_trifinger.py` command below exports a chosen
trial when requested.

The separate `yaw_180/parameters/optuna_sampling_c3plus_options.yaml` is a complete
sampling_c3-format template. Its defaults come from the linked
[iC3 default YAML](https://github.com/cuie23/iC3/blob/MS-iC3/examples/resources/multifinger_hand/optuna_point_hand_180/optuna_yamls/optuna_ms_c3_tracking_options_point_hand_180_0.yaml).
The search follows the C3 portion of the reference
[Optuna script](https://github.com/cuie23/iC3/blob/MS-iC3/examples/resources/multifinger_hand/optuna_point_hand_180_parallel_admm_defects.py):

| Trial parameter | Search range | Translation |
| --- | --- | --- |
| `rho_scale` | 1.0–10.0, step 0.5 | C3 projection penalty scale |
| `w_G` | 1–500 | Divide by 100 to obtain YAML `w_G` (0.01–5) |
| `g_lambda`, `g_eta` | 1–100 each | 28-ray `g_lambda_list`, `g_eta_list` |
| `u_ratio_finger`, `u_ratio_cube` | -200–199 each | Finger/ground lambda-to-eta projection weights |
| `admm_iter` | 3–5 | ADMM iterations |
| `finger_position_weight` | 1000–50000, step 1000 | First nine entries of `q_vector` |
| `cube_position_weight` | 1000–50000, step 1000 | Cube XY entries 13–14 of `q_vector` |
| `quat_weight` | 1000–10000, step 500 | `q_quaternion_dependent_weight` |

`tracking_N` maps to `N` and is fixed at **5**. The reference's single cost
configuration is applied to both this repo's pose and position cost sections.
Cube Z weight stays 1000 and all 15 velocity weights stay 1. The first 12
contact rays are cube/finger, and the remaining 16 are cube/ground. Negative
projection ratios give `(u_lambda, u_eta) = (1, abs(ratio))`; nonnegative
ratios give `(ratio + 1, 1)`. Both weights are used by this repo's C3+
complementarity projection.

Fixed defaults include `num_threads=10`, `w_Q=5`, `w_R=50`, `w_U=1`, and
`planning_dt_pose=planning_dt_position=0.025`; the Optuna template starts at
`rho_scale=1.1`, which each trial replaces with a value on its search grid.
Unsupported reference state/change penalties, thresholds, `w_G_final`, and
MS-iC3 parameters are omitted. This repo's
`penalize_input_change` changes the meaning of the R cost; it stays false to
match the reference's zero additional change penalty. Final augmented contact
scaling and indices are copied from the live configuration for every trial
(currently scaling 10). Geometry, physical limits, OSC gains, and QP solver
settings are not tuned.

The new search defaults to study `trifinger_yaw_180_lcm_yaw_only`, keeping
results separate from the earlier composite objective. Use `--options` to select
a different complete Optuna template, and `--storage`/`--study` to select the
database and study. Apply a selected completed trial with:

```bash
# Write a chosen trial's translated costs to the live C3 file:
python3 examples/trifinger_LLM/yaw_180/write_yaml_optuna_trifinger.py --trial=42
# Or apply the best completed trial:
python3 examples/trifinger_LLM/yaw_180/write_yaml_optuna_trifinger.py --best
# Preview a trial in a separate file:
python3 examples/trifinger_LLM/yaw_180/write_yaml_optuna_trifinger.py \
  --trial=42 --output=/tmp/trifinger_c3_options.yaml
```

The exporter reads the same default database/study as the tuner and accepts
the same `--storage` and `--study` overrides. It writes the evaluated C3 cost
baseline and trial weights to `yaw_180/parameters/sampling_c3plus_options.yaml`,
preserving its schema, comments, vector formatting, physical bounds, and final
augmented cost settings. It also accepts the reference's trial parameter names
using the separate template as its baseline when stored options are absent.
Trials must satisfy the current ADMM range of 3–5.

```bash
# Short LCM trial in a separate study:
python3 examples/trifinger_LLM/yaw_180/optuna_trifinger.py --trials=1 --duration=3 \
  --study=trifinger_lcm_smoke --storage=sqlite:////tmp/trifinger_optuna_smoke.db
# Actual separate-process LCM test (requires local multicast):
python3 examples/trifinger_LLM/test/process_test.py
```

The included parameters are starting values for tuning. Unit and process tests
exercise model/contact dimensions, one C3 solve, all-finger reposition gating,
OSC QP success, query serialization, PD execution, and packet retransmission.
They do not certify a completed 180-degree rotation or an LLM-generated plan.
