The PD variant repositions the end effector to `LLM_SAMPLE`, then plays the
position and velocity trajectories from `LLM_ee_trajectory`. The existing
`is_c3_mode` flag denotes playback. Sample validity starts false, stays true
through repositioning and playback, and becomes false when playback finishes.
While waiting for a new plan, the controller commands a stationary hold at the
measured end-effector position.

Build and run the controller alongside the existing simulation and OSC:

```bash
bazel build //examples/sampling_c3:franka_LLM_pd_controller //examples/sampling_c3:franka_osc_controller
./bazel-bin/examples/sampling_c3/franka_LLM_pd_controller --demo_name=anything
./bazel-bin/examples/sampling_c3/franka_osc_controller --demo_name=anything --force_tracking=false
python3 examples/sampling_c3/query_LLM_pd.py --demo-name anything
```

For Procman, use `anything/franka_LLM_pd_sim_anything.pmd` or
`3d_printer/franka_LLM_pd_sim_3d_printer.pmd` for the corresponding demo. Each
`start_experiment_no_logs` script starts the simulation, OSC with force
tracking disabled, PD controller, and PD query script. The initialization
and shutdown scripts stop the query broadcaster as well as the controllers.

The query script loads `model_prompt_pd_base.txt` and
`model_prompt_pd_update.txt` from the selected demo directory. For `anything`,
these are the stage-planning templates in `anything/`. It fills object poses,
goals, motion limits, the current end-effector state, and environment inputs
from the live state and configuration. `--prompt-base-file` and
`--prompt-update-file` override the defaults. Demos without PD templates use
the generic PD output schema. Context retention, provider options, sample/subgoal
handling, and context resets use the original query script's implementation.
For `3d_printer`, both PD templates describe spatial playback from the selected
pre-contact sample. The controller performs repositioning before the five-second
playback starts; the sample must equal the first trajectory position.
The script fills measured end-effector and object velocities, ramp pose,
physical-parameter references, tracking limits, and execution history. It
preserves the three-dimensional sample height and uses one cone subgoal.
At the start of each context window, the PD script includes the full object
SDFs, primary OBJ meshes, and every referenced collision OBJ (including convex
pieces). Subsequent queries retain these files in the same conversation and
use the update prompt. At the 260,000-token limit, the shared context manager
clears history and the response ID; the next query sends the base prompt and
all geometry again.

Each script restart clears its reasoning log in the selected demo folder:
`query_LLM_reasoning_trace.txt` for C3 and `query_LLM_pd_reasoning_trace.txt`
for PD. Every response attempt appends provider-exposed reasoning text or
summaries and the final response, including rejected attempts. OpenAI requests
`detailed` reasoning summaries; raw internal reasoning is not exposed by
OpenAI. Unavailable reasoning is marked explicitly. Context
window resets do not clear these logs.

The LLM response includes the usual sample/subgoal fields and a JSON object
like this, either together or in a separate JSON block (only the first two
records are shown; the full response must contain exactly 100):

```json
{
  "dt": 0.05,
  "trajectory": [
    {"t": 0.0, "position": [0.4, 0.1, 0.002], "velocity": [0.1, 0.0, 0.0]},
    {"t": 0.05, "position": [0.405, 0.1, 0.002], "velocity": [0.0, 0.0, 0.0]}
  ]
}
```

Return this JSON in one code block followed by the template's five
sample/subgoal lines for two objects. Each position and velocity has exactly
three finite numbers. Exactly 100 states are required, with `t[k] = k * 0.05`
for `k = 0, ..., 99`, nonfinal `velocity[k] = (position[k+1] - position[k]) / dt`, and zero final
velocity. The parser checks these conventions before accepting a stage.
The final state at 4.95 seconds is held through 5.00 seconds; the script adds
that endpoint to both LCM trajectories so playback lasts exactly five seconds.
Position and velocity use world coordinates, meters, and meters per second. The first
position must match the sample within 5 mm. Playback starts when the measured
end effector reaches the sample within 5 mm; time spent repositioning does not
consume trajectory time.

The validated states are written to `first_stage_trajectory.json` (override with
`--trajectory-json-file`). Each position and velocity is interpolated with a
first-order hold and serialized as a three-row `lcmt_trajectory_block` named
`end_effector_position` or `end_effector_velocity` in an `lcmt_saved_traj`.
Times remain relative on `LLM_ee_trajectory`; the controller shifts them to
the robot clock once at playback start. OSC commands are sent on the existing
tracking channel as `end_effector_position_target` and
`end_effector_velocity_target`, with zero force targets. The OSC uses the
supplied velocity independently of the position trajectory's slope.

An optional `--max-trajectory-duration` must be at least five seconds.
The PD script defaults to `--max-tokens 16384` to allow all 100 records;
an explicit `--max-tokens` overrides this limit.
Failure JSON is rejected without broadcasting a plan. Legacy
`end_effector_states` and column-array responses remain readable, with the
same 100-state timing and zero final velocity requirements. No dynamics
rollout or changing-object collision validation is performed by this script.
The PD prompts request a best-effort reference with estimated contact effects;
they do not require dynamic validation or an exhaustive collision proof.
Initial, update, and format-correction prompts all carry this instruction.
Actual missing inputs and concrete infeasibility can still produce failure JSON.

Pass `--force_tracking=false` to OSC for PD runs. This excludes the force
tracking task and its external-force variables from the OSC optimization,
regardless of radio inputs. The flag defaults to true for other launch files.

The script assigns each generated plan a unique `metadata.datetime` ID and
keeps that ID stable while retransmitting it. An already consumed message
cannot rearm playback. External publishers should likewise change this ID
for each new plan, even when the trajectory knots are identical. A new plan
received during playback is accepted on the next control cycle after the
active plan finishes.

Verification:

```bash
bazel test //systems/controllers:LLM_pd_controller_test
python3 -m unittest discover -s examples/sampling_c3/test -p 'test_query_LLM*.py'
```
