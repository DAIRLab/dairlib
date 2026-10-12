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
python3 examples/sampling_c3/query_LLM_pd.py --demo-name anything
```

Populate `model_prompt_pd_base.txt` and `model_prompt_pd_update.txt` with the
task instructions; both are intentionally empty initially. The query script
adds the trajectory output schema and uses the original script's context
retention, provider options, sample/subgoal handling, and context resets.

The LLM response includes the usual sample/subgoal fields and a JSON object
like this, either together or in a separate JSON block:

```json
{
  "end_effector_states": [
    {"time": 0.0, "position": [0.4, 0.1, 0.05], "velocity": [0.02, 0.0, 0.0]},
    {"time": 1.0, "position": [0.5, 0.1, 0.05], "velocity": [0.0, 0.0, 0.0]}
  ]
}
```

Each position and velocity has exactly three finite numbers. At least two
states are required, with strictly increasing times starting at zero. Position
and velocity use world coordinates, meters, and meters per second. The first
position must match the sample within 5 mm. Playback starts when the measured
end effector reaches the sample within 5 mm; time spent repositioning does not
consume trajectory time.

The validated states are written to `llm_ee_trajectory.json` (override with
`--trajectory-json-file`). Each position and velocity is interpolated with a
first-order hold and serialized as a three-row `lcmt_trajectory_block` named
`end_effector_position` or `end_effector_velocity` in an `lcmt_saved_traj`.
Times remain relative on `LLM_ee_trajectory`; the controller shifts them to
the robot clock once at playback start. OSC commands are sent on the existing
tracking channel as `end_effector_position_target` and
`end_effector_velocity_target`, with zero force targets. The OSC uses the
supplied velocity independently of the position trajectory's slope.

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
