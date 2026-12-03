# block_ramp benchmark

`run_benchmark.py` runs 3 controllers x 3 noise levels unattended, in sets of
5 trials per condition (45 trials per set; `--set-size`), and records the metrics of
`examples/sampling_c3/extract_llm_metrics.py` for every trial.

| controller | processes |
|---|---|
| `llm_pd_spline` | `franka_LLM_pd_controller --spline`, OSC `--force_tracking=false`, `systems/llm/query_LLM_pd.py --spline` |
| `llm_c3` | `franka_LLM_c3_controller`, `systems/llm/query_LLM.py` (`--c3-query vision` for the vision client) |
| `sampling_c3` | `franka_sampling_c3_controller --controller_params_file=../parameters/sampling_c3_baseline/...` (no LLM) |

Noise (isotropic std on the controller's cube pose; controller params
`object_pose_noise_position_std` / `object_pose_noise_orientation_std_deg`):
`none`, `low` 2 mm / 2 deg, `high` 5 mm / 4 deg.

A trial ends when the true cube pose first reaches the tight tolerance
(2 cm / 0.1 rad, 3D), after 15 completed repositions (the 15th C3 mode / PD
playback ends; failed or timed-out queries do not count), immediately when the
cube falls off the table (center 5 cm below the table top, z < -0.079 m), or at
the trial timeout (5400 s LLM, 1800 s sampling C3). Each stop is published as
an LLM_QUERY_TIMING stop record (reasons: tolerance, reposition_limit,
fell_off_table, timeout), which also stops the query client. Crashed trials are retried twice.

## Running

    bazel build //examples/sampling_c3:all
    sudo chown -R $USER:$USER /mnt/LLM_C3_logs     # once; the folder is root-owned
    python3 examples/sampling_c3/block_ramp/benchmark/run_benchmark.py \
        [--llm-args "--provider anthropic --model ..."]

What is done is read from the log root on every run: a trial is complete when
its log folder has extracted metrics (`metrics/metrics.json`). The data CSVs are
regenerated from those folders, so deleting a trial's log folder drops its CSV
and the trial is rerun; log folders without metrics (aborted trials) are
deleted. `--sync-only` regenerates the CSVs without running trials. Each run
finishes the current set (an interrupted run resumes); if every set so far is complete,
it starts the next set (trials 06-10, then 11-15, ...). Ctrl-C (or SIGTERM) during a
trial stops its processes and deletes that trial's log folder (and any partial
`trial_XX.csv`), so it is rerun cleanly next time. `--plan` prints what a
run would do without starting anything.

The benchmark uses its own LCM URL (port 7690) and a visualizer at
http://localhost:7002, so manual procman experiments can run alongside.

Pipeline test without API calls (`dummy_llm.py` serves Ollama's `/api/chat`
locally with naive push proposals):

    python3 .../run_benchmark.py --dummy-llm --set-size 1 --max-repositions 2 \
        --log-root /tmp/bench_logs --data-root /tmp/bench_data

## Outputs

- Logs: `/mnt/LLM_C3_logs/block_ramp/<controller>/<noise>/<YYYY>/<MM_DD_YY>/<NNNNNN>/`
  (start_logging.py's layout): `simlog-NNNNNN`, the parameter snapshot,
  `experiment_info.yaml`, `procs/*.log` (process output), the LLM reasoning
  trace and token log, and `metrics/` (metrics.json, timeseries.npz with the
  object/noisy object/robot/EE states, samples, subgoals, goal and mode).
  To save disk, `channel_logger.py` records only the channels the metrics need,
  with the robot state at 50 Hz (~0.1 MB/s instead of lcm-logger's ~3.4 MB/s).
- Metrics: `examples/sampling_c3/block_ramp/data/<controller>/<noise>/`
  - `trial_XX.csv`: one row per query (total and API time), reposition (LLM
    response sent -> end effector at the sample), C3 mode / PD playback,
    tolerance (first time within loose 5 cm / 0.4 rad and tight 2 cm / 0.1 rad
    from the experiment start), the stop, and summary values.
  - `summary.csv`: one row per trial.
  - `controller_params.yaml`: the condition's generated controller parameters.
