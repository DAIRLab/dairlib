# Trifinger jack benchmark

`run_benchmark.py` replicates `examples/sampling_c3/block_ramp/benchmark/` for
the trifinger jack: 3 controllers x 3 noise levels, unattended, in sets of 5
trials per condition (45 trials per set; `--set-size`), recording the metrics of
`examples/sampling_c3/extract_llm_metrics.py` (jack tolerance preset) for every
trial.

| controller | processes |
|---|---|
| `llm_pd_spline` | `trifinger_LLM_pd_controller --spline`, OSC `--force_tracking=false`, `query_LLM_pd.py --task=jack --spline` |
| `llm_c3` | `trifinger_LLM_c3_controller`, `query_LLM.py --task=jack` |
| `sampling_c3` | `trifinger_LLM_c3_controller --sampling` (no LLM) |

All controllers use `jack/parameters/` with the condition's noise settings
written to `data/<controller>/<noise>/controller_params.yaml`.

Noise (isotropic std on the controller's jack pose; controller params
`object_pose_noise_position_std` / `object_pose_noise_orientation_std_deg`,
now read by the trifinger controllers like the Franka ones): `none`,
`low` 1.33 mm / 2 deg, `high` 3.33 mm / 4 deg (block_ramp's 2 mm and 5 mm
scaled to the 2/3-size jack, like the tolerances).

Goals are kRandom (random stable orientation, yaw and XY). Trial k of every
condition runs with `--goal_seed=k` (plus `--goal-seed-offset`), so each trial
number has the same goal for all controllers and noise levels.

A trial ends when the true jack pose first reaches the tight tolerance
(1.33 cm / 0.1 rad, 3D), after 15 completed repositions (LLM controllers only:
the 15th C3 mode / PD playback ends; failed or timed-out queries do not count),
or at the trial timeout (5400 s LLM, 480 s (8 min) sampling C3). `sampling_c3` has no
reposition limit: it runs until the tight tolerance or its timeout. There is no fall-off stop (the jack
stays on the ground plate). Each stop is published as an LLM_QUERY_TIMING stop
record, which also stops the query client. Crashed trials are retried twice.

## Running

    bazel build //examples/trifinger_LLM:all
    sudo chown -R $USER:$USER /mnt/LLM_C3_logs     # once, if root-owned
    python3 examples/trifinger_LLM/jack/benchmark/run_benchmark.py \
        [--llm-args "--provider anthropic --model ..."]

Resuming, `--sync-only`, `--plan`, Ctrl-C cleanup and set handling work as in
the block_ramp benchmark (see its README): the log root decides which trials
are done, and the data CSVs are regenerated from it.

The benchmark uses its own LCM URL (port 7691; block_ramp uses 7690) so manual
procman experiments can run alongside. The visualizer's Meshcat URL is printed
at startup (Meshcat takes the next free port).

Pipeline test without API calls (`dummy_llm.py` serves Ollama's `/api/chat`
locally with naive proposals checked by the query's own `validate_proposal`):

    python3 examples/trifinger_LLM/jack/benchmark/run_benchmark.py --dummy-llm \
        --set-size 1 --max-repositions 2 --trial-timeout 240 \
        --log-root /tmp/jack_bench_logs --data-root /tmp/jack_bench_data

## Outputs

- Logs: `/mnt/LLM_C3_logs/trifinger_jack/<controller>/<noise>/<YYYY>/<MM_DD_YY>/<NNNNNN>/`
  (`simlog-NNNNNN`, parameter snapshot, `experiment_info.yaml` with the goal
  seed, `procs/*.log`, LLM reasoning trace and token log, `metrics/`).
  `channel_logger.py` (shared with block_ramp) records only the metric channels.
- Metrics: `examples/trifinger_LLM/jack/data/<controller>/<noise>/`
  `trial_XX.csv`, `summary.csv` and `controller_params.yaml`, with the same
  columns as block_ramp (loose tolerance 3.33 cm / 0.4 rad, tight 1.33 cm / 0.1 rad).
