# Wuji cube: axis-aligned reorientation

The 5 cm filleted cube (`urdf/cube/cube.sdf`). **Goal**: a random
axis-aligned orientation, meaning every cube axis is parallel to a world axis
(one of the 24), other than the start's, at the start center. Reaching it can
require tipping the cube onto another face, not only yaw.

| | `palm_up` | `palm_down` |
| --- | --- | --- |
| Start | the hand-set shelf grasp `calibration/right_shelf_grasp_user_yaw0.json` (cube half on the palm, half on the first links) | the table grasp `calibration/right_table_grasp.json` (cube at the origin, palm 45 mm above it) |
| C3 contacts | thumb 1, other fingers 2 links each; 4 cube-mesh/palm-tile pairs (`[[1, 2, 2, 2, 2, 4]]`, 13) | 1 link per finger; 4 of the 8 corner spheres against the table (`[[1, 1, 1, 1, 1, 4]]`, 9) |
| Source options | `parameters/sampling_c3plus_options.yaml` | `parameters/table_c3plus_options.yaml`, `table_progress_params_c3plus.yaml` |

These are the setups of `examples/wuji/wuji_LLM_sim.pmd` (`--grasp=shelf_user_yaw0`)
and `wuji_LLM_table_sim.pmd` (`--grasp=table`), with the new goal and a
tilt-permitting stable-subgoal rule (one cube axis vertical within 20 deg palm
up, 5 deg palm down). Under the sim's standby hold alone, the palm-up grasp
tips the cube 12 deg (measured at 3 s and 8 s).

## Layout and running

Each scene folder (`palm_up/`, `palm_down/`) owns a complete `parameters/`
directory, the six LLM prompts (`model_prompt_*.txt`) and two procman files
(`wuji_LLM_sim.pmd` for LLM → C3, `wuji_LLM_pd_sim.pmd` for LLM → PD
playback). The binaries and query scripts are shared (`examples/wuji/`); every
process takes `--task=<object>/<scene>` (see `wuji_task.h`), which selects that
folder's parameters, prompts, object model, start pose, scene, and C3 contact
setup. Run one task at a time on an LCM bus. Build and start from the repository
root:

```bash
bazel build //examples/wuji:wuji_sim //examples/wuji:wuji_osc_controller \
  //examples/wuji:wuji_LLM_c3_controller //examples/wuji:wuji_LLM_pd_controller \
  //examples/wuji:wuji_visualizer //examples/wuji:query_wuji //examples/wuji:query_wuji_pd
```

Then load `examples/wuji/<object>/<scene>/wuji_LLM_sim.pmd` (or `wuji_LLM_pd_sim.pmd`) in procman.

- **Final goal**: the C3/PD controller draws it at launch, prints it, and
  publishes it on `WUJI_C3_FINAL_TARGET`. The query reads it from there, and the
  visualizer draws it as a triad. Pass `--goal_seed=<n>` to the controller to
  repeat a goal.
- **Scenes**: `palm_up` puts the object on the palm. `palm_down` puts the hand
  palm down above a table whose top is world z = 0, with the hand pose in
  `parameters/task_params.yaml`.
- **Contacts**: `resolve_contacts_to_lists` in
  `parameters/sampling_c3plus_options.yaml` sets the counts. The per-contact cost
  lists are sized to match (uniform per contact type, copied from the cube
  options).
- **Subgoals**: `query_wuji.py` accepts a subgoal only if it is a stable resting
  pose. The attitude must be within `subgoal_tilt_tolerance_degrees` of a
  stable resting attitude. The center height must be within
  `subgoal_height_tolerance` of the resting height at that attitude, taken from
  the measured support level. There is no limit on how far the center moves
  in x and y. Both are in `task_params.yaml`, and
  the prompts state the same rule.

Regenerating (after editing the source files in `examples/wuji/`):

| Script (`examples/wuji/helpers/`) | Writes |
| --- | --- |
| `make_task_folders.py [task]` | `parameters/` from `examples/wuji/parameters/` (keeps fitted starts; overwrites other edits) |
| `fit_task_start.py <task> [--yaw --y --clearance --finger_support]` | the start: object rest pose and a hand posture clear of it |
| `make_task_pmds.py [task]` | the pmds, from `examples/wuji/wuji_LLM_sim.pmd` / `wuji_LLM_pd_sim.pmd` |

Checks (no LLM calls), in `examples/wuji/test/tasks/`:

- `settle_check.py <task> [s]`: the sim alone, how far the object moves from
  its start.
- `query_task_check.py [--pd] [task]`: builds the query and prompt offline and
  exercises the subgoal checks.
- `closed_loop_smoke.py <task> [s]`: sim + OSC + C3 with a stand-in proposal.
