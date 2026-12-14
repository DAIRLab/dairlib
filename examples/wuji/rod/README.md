# Wuji rod: sliding along its axis

A 21 x 2 x 2 cm rod with 3 mm fillets (`urdf/rod/rod.sdf`, made by
`make_rod.py`). The long axis is body x and the model is a single link named
`cube`. The goal translates the start pose along the rod's length while keeping its
starting attitude. The world-frame displacement comes from `rod_goal_dx`
and optional `rod_goal_dy` in `task_params.yaml`.

| | `palm_up` | `palm_down` |
| --- | --- | --- |
| Start | Flat on the palm at (9.6, 85.6) mm, long axis 35.6° from world +X toward +Y (sim-settled); the thumb reaches its wrist-side face opposite the index | flat on the table along world X at x = +4 cm; hand lowered 3 cm from the cube table pose |
| Goal | 4 cm along its length toward its wrist-side end (`rod_goal_dx/dy`); squeeze its long side faces (thumb vs index) and carry it | `rod_goal_dx: -0.08` (x = -4 cm) |
| C3 contacts | 2 links per finger against the rod mesh; 4 of 32 palm spheres at the boundaries of seven 3 cm sections against the palm tiles, spread out (`[[2, 2, 2, 2, 2, 4]]`, 14) | 1 link per finger; 4 of the 8 corner spheres against the table (`[[1, 1, 1, 1, 1, 4]]`, 9) |

Palm-up spread rule (`palm_contact_spread_distance: 0.001`): when more than
four spheres lie within 1 mm of the palm, C3 resolves four of those touching
spheres chosen as far apart as possible (greedy farthest-point,
`SpreadContactPairsOnePerObjectGeometry` in
`systems/controllers/contact_pair_selection.h`). Otherwise it resolves the
closest four, one per sphere. The palm-up slide keeps the rod's center over
the palm (x within the palm's ±3.8 cm). (Friction is equal everywhere, so pressing the rod into the palm cannot drag
it: the slide needs a pinch of its side faces.)

Stable subgoals rest on a long side: the body y or z axis within 20 deg (palm up)
or 5 deg (palm down) of vertical. Subgoal steps are up to 4 cm in x and y.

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
