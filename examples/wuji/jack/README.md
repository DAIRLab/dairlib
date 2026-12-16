# Wuji jack: reorientation by toppling

The Wuji jack (`urdf/jack/jack.sdf`, made by `make_jack.py`) has three
orthogonal capsules with a 7.143 mm radius. Each arm extends 25 mm from the
center (5 cm tip to tip; 2026-12-16, was 6.8425 cm), and the mass is 21.9 g. The model is a single
link named `cube`, the Wuji code's object body name. **Goal**: the same draw as
`trifinger_LLM/jack` (`SetTaskFinalGoal` in `wuji_task.cc`, using sampling_c3's
`kNominalOrientationsJack`). It is one of the eight stable orientations,
excluding the start's support, with a random world yaw, at the start height.
The center has no random offset: palm down it is at world x = y = 0
(`task_params.yaml` `goal_xy`), palm up at the start center's x and y.
trifinger instead uses an absolute ±3 cm box.

| | `palm_up` | `palm_down` |
| --- | --- | --- |
| Start | supported by the palm and proximal finger links | in hand (2026-12-16, task_params `in_hand`): resting on the thumb, index and middle fingertips under its lower capsule ends (`helpers/fit_cradle_start.py --finger_gap 0.0005 --thumb_under --under 0.9 --x 0.01 --y 0.03 --z 0.042 --yaw 30`), held by the OSC hold servo (osc_params `hold_*`) |
| C3 contacts | thumb 1, other fingers 2 links each (each link against its closest capsule); 3 of the 6 capsule-end spheres against the palm tiles (`[[1, 2, 2, 2, 2, 3]]`, 12) | 2 links per finger; 3 capsule ends against the table (`[[2, 2, 2, 2, 2, 3]]`, 13) |

Stable subgoals rest on three capsule ends: world up within 20 deg (palm up)
or 5 deg (palm down) of a body (±1, ±1, ±1)/√3 direction.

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
