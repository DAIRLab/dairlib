# Any-object reorientation

See the [shared README](../README.md) for build/run commands and controller
details. This task is the jack task with an arbitrary single object: the same
binaries, workspaces, initial fingertips, LLM → repositioning → C3 → OSC
pipeline and costs, with the object's models generated from a mesh.

## Objects

`urdf/` holds one OBJ per object (`binoculars`, `bunny`, `elephant`,
`rubber_duck`, converted from the supplied STLs, in meters). The object is
`base_names` in `parameters/sampling_c3_controller_params.yaml` (exactly one).
`object_rewrite.py`, the analogue of sampling_c3's `multiyaml_rewrite.py`,
generates any missing models and points every parameter file at the selected
object:

```bash
python3 examples/trifinger_LLM/anything/object_rewrite.py                 # base_names[0]
python3 examples/trifinger_LLM/anything/object_rewrite.py --object=elephant
python3 examples/trifinger_LLM/anything/object_rewrite.py --all --force   # regenerate all
```

`--object` also rewrites `base_names`. The procman scripts run it before every
experiment, leaving the visualizer running. After changing `base_names`, restart
the visualizer manually to load the selected object's geometry. To add an object,
put `NAME.obj` (meters) in `urdf/`.

For each object, `urdf/NAME/` contains:

| File | Contents |
| --- | --- |
| `NAME.obj` | The mesh with holes filled, centered at its center of mass and coarsened to at most 5000 faces |
| `NAME_convex_0..9.obj` | 10 VHACD convex pieces at full volume (no shrinkage) |
| `NAME.sdf` | Simulation/visualizer model from sampling_c3's `obj_to_drake_sdf.py`: 0.05 kg, mesh inertia, friction 0.3 |
| `NAME_controller.sdf` | C3 model: the 10 pieces (fingertip contacts), then 15 ground-contact spheres (radius 1 mm). Mass 0.15 kg and inertia diag(6.24e-5) kg m^2 are the jack C3 model's (`../urdf/jack_for_lcs.sdf`), hard-coded for every object |
| `NAME_stable_poses.yaml` | Verified stable resting orientations, heights and probabilities |

### Stable poses

Candidate resting poses are the convex-hull facets that contain the projection
of the center of mass, weighted by their solid angle from it. Each candidate is
dropped 1 mm onto the ground in Drake with the simulation model and simulated
for 3 s. It is kept only if it comes to rest (angular speed < 0.05 rad/s)
within 0.1 rad of the candidate's tilt. The stored pose is where it settled,
so goals rest exactly on the simulated geometry. Candidates that settle on the
same support are merged, and at most 5 are kept:

| Object | Stable poses |
| --- | --- |
| binoculars | 3 |
| bunny | 5 (only the two side poses are final goals) |
| elephant | 5 (only the two side poses are final goals) |
| rubber_duck | 4 (only the two side poses are final goals) |

The object starts in its most probable stable pose at the arena center.
For rubber_duck, bunny, and binoculars, final goals exclude every rest obtainable
from the initial orientation by world yaw alone (with a 0.1 rad tilt tolerance
for settling). The duck and bunny are further restricted to their left/right side-lying rests:
body-frame up must have a lateral Y component greater than 0.8 in magnitude
(the bunny's sides lean rather than lying exactly horizontal). Their goal
catalogue indices are `[2, 3]` and `[3, 1]`; binoculars retain `[1, 2]`.
Yaw of each allowed rest remains unrestricted. Selection and model
regeneration preserve this policy, and both controllers check the configured
initial orientation again when sampling a goal.

For the elephant, `goal_pose_indices: [1, 4]` selects the two verified left/right
side-lying rests for **final goals**, with unrestricted random world yaw. Upright,
upside-down, and sitting-back rests remain available as intermediate geometry
references but are never sampled as final goals. The starting pose stays upright.
The opposite-side rest is confirmed with an eight-second Drake drop test, and
both sides have ground-contact sphere coverage. `object_rewrite.py` preserves
this restriction when selecting the elephant or regenerating its models.


### Ground-contact spheres

C3 resolves 8 object/ground contacts per solve from up to 15 spheres. The
spheres are placed at convex-hull vertices, inset by their radius along the
vertex normal so they do not change the support height:

1. Round-robin over the stable poses (most probable first): each pose's
   support polygon (hull vertices within 1.5 mm of its lowest point) receives
   spread-out corners by farthest-point sampling until every pose rests on 3
   spheres, then 4 where room remains.
2. The remaining slots are filled by farthest-point sampling over all hull
   vertices, covering the tilted, transient poses during manipulation.

`object_rewrite.py` prints how many spheres touch the ground in each stable
pose; every pose of the four objects has at least 3.

## Goal

`goal_mode: 0` (kRandom). Each C3/PD controller launch draws a stable pose
uniformly from `parameters/stable_poses.yaml`, a random world yaw, and a random
XY in `[-0.03, 0.03]` m, at that pose's resting height. As for the jack, a
goal on the starting support is yawed at least 90 degrees from the start.
`--goal_seed=<n>` repeats a goal. The goal is printed and published on
`C3_FINAL_TARGET`, where the query client reads it.

## C3 and contacts

Contact groups: each fingertip against the 10 convex pieces, and the spheres
against the ground, resolved per solve to `[[1, 1, 1, 8]]` (11 contacts, 44
rays). All other C3 options start from the jack task's values, with the
per-contact lists resized and kept uniform per contact type. The extra
contacts roughly double the solve time (about 85-97 ms per update versus the
jack's 50 ms, measured with `--profile_c3_steps`).

## LLM

The four prompts are the jack's, with the jack replaced by the object. The
query client (`--task=anything`) sends the object's convex collision pieces
(not the 5000-face visual mesh), appends the stable-pose table and the rule
that a resting object's origin height is `-min_v (R v)_z` over its collision
vertices. It validates samples with the exact signed distance to the convex
pieces (13 mm center clearance, as for the jack) and requires every subgoal to
rest on the ground within 3 mm.

There is no manual-start variant: `--manual` is jack-only.


## Shared jack behavior

This task uses the same C3/PD runtime and query adapters as jack:

- `enable_object_pose_noise` defaults to false. When enabled, Gaussian standard
  deviations are 2.5 mm in x/y, 1 mm in z, and 3 degrees in roll/pitch/yaw.
- The translucent noisy object keeps the selected object's original colors.
  `c3_state/c3_actual_object` follows the simulator; `c3_actual_object_noisy`
  follows the exact controller measurement and starts hidden. Manual visibility
  choices, including `c3_plan`, are preserved as measurements arrive.
- Repositioning aborts after 8 simulation seconds, holds position, rejects stale
  command retransmissions, and requests a new LLM proposal in C3 and PD modes.
- Sample clearance (13 mm from fingertip center to object surface) and the 3 mm
  reposition-path rejection use the measured state frozen into the LLM request,
  including noise, rather than a newer simulation/controller measurement.
- First-context geometry uses compact robot URDF and geometry-only collision
  OBJ text. Full original geometry remains available for local validation.
- C3, dense PD, and spline PD prompts fill the runtime trajectory specification,
  measured state, and recent published-proposal history on update calls.

The jack-only 8 cm airborne-goal launchers and goal overrides are not enabled
here. Goal generation still uses this object's verified ground-supported stable
poses. Object-specific models and tuning remain in `anything/parameters/`.
