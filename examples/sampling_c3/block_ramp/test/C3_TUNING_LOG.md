# C3 tuning log: block_ramp (franka_LLM_c3_controller --demo_name=block_ramp)

Goal: tune `parameters/sampling_c3plus_options.yaml` so C3 alone (no LLM, no
repositioning) solves two stages of the cube-up-the-ramp task within 10 s.

Allowed knobs: `rho_scale`, `w_G`, `w_Q`, object position / object velocity
entries of `q_vector`, `final_augmented_cost_contact_scaling`, `g_lambda_list`,
`g_eta_list`. G stays uniform per contact type (EE-cube rays 0-3, cube-ground
rays 4-19, cube-ramp rays 20-35). Everything else (environment, contact pair
resolution, OSC, sim, `end_on_qp_step`, `scale_lcs`, U, R, N, admm_iter, ...)
is unchanged. The controller is always past `cost_switching_threshold_distance`
(1 m), so the pose-tracking set (`w_Q`, `q_vector`, ...) is the active one; the
`*_position` set is unused.

## How each knob acts (c3+ `core/c3.cc`, `core/c3_plus.cc`)

- `Q = w_Q diag(q_vector)`, `G = w_G diag(g_vector)`. The object orientation
  block of Q is replaced by the quaternion-dependent cost
  (`q_quaternion_dependent_weight` = 1000, not tuned), so `w_Q` scales the
  position/velocity terms *relative* to orientation.
- ADMM: each iteration solves the QP with augmented cost
  `(z - (delta - w))' G (z - (delta - w))`, projects (C3+: per ray, keep
  whichever of lambda / eta is larger after weighting by sqrt(U), clip at 0),
  then `w /= rho_scale`, `G *= rho_scale`. With `admm_iter` 3 the final QP uses
  `G * rho_scale^3`.
- Final QP (`end_on_qp_step`): z is pulled to delta; for each ray, the side the
  projection zeroed (lambda if delta_lambda = 0, else eta) gets its G scaled by
  `final_augmented_cost_contact_scaling`. The QP has no lambda >= 0 bound, so
  lambda can come out negative ("hallucinated"/adhesive forces); G and this
  scaling are what keep it near the projected, complementary values.

## Harness (`test/`)

- `make_stages.py`: writes `stages/{a,b}/` copies of the example's
  `sim_params.yaml` / `goal_params.yaml` with only the cube start, the Franka
  start (IK: EE ball 1 cm behind the cube, orientation = the controller's tilt
  target) and the goal changed.
  - Stage a: cube (0.355, 0.20) -> goal (0.355, 0.37, 0.011), identity
    orientation. y = 0.37 puts the cube face on the ramp's base line
    (y = 0.33). Push +y.
  - Stage b: cube (0.48, 0.37) (centered on the ramp, touching its base) ->
    goal (0.48, 0.16, 0.0670), the center of the first landing. Push -y.
  - Note: the example's `fixed_target_orientations [[0, 0, 0, 1]]` is wxyz,
    i.e. a 180-degree yaw; the stages use identity as requested.
- `run_trial.sh <a|b> <opts> <sec> <dir>`: same binaries as
  `franka_LLM_sim_block_ramp.pmd` on LCM port 7671. New flag
  `--controller_params_file` (franka_sim, franka_LLM_c3_controller; default
  unchanged) points at a per-trial copy of the controller params.
- `record.py`: forces C3 mode (radio channel 12, the Xbox "force C3" button,
  so C3 never switches to repositioning) and records cube state, C3's measured
  state, and every plan (x, lambda, u). Until C3's first plan it publishes a
  hold-in-place EE target. Without it the OSC tracks
  `osc_params.neutral_position` for the first 50 ms and the EE lunged ~1.5 cm
  at ~0.5 m/s into the cube.
- `analyze.py <runs> [--timeline]`, `plan_dump.py <run> <t>`, `mkopt.py`,
  `sweep.sh <reps> <opts...>`.

Success: the controller's own thresholds, position error < 2 cm and orientation
error < 0.1 rad, at the end of 10 s.

---

## Iteration 0: baseline (current yaml)

`opts/base.yaml` = working-tree `sampling_c3plus_options.yaml`
(w_Q 50, q obj pos 200/200/120, obj vel 0.05, w_G 0.1, rho_scale 3,
final_aug 10, g_lambda ee/gnd/ramp 20/50/50, g_eta 20/10/10).

| stage | final err | yaw/tilt | outcome |
|---|---|---|---|
| a | 10.8 cm | yaw 20 | pushes 6 cm, then stalls at y = 0.262 |
| b | 15.9 cm | roll -20 | cube half onto the first incline, stalls |

**What went wrong:**

- Stage a: the EE drifts +x (0.355 -> 0.373) while pushing, so it pushes the
  cube's corner: the cube yaws 20 deg and stops. The EE then sits in contact
  and slowly sinks to z = -0.008 (into the table). `plan_dump` at t = 3 s:
  - cube-ramp lambda is **negative** (sum -0.9 N) although the cube is 3.5 cm
    from the ramp: adhesive ghost forces;
  - the plan moves the cube +2 cm in x and +2 cm in y in 0.2 s, pulled by
    those ghost ramp forces, with only 0.6 N of EE force. A 1 kg (C3 model)
    cube needs 2 N to overcome table friction.
  - So C3 believes the ramp moves the cube, the EE follows the predicted +x
    drift, and in reality nothing moves.
- Stage b: the cube pitches about 20 deg onto the incline. From then on, C3
  plans the EE *backing off* (+y velocity) and the cube sliding back down,
  with lambda_ee about 1.5 N, while the C3 model needs about 6 N to push 1 kg
  up a 25-degree, mu 0.2 incline. The quaternion cost (weight 1000) wants
  identity orientation and directly opposes the 25-degree pitch the incline
  requires. At this w_Q (50 x 200 on position), progress up the incline costs
  more orientation error than it saves in position.

**Plan (iteration 1, one knob at a time):**

- `i1_ramp10`: ramp g_lambda/g_eta x10 (500/100) to tie ramp lambda to the
  (non-negative, complementary) projection and kill the adhesive ghost force.
- `i1_fa100`: final_aug 10 -> 100. Same intent, for all contacts, in the
  final QP only.
- `i1_wQ200`: w_Q 50 -> 200, so position progress outweighs the orientation
  penalty and the R/G terms.
- `i1_wG1` / `i1_wG001`: w_G x10 / x0.1, global consensus strength.
- `i1_rho10`: rho_scale 3 -> 10 (final G x37 larger).

## Iteration 1: one knob at a time (1 run each)

| opts | a: err / yaw | b: final cube (y, z) / roll | notes |
|---|---|---|---|
| base | 10.8 cm / 20 | (0.314, 0.025) / -20 | |
| i1_ramp10 (ramp G x10) | 16.2 cm / 9 | (0.326, 0.022) / -17 | a: cube moves 8 mm, lambda_ee -0.4 (adhesive) |
| i1_fa100 | 16.2 cm / 10 | (0.327, 0.020) / -21 | a: same as ramp10 |
| i1_wG1 | 16.6 cm / 5 | (0.326, 0.020) / -21 | a: same |
| i1_rho10 | 15.9 cm / 12 | (0.315, 0.025) / -23 | a: same |
| i1_wQ200 | 2.3 cm / 6 | (0.297, 0.030) / -24 | a: almost; b: further up the incline |
| **i1_wG001** (w_G 0.01) | **1.5 cm / 4, success at 6.7 s, held** | (0.274, 0.041) / -24 | best on both |

**What went wrong / learned:**

- Every change that *strengthens* consensus (more G on ramp, more final
  scaling, w_G 1, rho_scale 10) makes stage a much worse: the EE barely pushes
  (cube moves under 1 cm), and the final-QP lambda_ee comes out negative. The
  EE starts 1 cm from the cube, so the first projections put the EE contact in
  "no contact" (lambda = 0, eta = gap). A strong G then pins lambda_ee near 0
  in every later ADMM step and the final QP, and C3 never plans a push. The
  ghost forces don't go away; they move to whichever contact is least pinned
  (EE adhesion -0.4 to -0.6 N instead of ramp adhesion).
- Weakening consensus (w_G 0.01) lets the QP plan a real push
  (lambda_ee 3.9 N, |u| 4.2 N vs 1.1 N at base), and the cube reaches the
  stage-a goal. The ramp ghost force shrinks to -0.1 N, because the push now
  explains the planned motion.
- Raising w_Q (x4) also helps: position progress outweighs R/G.
- Stage b still stalls in every variant once the cube rests fully on the
  incline (roll about -24 deg, i.e. lying on the 25-degree slope). C3 then
  plans the cube sliding back down while the EE holds. Best progress: wG001,
  y 0.37 -> 0.274, z up 3 cm. It needs about 6 N along the slope in the C3
  model (1 kg); the planned lambda_ee is 2.5-3.7 N.

**Plan (iteration 2/3):** the iteration-2 batch (w_Q 500 / 1000; w_Q 200 with
a heavier z or y+z position Q) was queued before these results. Iteration 3
combines low w_G (0.01, 0.003) with higher w_Q, and tries rho_scale below 3
(lower final G) instead of lower w_G.

## Iterations 2-3 and an environment change (15:42-15:46)

While the iteration-2/3 batch ran, the example itself changed (not by the
tuning harness):

- `urdf/cube/cube_controller.sdf`: C3 cube mass 1.0 -> 0.1 kg (now equal to
  the sim cube; the file's header comment still says 1.0 kg).
- `urdf/cube/cube.sdf`: inertia rounded, orientation-marker visuals removed,
  collision now the filleted `cube.obj` hull.
- `parameters/sampling_c3plus_options.yaml`: admm_iter 3 -> 4, N 5 -> 4,
  planning_dt 0.05 -> 0.03, w_G 0.1 -> 0.01.

Every run from iteration 2 on uses the 0.1 kg C3 model (the sdf is read live);
iteration 1 used 1 kg. The i2/i3 option files still had admm 3 / N 5 /
dt 0.05. The proof: `i3_wG001_rep` is byte-identical to `i1_wG001` (the
stage-a success) but now fails (cube moves 7 mm), and planned ground support
dropped from 9.5 N to 1.0 N in every run (= 0.1 kg x g).

Iteration 2/3 results (0.1 kg model, admm 3, N 5, dt 0.05; 1 run each):

| opts | a | b |
|---|---|---|
| i2_wQ500 / wQ1000 / wQ200_qz / wQ200_qyz | fail: cube moves under 1 cm, EE contact 3-4% of solves, EE sinks to the table (z -0.010) | fail: cube 4-5 cm up, stalls |
| i3_wG001_rep / wG001_rho2 | fail (same as above) | fail |
| i3_wG0.003_wQ200 | fail: 4 cm, then yaw 37 | 4.1 cm: reaches the landing (z 0.067) but y 0.201 |
| **i3_wG0.003_wQ500** | 6.5 cm, yaw 30 | **0.4 cm, success at 2.9 s** (tilt during climb 23 deg), ends rot 6.2 deg |

**What went wrong:** with the light model, stage-a failures share one pattern:
the EE dives to the table (z -0.010) beside or under the cube and almost never
touches it. That is an EE-height problem, not a push-strength problem. The
planned u is about 0.6 N, enough for a 0.1 kg cube (0.2 N of friction), but
C3 doesn't plan contact. In stage b, very low w_G (0.003) with high w_Q (500)
climbs the incline in under 3 s. So the light model makes stage b easy and
stage a the hard case.

**Plan:** rebase on the current example (`opts/base2.yaml` = the yaml as of
15:46: admm 4, N 4, dt 0.03, w_G 0.01) and re-tune from there.

## Iteration 5: re-tune on the current example (`base2`)

1 run each; base2 = admm 4, N 4, dt 0.03, w_G 0.01, w_Q 50, 0.1 kg model.

| opts | a: err / yaw | b: err / time to success |
|---|---|---|
| i5_base2 | 16.9 cm / 2 (cube untouched, EE contact 2%) | 18.9 cm, cube tips 33 deg at the lip |
| i5_wQ200 | 16.7 cm | 19.0 cm |
| i5_wG003_wQ200 | 13.1 cm / yaw 30 | 5.9 cm (on the landing, short in y) |
| i5_wG003_wQ500 | 5.8 cm / yaw 28 | **0.3 cm, 4.6 s, held** |
| i5_wG001_wQ500 | **0.7 cm but yaw 15.7 (fails the 0.1 rad test)** | **0.2 cm, 3.3 s, held** |

**What went wrong:**

- Stage b is solved by low w_G (0.001-0.003) with high w_Q (500): consensus
  weak enough that C3 plans a sustained push (lambda_ee 0.7-1.0 N vs 0.2 N at
  base2), and position cost large enough to beat the quaternion cost while
  the cube is pitched on the incline (tilt peaks 13-15 deg, then it lands flat).
- Stage a now fails on *orientation*. At t = 0 the plan already moves the cube
  +3 cm in x and +4.5 cm in y in 0.12 s, driven by adhesive cube-ramp lambda
  (-0.3 to -1.0 N summed) across the 3.5 cm gap. The EE "follows" the ghost
  motion to the cube's +x corner (EE x up to 0.41 vs cube 0.355), and the
  off-center push yaws the cube 15-30 deg. Lowering w_G frees the EE push
  but equally frees these ramp ghosts.

**Plan (iteration 6):** per-type G. Keep EE G (20) and ground G (50) at the
low global w_G, and raise only the cube-ramp G (g_lambda 500/5000,
g_eta 100/1000, i.e. x10/x100), so ramp lambda stays at its projection (0
when the cube is away from the ramp) while the EE contact stays free. Also
ground+ramp x10/x100 in case ghost ground forces (e.g. table support under
the climbing cube) matter. At w_G 0.003 and 0.001, w_Q 500.

## Second environment change (15:54): U for ground/ramp

The user changed `u_lambda_list` for the cube-ground and cube-ramp rays from 10
to 1 (= u_eta) and `w_U` 0.5 -> 1. The C3+ projection keeps lambda if
`sqrt(u_lambda) lambda > sqrt(u_eta) eta`. With u_lambda = 10 it was biased by
sqrt(10) toward "in contact", so the ramp contacts were projected as active
across a 3.5 cm gap. Then the final-QP scaling (final_aug) went on eta
instead of lambda, which leaves the adhesive ramp lambda unpenalized. That
is exactly the stage-a ghost force seen in iterations 0-5. The
iteration-6 batch (per-type ramp G, built for the old U) was stopped after
one partial run and discarded (`opts/old_U/`). (`u_lambda_position_list` now
starts with a single 1; it is unused because the controller is always in
pose mode.)

`opts/base3.yaml` = the yaml as of 15:54. Iteration 7 re-runs the informative
settings on it.

## Iteration 7: base3 (new U), 1 run each

| opts | a: err / yaw | b: err / t_succ |
|---|---|---|
| i7_base3 | 17.0 cm (untouched) | 18.8 cm (tips 32 deg at the lip) |
| i7_wQ500 | 16.6 cm | 18.8 cm |
| i7_wG01_wQ500 | 16.3 cm | 18.5 cm |
| i7_wG003_wQ200 | 9.7 cm / yaw 30 | 6.0 cm |
| i7_wG003_wQ500 | 5.3 cm / yaw 25 | **0.1 cm / 3.2 s** |
| i7_wG001_wQ500 | **0.5 cm / yaw 13.7 (fails rot)** | **0.1 cm / 3.2 s** |

**What went wrong:** almost identical to iteration 5, so the U fix alone did
not remove the stage-a ghost. Planned cube-ramp lambda is still -0.2 to -1.1 N
with the cube 3.5-4 cm away from the ramp. In i7_wG001_wQ500 the plan keeps a
persistent +9 mm x cube drift even at rest at the goal. The EE drifts
+x after it (0.355 -> 0.364) while the cube approaches the goal, the push
goes 1.4 cm off-center, and yaw jumps 3 -> 12 deg between t = 1.5 and 2.0 s.
Magnitudes: in the final QP the ramp lambda penalty is
w_G g rho^4 final_aug = 0.001 x 50 x 81 x 10 = 40 (scaled-lambda units),
while object position Q is w_Q x 200 = 1e5, so a few mm of ghost-driven
progress is far cheaper than the ghost force. The global w_G can't rise,
because the EE contact needs the same low consensus to plan pushes.

**Plan (iteration 8):** per-type G at w_G 0.001, w_Q 500. Ramp
g_lambda / g_eta x10 (500/100), x100 (5000/1000), x1000 (50000/10000). A
lambda-only ramp x100 (eta unchanged), since the ghost is on the lambda
side. And ramp x100 at w_G 0.003. Stage b must still climb, where the ramp
contacts are real.

## Iteration 8: per-type ramp G (w_G 0.001, w_Q 500), 1 run each

| opts (ramp g_lambda / g_eta) | a: err / yaw / EE contact | b: err / t_succ |
|---|---|---|
| i8_r10 (500/100) | 12.3 cm / 13 / 7% | 0.4 cm / 2.9 s |
| i8_r100 (5000/1000) | 16.8 cm / 4 / 3%, lambda_ee -1.6 | 1.1 cm / 3.6 s (yaw 6, not held) |
| i8_r1000 (50000/10000) | 16.4 cm / 7 / 2%, lambda_ee -2.0 | 8.9 cm |
| i8_wG003_r100 | 16.2 cm / 7 / 2%, lambda_ee -1.9 | 0.5 cm / 2.5 s |
| **i8_rl100 (5000/10, lambda side only)** | 1.1 cm / **yaw 19** / 98% | 0.5 cm / 3.0 s |

**What went wrong:**

- Pinning ramp lambda AND eta (r100, r1000) removes the ramp ghost (planned
  ramp lambda 0.0), but the ghost moves to the EE contact. lambda_ee goes to
  -1.6 / -2.0 N (adhesive), the EE dives to the table (z -0.010) and touches
  the cube in 2-3% of solves. That is the iteration-1 pattern again: the
  contact with the least consensus absorbs the hallucination.
- Pinning only the ramp lambda side (rl100) removes the ramp ghost and keeps
  a clean push (EE x 0.355-0.357, cube at ~10 cm/s). But yaw still appears
  when the cube decelerates near the goal (t 1.5-2.0 s: EE x 0.357 -> 0.366,
  yaw 2 -> 13 deg). The plan carries a persistent +7 mm cube x drift over the
  horizon even with zero ramp force, and the EE follows that drift off-center.
  So the yaw is not (only) the ramp ghost.

**Plan (iteration 9):** penalize the cube's planned lateral (x) motion so the
EE stays centered. Object position Q in x 200 -> 1000 / 5000 (y and z
unchanged), with and without rl100, and object linear velocity Q
0.05 -> 1 to damp the deceleration.

## Iteration 9: object x-position Q (w_G 0.001, w_Q 500), 1 run each

| opts | a: err / rot / t_succ | b: err / rot / t_succ |
|---|---|---|
| i9_qx1000 (no ramp change) | 0.2 cm / 2.9 / 2.3 s | 2.8 cm / **yaw 24** / - |
| i9_rl_qx1000 | 0.2 cm / 5.1 / 2.2 s | 3.1 cm / yaw 15 / - |
| i9_rl_qx5000 | 0.2 cm / 3.3 / 2.8 s | fail: cube yaws 64 deg at the lip |
| **i9_rl_qx1000_qv1** | **0.2 cm / 4.6 / 2.0 s, held** | **0.1 cm / 0.4 / 3.7 s, held** |

**Learned:** a larger object-x Q (200 -> 1000) removes the planned lateral drift
in stage a, so the EE stays centered behind the cube and the yaw stays under
5 deg in every variant. That fixes stage a. In stage b, x is lateral to the
climb (-y). Without extra damping the cube reaches the landing but yaws 15-24
deg on the way up, because the climb pushes it fast over the lip. Q x 5000 is
too stiff: C3 then prefers rotating the cube to translating it in x, and the
cube yaws 64 deg at the lip. Object linear velocity Q 0.05 -> 1 slows the
climb (success 3.7 s vs 2.5-3.2 s before) and keeps the yaw at 0.4 deg.

**Plan (iteration 10):** repeatability. 3 more runs of i9_rl_qx1000_qv1, and
2 runs each of its velocity-Q neighbors (0.3, 3).

## Iteration 10: repeatability of i9_rl_qx1000_qv1 (+ object velocity Q neighbors)

| opts | a (successes) | b (successes) |
|---|---|---|
| i9_rl_qx1000_qv1 (qvel 1) | **4/4** (t_succ 1.8-2.0 s, rot 2.6-4.6) | 2/4: 0.1 cm/3.7 s, 1.0 cm/2.5 s; misses: 1.7 cm with yaw 7.6, and a flip (tilt 111 deg) |
| i10_qv03 | 2/2 | 1/2 (miss: yaw 13.8) |
| i10_qv3 | 2/2 (one with hold 0.81, rot 5.8) | 0/2 (too slow / yaw 17) |

**What went wrong (stage b flip, b_3):** identical to the good run up to
t = 0.3 s. Then C3 planned a short downward EE force (u_z -0.16), the ball
dropped to z 0.020 on the cube's back face, and the cube pitched front-up
(+13 deg roll). From there the EE kept rising faster than the cube (EE z
0.118 vs cube 0.072 at 2.5 s), rode over the top face and lost the cube,
which slid back and flipped. Part of the upward pull comes from w_Q itself:
`q_vector` scales the EE terms too, and the goal generator's EE target sits
12 cm above the cube. At w_Q 500 that pull is 0.01 x 500 = 5 (10x the
example's 0.5), and EE velocity damping is 5 x 500 = 2500.

**Plan (iteration 11):** keep the object position/velocity weights identical
to the candidate (w_Q x q = 5e5 / 1e5 / 6e4 position, 500 velocity) but lower
w_Q, so the EE terms shrink: w_Q 250 (q x2) and w_Q 100 (q x5). 3 runs per
stage each.

## Iteration 11: same object weights, lower w_Q (3 runs per stage)

| opts | a | b |
|---|---|---|
| i11_wQ250 (q x2) | 3/3 (t_succ 1.9 s, rot 2.6-3.6) | 3/3 (t_succ 2.5-3.2 s, peak tilt 14-22) |
| **i11_wQ100 (q x5)** | **3/3 (t_succ 1.8-1.9 s, rot 2.3-3.2)** | **3/3 (t_succ 2.4-2.6 s, peak tilt 13-18, final rot 0.3-1.2)** |

**Learned:** with the object weights fixed, shrinking the EE share of Q
(the EE target 12 cm above the cube and the EE velocity damping) removes the
stage-b instability: the EE no longer climbs over the cube, the peak pitch on
the incline drops, and every run succeeds. w_Q 100 is slightly faster and
flatter than 250.

**Plan:** 5 more runs per stage of i11_wQ100 (8 total) before adopting it.

## Iteration 12: 8 runs per stage of i11_wQ100

- Stage a: **8/8** (t_succ 1.8-1.9 s, final error 0.2 cm, yaw 2.3-3.5 deg).
- Stage b: **6/8** succeed at the end of 10 s (t_succ 2.4-2.8 s, error
  0.3-0.9 cm, rot 0.3-3.0 deg). 7/8 reach success at some point. The two misses
  land on the first landing within 0.9 / 1.4 cm, but with yaw 6.0 / 9.5 deg
  (the threshold is 5.7 deg). b_7 succeeded at 2.6 s and then drifted to 6.0 deg.

**What went wrong (misses):** a residual yaw picked up during the climb is
not corrected on the landing. Once the cube is centered, rotating it needs an
off-center push, and the quaternion cost (fixed weight 1000) is small next to
the position weights, so C3 holds instead.

(Note: `opts/base3.yaml` was copied after a further user edit and has w_G 2,
so the `i7_base3` row ran at w_G 2. All other i7+ variants set w_G themselves.)

## Iteration 13: candidate on the live yaml (16:03)

The example yaml changed again (user): `g_x` and `g_u` 0 -> 1, w_G 0.5,
EE g_lambda/g_eta 60/50. w_G and the g lists are tuning knobs, so the
candidate sets them. g_x/g_u = 1 is not a tuning knob, so it is kept.
`opts/i13_live_wQ100.yaml` = live yaml + candidate knobs (differs from
i11_wQ100 only in g_x/g_u). 4 runs per stage.

Results (4 runs per stage): stage a **4/4** (t_succ 1.8-1.9 s, yaw 2.4-2.9);
stage b **3/4** (t_succ 2.4-2.5 s). The miss has the iteration-12 failure mode:
it lands at 1.1 cm with 6.6 deg yaw. Same as on base3, so g_x/g_u = 1 doesn't
change the outcome.

## Final: written to `parameters/sampling_c3plus_options.yaml`

Changed (relative to the yaml as of 16:03; everything else is the user's):

| knob | before | after | why |
|---|---|---|---|
| w_G | 0.5 | 0.001 | the EE contact starts 1 cm away; only weak consensus lets C3 plan a push instead of an adhesive / no-contact plan (it 1, 5, 7) |
| g_lambda ramp (rays 20-35) | 50 | 5000 | with w_G that low, cube-ramp lambda goes adhesive across the 3.5 cm gap and drags the planned cube +x; pinning only the lambda side removes the ghost and keeps the push (it 8). Pinning eta too moves the ghost to the EE |
| g_lambda / g_eta EE (rays 0-3) | 60 / 50 | 20 / 20 | uniform with the other types' low consensus (the value used in all tuning) |
| w_Q | 50 | 100 | position progress must beat R, G and the fixed quaternion cost on the incline (it 2, 5) |
| q object position | 200, 200, 120 | 5000, 1000, 600 | x (lateral in stage a) 5x the push axes: stops the planned lateral drift that pulled the EE off-center and yawed the cube (it 9) |
| q object linear velocity | 0.05 | 5 | damps the climb over the lip (stage-b yaw 15-24 deg without it, it 9) |
| rho_scale, final_aug, g_eta ground/ramp, g_lambda ground | 3, 10, 10/10, 50 | unchanged | |

Moving the gain from w_Q into q (w_Q 500 -> 100 with q x5) keeps the object
weights but shrinks the EE share of Q. The goal generator's EE target is 12 cm
above the cube, and at w_Q 500 that pull made the EE ride over the cube on
the incline (it 10-11).

Validated outcome (12 runs per stage over base3 + live yaml):
stage a **12/12**, stage b **9/12** ending in success (12/12 reach it; the
misses are 6-9.5 deg of residual yaw on the landing, positions within 1.4 cm).

Open issue: residual yaw on the stage-b landing is not corrected (see
iteration 12). Options outside this knob set: the quaternion weight, or the
goal generator's EE target height.

---

## Iteration 14 (follow-up): EE oscillation, cube falls off the ramp

User report: large EE oscillations, cube falls off the ramp.

**Parameter check:** the live `sampling_c3plus_options.yaml` differs from the
validated `i13_live_wQ100` only in admm_iter 4 -> 3 and N 4 -> 5 (user edit,
16:20, after the tuning was written). Every other file the trials read
(controller/goal/osc/progress/reposition params, ramp_pose, ramp/cube sdfs,
OSQP files) was last modified before the first trial (15:27). The stage copies
differ from the example only in the cube/EE start and goal. The live file
still passes a/b (2/2 each).

**What went wrong:** EE jitter (RMS of EE velocity minus its 10-solve mean)
during the stage-b climb is 31-36 mm/s with the tuned set vs 11 at the
original baseline. The new part is lateral: x 12.8 mm/s vs 0.9, a ~3 Hz
oscillation of +/-0.08 m/s (about +/-4 mm), with planned u_x flipping sign in
phase. The tuned set shows it at both admm 4/N 4 and admm 3/N 5, so it comes
from the tuning, not the admm/N edit. Likely cause: object x-position weight
w_Q x q = 5e5 makes C3 chase mm-level lateral errors every solve. The
one-incline stages tolerate +/-4 mm (the 10 cm ramp leaves 1 cm per side for
the 8 cm cube), but a longer climb does not.

New **stage c** (first landing -> top platform, i.e. the example's goal
position, identity orientation, 15 s) reproduces the report with the live
file. The EE swings x 0.471 <-> 0.488 on the second incline, the cube yaws 11
deg at 3.5 s, and by 5.5 s it is at x 0.514 (ramp edge 0.53) and tips over the
side (roll -13, pitch 21, yaw 51). `analyze.py` now also reports `jit x/z`
(mm/s) and `xdev` (max |cube x - goal x|).

**Plan:** on the live file (admm 3, N 5), damp the lateral loop: object x
position 5000 -> 2000; object x velocity 5 -> 50; w_G 0.001 -> 0.003 (more
consistent plans between solves); x position 1000 + x velocity 20. Stage c
first (2 runs each), then re-check a/b.

### Iteration 14 results (stage c, live file admm 3 / N 5, 2 runs each)

| opts | stage c outcomes | jit x (mm/s) |
|---|---|---|
| live_1620 (tuned set) | 1 falls off (tips over the side at 5.5 s); 1 reaches the top, 1.3 cm / yaw 9 | 27-37 |
| j1_qx2000 | 1 near (1.9 cm / yaw 8), 1 falls | 26-30 |
| j1_vx50 (object x velocity 50) | yaw 16 on top; 1 stuck | 25-34 |
| j1_wG003 | both stall on incline 2, yaw 30-33 | 27-37 |
| j1_qx1000_vx20 | **1 success (7.3 s)**, 1 falls | 28 |
| i13_live_wQ100 (admm 4 / N 4) | 1 falls (yaw 84), 1 near (1.2 cm / yaw 7) | 28-36 |
| j2_qang1 / j2_qang5 (object angular velocity 1 / 5) | 0/4, worse (stall or fall) | 23-37 |
| j3_gee100 (EE G x5) | 0/2, both fall | 46-49 |
| j3_gee500 (EE G x25) | 1 near (1.4 cm / yaw 12), 1 falls | 14-40 |
| j3_wQ300 (w_Q 300, object q / 3) | 0/2 by yaw (22-48), **jitter halved** | 12-13 |

**Learned:** the lateral jitter tracks weak consensus (w_G 0.001-0.003)
together with the cube actually moving. Every stalled run, at any w_G, has
under 1 mm/s; every climbing run has 2-15 mm/s on stage b. Across all
tuning runs it grows with object x weight. The admm/N edit is not the cause
(admm 4 / N 4 fails stage c the same way). Object-x and angular damping
don't remove it. Raising w_Q (with object q scaled down so object weights stay
the same) triples EE velocity damping and halves the jitter, but the cube
still yaws on the long climb.

**New rule (user):** object position Q x and y must be identical. The tuned
set (x 5000, y 1000) violates it, so it is being re-tuned. `mkopt.py`
asserts qpos x == y.

**Plan (iteration 15):** equal x/y position Q on the live file, all three
stages: w_Q 100 with q 1000/1000/600 and 5000/5000/600; w_Q 300 (more EE
damping) with q 333/333/200 and 667/667/200 (object velocity 1.667).

## Iteration 15: equal x/y object position Q (live file), 1 run per stage

| opts | a | b | c | jit x a/b/c |
|---|---|---|---|---|
| k1_q1000 (w_Q 100, 1000/1000/600) | 0.4 cm, yaw 7.4 (rot fail) | ok 2.6 s | 5.7 cm, yaw 17 (off-center, x 0.526) | 2/3/30 |
| k1_q5000 (w_Q 100, 5000/5000/600) | ok | yaw 17 | cube never moves | 16/24/0 |
| **k1_wQ300_q333** (w_Q 300, 333/333/200, vel 1.667) | 0.3 cm, yaw 7.0 (rot fail) | ok 2.6 s | **ok 7.1 s, yaw 0.3** | 0.6/2.6/10 |
| **k1_wQ300_q667** (w_Q 300, 667/667/200, vel 1.667) | ok 2.1 s | ok 2.7 s | 1.5 cm, yaw 10.6 | 0.5/3.2/21 |

**Learned:** with x = y, a high push-axis weight (5000) makes jitter return
(16-24 mm/s on a/b) and stage c stalls. w_Q 300 with modest object q gives
the lowest jitter so far (0.5-3 mm/s lateral on a/b): EE velocity damping
(5 x w_Q) is what calms the loop. The remaining failures are yaw (7-11 deg).

**Plan (iteration 16):** 2 more runs per stage of q333, q667 and the
midpoint q500.

## Iteration 16: repeats (3 runs per stage, live file)

| opts (w_Q 300, vel 1.667) | a | b | c | cube fell off |
|---|---|---|---|---|
| q333 (333/333/200) | 0/3: 0.3 cm but yaw 7.0-7.5 | 3/3 | **3/3** (7.1-7.4 s) | 0/9 |
| q500 (500/500/200) | 1/3: yaw 5.7-6.1 (threshold 5.73) | 3/3 | 2/3 (miss: yaw 5.9) | 0/9 |
| q667 (667/667/200) | **3/3** | 2/3 (miss: yaw 11) | 1/3 (misses: yaw 11) | 0/9 |

**Learned:** w_Q 300 with equal, modest x/y Q fixes the oscillation/falls:
0 of 27 runs lost the cube; lateral jitter on a/b is 0.5-3.5 mm/s (vs
12-36 before). What remains is a yaw trade-off: a higher x/y weight helps
stage a (the push stays centered) and hurts the long climb in stage c.
Stage-a yaw is systematic (7 deg at q333), not noise.

**Plan (iteration 17):** on q500, attack the stage-a yaw source (adhesive ramp
lambda dragging the planned cube +x) with ramp g_lambda 20000 / 50000. Also
object velocity Q 1.667 -> 3.333 (velocity damping reduced climb yaw in
iteration 9). 2 runs per stage.

## Iteration 17: q500 variants (2 runs per stage)

| opts (w_Q 300, 500/500/200) | a | b | c |
|---|---|---|---|
| k3_q500_r20k (ramp g_lambda 20000) | 0/2 (yaw 6.0-6.2) | 1/2 (yaw 9.3) | 1/2 (yaw 8.8) |
| k3_q500_r50k (ramp g_lambda 50000) | 0/2 (yaw 6.0-6.1) | 2/2 | 0/2 (yaw 13-14, one off-center at x 0.524) |
| **k3_q500_v333 (object velocity 3.333)** | **2/2 (yaw 4.8-5.2)** | **2/2** | **2/2 (7.0-7.1 s)** |

**Learned:** the stage-a yaw is not ramp-ghost-limited anymore (ramp G x4/x10
changes nothing in a and hurts c). Object velocity damping
(w_Q x qvel = 500 -> 1000) is the lever: it slows the cube's approach so the
push stays centered (a) and keeps the long climb straight (c).

## Iteration 18: validation of k3_q500_v333 (6 runs per stage)

- a: **2/6** at the end. All 6 are within 0.2 cm; the four misses end at yaw
  6.0-6.3 deg (threshold 5.73), so they are marginal.
- b: **6/6** (t_succ 2.5-3.2 s, rot 0.5-5.0).
- c: **5/6** (t_succ 6.9-7.1 s); the miss is 1.0 cm with yaw 6.4.
- No run lost the cube (0/18). Lateral jitter is 0.4-2.4 mm/s on a/b and
  7-18 on c (vs 25-37 for the earlier tuned set).

**Plan (iteration 19):** stage-a yaw was lower with x/y 667 (3.9-5.1 deg),
so combine 667/667/200 with object velocity 3.333; and 500/500/200 with
object velocity 5. 3 runs per stage.

## Iteration 19 (3 runs per stage)

| opts (w_Q 300) | a | b | c |
|---|---|---|---|
| k5_q500_v5 (500/500/200, velocity 5) | 3/3 (yaw 4.2-5.1) | 2/3 (miss: yaw 6.1) | 2/3 (miss: 2.8 cm, yaw 12) |
| **k5_q667_v333 (667/667/200, velocity 3.333)** | **3/3 (yaw 4.2-4.8)** | **3/3 (rot 0.4-0.7)** | 2/3 (miss: 1.0 cm, yaw 8.0) |

**Plan:** 3 more runs per stage of k5_q667_v333 (6 total).

## Iteration 20: validation of k5_q667_v333 (6 runs per stage)

- a **6/6** (yaw 4.2-5.3, t_succ 1.8-2.1 s)
- b **6/6** (rot 0.1-4.1, t_succ 2.5-2.7 s)
- c **3/6** (t_succ 7.6-7.8 s); misses 1.0 / 2.9 / 3.3 cm with yaw 8 / 15.5 /
  13.6. No falls, but lateral jitter on c is still 11-21 mm/s.

## Iteration 21: w_R (now allowed), on k5_q667_v333

| w_R | a | b | c (2 runs) | jit x on c |
|---|---|---|---|---|
| 0.1 (k5) | 6/6 | 6/6 | 3/6 | 11-21 |
| 1 | ok | ok | 0/2 (yaw 6.1-6.7, 0.9-1.1 cm) | 18-20 |
| 3 | ok | ok | 0/2 (yaw 8-15) | 16-20 |
| 10 | ok, but the EE sinks to the table (z -0.010) | ok | 0/2 (yaw 7-15) | 17 |

**Learned:** input cost does not damp the lateral loop. The jitter is in the
planned EE *velocity/position* sequence (the OSC tracks the FOH plan), not in
u, so penalizing u only makes C3 lean more on hallucinated contact forces.

## Iteration 22: EE acceleration cost (new option)

User suggestion. The c3 patch `C3::AddAccelerationCost` (weight
sum_i |v[i+1] - v[i]|^2) was whole-velocity-block only. Changes (default
behavior unchanged):
- `tools/workspace/c3/acceleration_cost.patch`: allow a leading sub-block
  (`n_q + n_v <= n_x`);
- `LLMC3Controller::set_acceleration_cost(weight, num_velocities = -1)`;
- `SamplingC3Options::ee_acceleration_cost` (optional; unset/0 = off), which
  `franka_LLM_c3_controller` applies to the EE's 3 velocities.

Sweep on k5_q667_v333: weight 100 / 1000 / 10000 (EE velocity Q is
5 x w_Q = 1500 per (m/s)^2 for scale).

| ee_acceleration_cost | a | b | c (2 runs) | jit x on c |
|---|---|---|---|---|
| 100 | ok (yaw 4.6) | ok (3.7 s) | **2/2** (7.5 s, yaw 0.4-3.3) | 12-16 |
| 1000 | ok (yaw 3.8) | yaw 6.0 (miss) | 0/2: cube creeps +x 25-35 mm, yaw 16-21 | **1.8-2.2** |
| 10000 | ok but slow (4.3 s, yaw 0.3) | never touches the cube | 0/2: too sluggish, the cube slides back down | 5 |

**Learned:** the acceleration cost removes the lateral EE jitter (1000: 2 mm/s
on c vs 15-20), but with it goes the EE's lateral correction. The cube then
drifts sideways and yaws on the long climb. So part of the "jitter" was
corrective motion. 100 is too weak to change the jitter.

**Plan (iteration 23):** 300; and 1000 with stronger, equal x/y position Q
(1000/1000/200) so the correction survives the damping.

## Iteration 23

| opts | a | b | c | jit x on c |
|---|---|---|---|---|
| n2_acc300 (q 667) | ok (yaw 4.1) | ok | 1/3 (yaw 5.3 ok; 6.8 and 16.8 misses) | 8-15 |
| n2_acc1000_q1000 (acc 1000, q 1000/1000/200) | ok (**yaw 1.4**) | ok | 2/3 (miss: yaw 19, 4 cm) | **3-10** |

**Learned:** the acceleration cost plus stronger (equal) x/y position Q
keeps the lateral correction while removing most of the jitter. Stage a
yaw is the best so far (1.4 deg).

**Plan:** validate n2_acc1000_q1000 to 4 runs of a/b and 6 of c.

## Iteration 24: validation of n2_acc1000_q1000

| | a | b | c | jit x on c | fell off |
|---|---|---|---|---|---|
| n2_acc1000_q1000 | 4/4 (yaw 1.4-2.5) | 3/4 (miss: yaw 7.4) | 3/6 (misses: yaw 15-19 / one stall on incline 2) | 3-10 | 0 |
| k5_q667_v333 (no acc) | 6/6 | 6/6 | 3/6 | 11-21 | 0 |

When writing it to the example, the yaml had changed again (user, after
16:20): planning_dt 0.03 -> 0.05, w_R 10, object position Q 5000/5000/600.
Nothing was overwritten. planning_dt is not a tuning knob, so the candidate
is re-tested on top of the current file (`opts/p1_mine_dt05.yaml` differs
from n2_acc1000_q1000 only in dt), alongside the current file as-is
(`opts/live_now.yaml`).

Results at planning_dt 0.05 (current file, 16:30):

| opts | a | b | c | jit x (a / c) |
|---|---|---|---|---|
| live_now (user: w_R 10, q 5000/5000/600, ...) | 0/1 (yaw 11) | 0/1, **falls off** | 0/2, **both fall off** | 23 / 34-37 |
| p1_mine_dt05 (n2_acc1000_q1000 knobs, dt 0.05) | 2/2 | 0/2, **both fall off** (knocked off the side at the lip) | 1/2 (one falls) | 12-14 / 23-28 |
| n2_acc1000_q1000 (same knobs, dt 0.03) | 4/4 | 3/4 | 3/6, 0 falls | 0.2-0.3 / 3-10 |

**What went wrong:** planning_dt 0.05 alone brings back the oscillation and
the falls. With identical knobs, lateral jitter goes up about 40x on stage a
(0.3 -> 13 mm/s), and stage b goes from 3/4 to 0/2 with the cube knocked
off the ramp. Interpretation: at dt 0.05 each knot spans 50 ms, so the first
planned EE step (what the OSC's FOH reference tracks next) is larger and
coarser. The weak-consensus plans (w_G 0.001) then flip the lateral step
direction between solves at ~3 Hz with larger amplitude. The ±1 cm side
margin on the ramp does not tolerate it.

Open decision for the user: dt is not a tuning knob. Every passing result
since iteration 5 is at dt 0.03.

## Iteration 25 — installed (user: "dt 0.05 is not a requirement")

`opts/n2_acc1000_q1000.yaml` copied verbatim to
`parameters/sampling_c3plus_options.yaml` (snapshot `opts/final_installed.yaml`).
Relative to the user's 16:30 file: planning_dt_position/pose 0.05 → 0.03,
w_Q 100 → 300, w_R 10 → 0.1, object position Q 5000/5000/600 → 1000/1000/200,
object linear velocity Q 5 → 3.333, new `ee_acceleration_cost: 1000`.

Confirmation run from the installed file (1 rep):

| stage | err | t_succ | hold | yaw | jit x/z | xdev | result |
|---|---|---|---|---|---|---|---|
| a | 0.1 cm | 2.0 s | 1.00 | 1.5° | 0.2/0.4 | 1.2 mm | pass |
| b | 0.8 cm | 2.8 s | 0.00 | 6.3° | 2.2/6.1 | 11.7 mm | reached, then drifted to 6.3° yaw (> 5.73° threshold) |
| c | 0.3 cm | 9.2 s | 1.00 | −1.2° | 7.5/16.1 | 3.1 mm | pass, no fall |

Consistent with iteration 23/24 (a 4/4, b 3/4, c 3/6, 0 falls). Remaining
weakness: residual yaw after the climb (b, and c's misses) — position always
converges, the cube never left the ramp.

## Iteration 26 — ramp widened to 0.20 m (user request)

Mesh y doubled (ramp.obj, ramp_convex_0..5.obj: y in [-0.10, 0.10]). Widening
about the old centerline would put the near edge at x = 0.38 and the example's
cube start (x up to 0.395, y = 0.20) inside the first landing, so the near edge
stays at x = 0.43: ramp_pose x 0.48 -> 0.53 (spans x = [0.43, 0.63]); example
goal 0.48 -> 0.53 (top-platform center). New stages b2/c2 = b/c on x = 0.53
(a unchanged; a/b/c kept for the old runs).

Installed params (opts/wide_installed.yaml, = n2_acc1000_q1000), 2 reps:

| stage | pass | notes |
|---|---|---|
| a | 2/2 | unchanged (ramp not involved) |
| b2 | 2/2 | yaw 2.0-4.5°, held |
| c2 | 0/2 strict | both on the top platform at 0.9/1.6 cm, yaw 6.0/8.3° (> 5.73°); no fall, xdev 11-17 mm (side margin is now 6 cm) |

Same residual-yaw miss as narrow c; falls are no longer a risk with a 6 cm side
margin. Not re-tuned.

## Iteration 27 — side rails (user request)

urdf/make_rails.py writes ramp_rail_0..11.obj (one convex prism per profile
segment and side: 5 mm thick, just outside the deck at |y| = 0.100-0.105, from
the table to 0.03 m above the deck) and ramp_rails.obj (visual); ramp.sdf adds
them as collisions on the ramp body, so the sim, the C3 LCS (cube-ramp group:
8 spheres x 18 pieces, one contact per sphere) and the LLM prompt geometry all
include them. Standalone Drake check (cube flung sideways on landing 1): with
rails it stops at y = 0.06 (cube face on the rail) for 0.6-2 m/s; without
rails it falls off at >= 1 m/s.

Installed params (opts/rails_installed.yaml), 2 reps:

| stage | pass | notes |
|---|---|---|
| a | 2/2 | unchanged |
| b2 | 1/2 | b2_0 reached at 2.9 s, final yaw 6.0° (just over 5.73°) |
| c2 | 2/2 | 0.2/0.3 cm, yaw 0.6/1.1° |

Max lateral deviation 4-14 mm, so the cube never reached a rail (60 mm away);
solve period unchanged at 20 ms. Results are within run-to-run spread of
iteration 26 (rails don't change behavior when not touched).

## Iteration 28 — rotation (user: "the block_ramp c3 parameters are not rotating the cube")

None of stages a/b/c/b2/c2 asked for an orientation change, so rotation was
never tuned. New stages (make_stages.py): r90 / r180 = in-place yaw +90 / +180
at the example start (0.355, 0.20) on the table, EE 1 cm off the -y face and
2.5 cm right of center so a +y push turns the cube CCW; 10 s / 15 s.
analyze.py now measures rot against the stage's goal quaternion
(stage.yaml goal_quat_wxyz) and prints maxyaw; stage.yaml carries the duration.

Installed params (rot_base): r90 42° (×2), r180 63-70°. Timeline: the first
push turns the cube ~33° in 1 s, then it STALLS; the EE stays in contact on
the -y face 1.5-2.6 cm off center (a fine lever arm), but the plan's EE force
is ~0 and the EE barely moves. Plan dump at the stall: C3 predicts the cube
turning 20-25° in 0.12 s with lam_ee ~ 0 -> the predicted rotation comes from
hallucinated forces (ground friction rays; when ground g_lambda is pinned it
migrates to adhesive (negative) EE rays). The plan believes the cube will
turn by itself, so it never commands a push.

Screens (r90, 1 run each, final yaw):
- w_Q 100/30: 59/65; qpos 300/100: 49/54 (contact drops at low w_Q)
- ground g_lambda 500/5000: 47/29; +EE g_lambda 100/500: 42/35/33; EE 500 +
  ground 50: never touches the cube
- w_G 0.003/0.01/0.03/0.1: 56/69/39/26 (0.01 best of everything)
- object angular-velocity Q 1/10: never touches the cube; +w_G: 23/12
- final_aug 30/100/300 (+ground 500): 52/48/42/55, contact drops
- ee_acceleration_cost 0/100: 43/48 (not the cause)
- object linear-velocity Q 0.05/0.5 with qpos 1000/300/100/50: 43/55/55/55/56
- planning_dt 0.05/0.075 (+w_G 0.01): 46/43/58
- DIAGNOSTIC (not allowed knobs): q_quaternion_dependent_weight 1e4/3e4/1e5:
  50/54/62, EE lets go (contact 0.22-0.29); T_in_hole-like regime (w_G 0.5,
  w_Q 80, q 150, R 6, G 2/1): 7-17.
- Orientation cost checked numerically: the (q-qd)' H(q) (q-qd) block pulls
  yaw monotonically (~2x the true gradient) at every yaw; no dead zone. At a
  180° error its gradient is 0, but lookahead_angle (2 rad) caps the error.

Conclusion: a robust 30-70° plateau per contact episode with any single knob;
the limiter is plan fidelity (ghost-force rotation), not the cost weights.
Nothing installed. Open for the user: (1) rotate over several push episodes
with repositioning in between (the pipeline's normal mode; untested here
because the harness forces C3), (2) allow tuning U (the ground-friction ghost
passes the C3+ projection), or (3) investigate the LCS/projection for why
ground friction can spin the planned cube.
