#pragma once

#include <optional>
#include <string>

#include <drake/common/yaml/yaml_io.h>

#include "c3/multibody/elastoplastic_lcs_factory.h"
#include "c3/multibody/elastoplastic_lcs_factory_options.h"
#include "common/file_utils.h"
#include "examples/sampling_c3/parameter_headers/sampling_c3_options.h"

#include "drake/common/text_logging.h"
#include "drake/common/yaml/yaml_read_archive.h"

using c3::ElastoPlasticContactPairConfig;
using c3::ElastoPlasticLCSFactoryOptions;
using c3::multibody::DeformationModel;
using c3::multibody::GetDeformationModelMapFromString;
using c3::multibody::GetDeformationModelMapToString;

struct ElastoPlasticSC3Options : SamplingC3Options {
  DeformationModel deformation_model;

  // Only applicable for internal contacts.
  std::vector<double> g_internal_slack;
  std::vector<double> g_internal_sigma;
  std::vector<double> u_internal_slack;
  std::vector<double> u_internal_sigma;
  std::vector<double> g_eta_internal_slack;
  std::vector<double> g_eta_internal_sigma;
  std::vector<double> u_eta_internal_slack;
  std::vector<double> u_eta_internal_sigma;

  // T-008: if set (> 0), the cost that ranks samples replaces its node
  // position terms by a full-shape error: at each plan step t,
  //   scale * n_hex_nodes * Q_node(t) * E(S(x_t), target box)
  // where E is the two-sided L2 surface distance (examples/deform/
  // shape_distance.h) and Q_node(t) the node position weight.  A uniform
  // shift d gives E ~ 0.59 d^2, so scale ~ 1.7 costs shifts as the node terms
  // do.  Unset or 0: node position terms, as before.
  std::optional<double> shape_ranking_cost_scale;
  // T-056: rank by the two-sided error of the full particle cloud, moved as
  // the rollout predicts (PredictParticles), instead of by the surface through
  // the reduced nodes.  Holding then costs the same for every sample.
  std::optional<bool> full_shape_ranking_cost;
  // T-057: [a, d0 in m], predict pushes by the measured slide rule instead of
  // the reduced model's node motion (PredictParticles).
  std::optional<std::vector<double>> full_shape_push_slide;
  // T-057: false drops the reduced model's node motion from the predicted full
  // shape: the rollout then only gives the EE's motion, and holding costs
  // exactly the current shape error.  This was needed while the network fell
  // about 8 mm in every rollout; with rest_ground_contacts (T-060) the node
  // motion is accurate and should stay on.  Default true.
  std::optional<bool> full_shape_node_motion;
  // T-060: if true, full_shape_push_slide is added to the node motion (the far
  // field of a dent, for a node motion that only has the sliding).  Default:
  // the slide rule replaces the node motion for pushes.
  std::optional<bool> full_shape_push_slide_adds;
  // T-074: if true, full_shape_push_slide applies only to strokes that start
  // beside the dough, which it was fitted to.  For drags (sideways strokes that
  // start over the dough) in the cross-entropy runs, it doubled the error of
  // the predicted change of T^2 (18.6 against 8.0 mm^2 RMS, 27 early steps,
  // E-247 and E-248).
  std::optional<bool> full_shape_push_slide_beside_only;

  // T-062: if set, C3 (C3+ only) tries to improve the winning primitive of every
  // sample: ADMM starts from the primitive's rollout, i.e. in its contact mode,
  // with G times this factor, and C3's plan replaces the primitive if its
  // ranking cost is lower.
  std::optional<double> c3_refines_primitive;

  // T-061: if true, the full-shape cost of a plan is that of its last knot
  // (times the number of knots, to keep the scale).  The sum over the knots
  // hides strokes that spend most of the 0.25 s reaching the dough: on a stuck
  // bowl run, 19% of the sampled strokes end > 1% better than holding, but only
  // 0.8% are > 1% better in the sum.
  std::optional<bool> full_shape_terminal_cost;

  // T-075: adds this weight times the squared horizontal distance [m^2]
  // between the predicted dough's centroid and the target's to the full-shape
  // error T^2.  T^2 alone starts carving while the dough is still off the
  // target, and a carved dough is not moved any more: after 60 s the moved
  // groove and cross ended 3.5 to 5 mm short, with one groove land 5 to 10 mm low
  // (E-221, E-222).  Unset or 0: T^2 only.
  std::optional<double> full_shape_centroid_weight;

  // T-076: how the dough around the sphere moves in the predicted full shape,
  // instead of full_shape_push_slide and the radial flow under a press:
  // [along, radial, power, softening, table_slip, table_normal, bias].  The
  // first six are FlowField in shape_distance.h; bias [m] times the depth D of
  // the dent is subtracted from T^2, which the smooth field overestimates.
  std::optional<std::vector<double>> full_shape_flow_field;

  // T-061: if true, the EE starts at rest in every sample but the current
  // location.  Otherwise samples inherit the current EE velocity (up to 0.2 m/s
  // while repositioning), and an EE that "holds" there may run into the dough.
  std::optional<bool> samples_start_at_rest;

  // T-066 baseline: replaces the sampled locations and the catalogue of
  // candidate presses and pushes by the cross-entropy method over where the EE
  // starts (touching the dough) and how it moves over the horizon (a straight
  // stroke of at most cem_max_stroke and a feedforward force along it of at
  // most cem_max_force).  Same model, cost and commitment.  cem_rounds rounds
  // of cem_population strokes; the cem_elites best refit a Gaussian, or, with
  // cem_around_elites, each is a center that the next round draws around.  At
  // the current location and the repositioning target only the stroke varies.
  std::optional<int> cem_rounds;
  std::optional<int> cem_population;
  std::optional<int> cem_elites;
  std::optional<bool> cem_around_elites;
  std::optional<double> cem_max_stroke;
  std::optional<double> cem_max_force;

  // T-083: predictive sampling (Howell et al. 2022) at every sampled location,
  // in place of the catalogue of candidate presses and pushes.  A plan is a
  // piecewise linear EE reference with ps_knots knots over the horizon and a
  // feedforward force along it.  Each location rolls out its nominal plan and
  // ps_samples - 1 copies with Gaussian noise (ps_noise [m] on the end of the
  // reference, ps_force_noise [N]) and keeps the best, which is the next
  // nominal, continued with its last velocity.  New locations start from
  // holding still.  Plans are not committed.
  std::optional<int> ps_samples;
  std::optional<int> ps_knots;
  std::optional<double> ps_noise;
  std::optional<double> ps_force_noise;

  // T-071: weights of the learned particle model (see particle_net.h).  If set,
  // strokes are scored by the full shape that it predicts, not by a rollout of
  // the reduced model.  Needs ablate_c3_plan, as it cannot score C3's plans.
  std::optional<std::string> learned_model_file;

  // T-082: OSQP settings for C3's QPs.  Default: the hard-coded
  // solvers/osqp_options_default.yaml (osqp_settings_file is never read).  A QP
  // that hits max_iter is replaced by holding still.
  std::optional<std::string> c3_osqp_settings_file;
  // T-085: solve the QPs of C3+ with c3::RiccatiQP (exact, and factorizations
  // shared by the goals of a location) instead of OSQP.
  std::optional<bool> c3_riccati_qp;
  // T-082: C3's goal for the EE.  If true: where the tool touches the target at
  // p's goal, coming from its side of the dough.  Default: the common EE goal.
  std::optional<bool> ee_target_touches_target;

  // T-060: if true, the dough rests where it is observed: in the LCS, the
  // ground contacts of the 4 lowest support nodes start closed, and those of p
  // and the other nodes start at the gap of the lowest particle.  The MPM dough
  // hovers about 8 mm over the table (particle and grid size), so without this
  // the whole network falls in every rollout.
  std::optional<bool> rest_ground_contacts;

  // T-009: if set, the target shape for the full-shape cost and for the 9th
  // node's C3 target is this closed triangle mesh (Wavefront OBJ, meters,
  // path relative to the working directory, e.g. examples/deform/targets/
  // dent.obj) instead of the box spanned by the fixed node targets.  The hex
  // node targets still come from goal_params (use the mesh's bounding box
  // corners).  See examples/deform/analysis/target_meshes.py.
  std::optional<std::string> target_mesh_file;

  // T-022: optional viscoplastic flow coefficient [N s/m] for every plastic
  // joint (c3 ElastoPlasticLCSFactoryOptions::plastic_flow_damping).  Unset
  // or 0: rate-independent plasticity (a joint past yield slides freely).
  std::optional<double> plastic_flow_damping;
  // T-022: optional creep compliance [(m/s)/N] (c3
  // ElastoPlasticLCSFactoryOptions::plastic_creep_compliance).
  std::optional<double> plastic_creep_compliance;
  // Creep acts on net force minus the rest load under gravity (see
  // ElastoPlasticLCSFactoryOptions::plastic_creep_gravity_compensation).
  std::optional<bool> plastic_creep_gravity_compensation;
  // No push-out for external contacts that start in penetration (T-025).
  std::optional<bool> clamp_penetration;
  // T-109: build the LCS without automatic differentiation (the nodes are point
  // masses on prismatic joints); see c3's LCSFactoryOptions.
  std::optional<bool> constant_smooth_dynamics;

  // T-032: candidate press plans.  If both lists are set and nonempty, every
  // sample also scores, besides its C3 plan, one press plan per (force,
  // depth) pair: the EE reference descends linearly by depth [m] over the
  // horizon from the sample's EE position, with a feedforward vertical force
  // -force [N].  Each press plan is scored with the same rollout and ranking
  // cost as the C3 plan (cost_type 3, 4 or 5), and the cheapest of C3 and
  // the press plans becomes the sample's plan.  This works around C3's local
  // minimum at "hold" (T-031: a press lowers the cost, converged ADMM holds).
  std::optional<std::vector<double>> candidate_press_forces;
  std::optional<std::vector<double>> candidate_press_depths;
  // The EE reference never goes below the target surface under the EE plus
  // this offset [m] (EE sphere radius 19.5 mm minus 2 mm of overshoot, as in
  // the scripted press grid; default 0.0175).  E-056: without it, presses dug
  // the EE to the platform.  No press where no target lies under the EE.
  std::optional<double> candidate_press_floor_offset;
  // T-048: if true, rollouts of the hold, press and push plans first try the
  // contact modes of recent solves (c3 LCSSimulateConfig::mode_guesses), which
  // is several times faster than Lemke.
  std::optional<bool> rollout_guesses_contact_mode;
  // T-050: if true, rollouts solve their LCPs with c3's condensed-tableau Lemke
  // (LCSSimulateConfig::fast_lemke) and fall back to Drake's solver.  Same
  // results, about 30 times faster; makes rollout_guesses_contact_mode moot.
  std::optional<bool> rollout_fast_lemke;
  // T-046, ablation: if true, the C3 plan of every sample is replaced by
  // holding still, so only the press and push primitives act on the dough.
  std::optional<bool> ablate_c3_plan;
  // T-078: C3's goal for the ninth vertex p.  Default: the point of the target
  // surface closest to the EE.  If true and p lies below the EE: the point where
  // the EE would touch the target when it moves straight down (needs
  // candidate_press_tool_floor for carved targets).  The scale multiplies p's
  // position weight in C3's cost (default 1).
  std::optional<bool> ninth_vertex_target_below_ee;
  std::optional<double> ninth_vertex_cost_scale;
  // T-082: at samples beside the dough (p not below the EE), move p's goal this
  // far [m] past the target's surface, horizontally away from the EE, at p's
  // own height.  At the surface itself the tool's lag and the gap to the dough
  // use up the motion planned within the horizon, so no push is ever predicted
  // to help.  Default: the goal stays on the surface.
  std::optional<double> ninth_vertex_side_goal_depth;
  // T-082: goals of the ninth vertex that C3 tries at every sampled location, as
  // fractions of the way from p to its goal above.  C3 is solved for each, and the
  // plan whose rollout costs least is kept: one goal is too shallow early in a
  // run or overshoots late.  Default: [1].
  std::optional<std::vector<double>> c3_goal_fractions;
  // T-082: if true, C3 may not push down (u_z >= 0) at samples where the EE is
  // within 5 mm of the table.  The LCS has no EE-table contact, so C3 pressed the
  // tool into the table beside the dough, where friction then held it.
  std::optional<bool> no_downward_force_at_table;
  // T-045: if true, a press plan's feedforward force drops to zero as its
  // reference reaches the press floor.  E-114: with the full force held,
  // presses on thin dough went 15 mm below the floor, down to the table.
  std::optional<bool> candidate_press_taper_force;
  // T-032: if true, a press plan that wins at the current location in C3
  // mode is committed: it is replanned from the current state every step,
  // whatever C3 says, until the EE is within 2 mm of the floor or 12 plans
  // (3 s at 4 Hz) have passed; then SC3 repositions at once.  E-057 to E-059:
  // without it, presses alternate with C3 holds and each press segment waits
  // out the whole progress window.
  std::optional<bool> candidate_press_commit;
  // T-040: candidate push plans, scored and committed like press plans.  At
  // a sample whose EE is below the highest support node (beside the dough),
  // the EE reference moves horizontally toward the support nodes' xy
  // centroid by distance [m] over the horizon, with a feedforward horizontal
  // force [N] in that direction.  E-075: C3's own lateral pushes stay at
  // 0.5-0.9 N, below the ~1.5 N that slides the MPM dough (E-072), so the
  // dough never translates after the first 30 s.  A committed push ends
  // after 8 plans, once it no longer predicts an improvement over holding,
  // or when the EE is no longer beside the dough.
  std::optional<std::vector<double>> candidate_push_forces;
  std::optional<std::vector<double>> candidate_push_distances;
  // T-040: if true, every (force, distance) push is also scored along the
  // goal displacement (target shape's xy centroid minus the support nodes'
  // xy centroid, if over 5 mm), from samples behind the dough in that
  // direction.  E-083: pushes toward the centroid from the y faces squeezed
  // the dough in y instead of moving it in x.
  std::optional<bool> candidate_push_along_goal;
  // T-040: if set, push plans are scored only from EE positions whose center
  // is at most this far [m] above the lowest support node (about the dough
  // bottom).  E-086/E-096: a scripted push 2.5 cm up spreads the dough less
  // than SC3's pushes, which landed 3.5-4.6 cm up the 5.4 cm face.
  std::optional<double> candidate_push_max_height;
  // T-058: if set, pushes stop where the EE sphere is this far [m] past the
  // side faces of the target's bounding box (0: resting on the face, negative:
  // short of it).  The ranking cost looks 0.25 s ahead, where ploughing into
  // the target region can still lower T^2 (moved bowl: 265 to 205 mm^2), but
  // the lost corner is not recovered later (surf16, E-191).
  std::optional<double> push_max_target_entry;
  // T-057: pushes from beside the target toward its nearest side face, at
  // candidate_push_to_target_speed (default 0.1 m/s), that end where the EE
  // sphere rests on that face, one per feedforward force [N].  Once chosen
  // they run to that face, like a committed press.
  std::optional<std::vector<double>> candidate_push_to_target_forces;
  std::optional<double> candidate_push_to_target_speed;
  // T-074: drags, strokes that move horizontally by candidate_drag_length
  // (default 0.025 m over the horizon) in each of candidate_drag_directions
  // directions, evenly spaced from +x, one per feedforward force [N] along the
  // travel.  The sphere follows the press floor (it descends to it at no more
  // than 0.1 m/s), so it cannot cut below the target, and stops at the
  // target's edge or where the floor rises steeply (the wall of a groove).
  // Found by the cross-entropy baseline on the moved groove (E-248, seed 21).
  std::optional<std::vector<double>> candidate_drag_forces;
  std::optional<int> candidate_drag_directions;
  std::optional<double> candidate_drag_length;
  // T-032 / T-007: if true, samples are ranked by their predicted improvement
  // over doing nothing: cost_i - hold_i + hold_current, where hold_i is the
  // ranking cost of holding the EE still at sample i (same rollout, same
  // model).  With the 9th vertex every sample has its own p, so its absolute
  // shape cost depends on where p lies (E-060: side samples whose p lies on a
  // target face looked best while doing nothing); the difference does not.
  std::optional<bool> rank_by_predicted_improvement;
  // T-035: if set (a fraction, e.g. 0.01), C3 mode counts as unproductive
  // as soon as the current location's plan (C3 or press) has predicted an
  // improvement over holding still of less than this fraction of the hold
  // cost for 2 plans in a row (not during a committed press).  The progress
  // window (8.8 s) otherwise waits out plans that predict holding (E-064).
  std::optional<double> reposition_when_plan_holds;
  // T-038: if true, a finished committed press or a T-035 hold repositions
  // only when some sample predicts more improvement than the current
  // location (E-073: two thirds of repositions went to samples no better
  // than staying, then switched straight back).
  std::optional<bool> stall_requires_better_sample;

  // T-042: surface samples.  If set (0 to 1), each newly drawn sample is, with
  // this probability, placed over the dough's top surface instead of near one
  // of the 8 support nodes: a 1 cm cell of the MPM particles' footprint is
  // drawn, and the EE sphere is put sample_projection_clearance above the
  // height where it would touch the particles there.  The node-based samplers
  // never look at a ridge or a dent target between the support nodes (E-088:
  // a 5 cm ridge over a 3.5 cm target stayed for the last 25 s).  Needs the
  // 9th node (for the particles) and a target shape.
  std::optional<double> surface_sample_fraction;
  // Cells are drawn with weight max(excess, 0)^k, where excess is how far the
  // EE would travel from touching the dough to the press floor.  0 (default):
  // uniform over the footprint.
  std::optional<double> surface_sample_excess_power;
  // T-047: if true, every fresh draw has at least one sample beside the dough
  // and one on top (the rest stay random), so a press never wins only because
  // no pushing position was drawn.
  std::optional<bool> surface_sample_stratified;
  // T-044: of the samples not placed on top, this fraction is placed beside
  // the dough's outline instead of near a support node: the EE center sits
  // surface_side_height above the lowest particle, sample_projection_clearance
  // from touching the particles, on the ray from the particles' xy centroid in
  // a direction drawn with weight 0.1 + max(cos a, 0)^2, a being the angle
  // to the side opposite the goal displacement (uniform once the centroid is
  // within 5 mm of the target's).  E-108: the first push, by far the most
  // valuable plan, was proposed only after 5 presses had spread the dough.
  std::optional<double> surface_side_fraction;
  std::optional<double> surface_side_height;  // [m], default 0.025
  // T-057: this share of the side samples faces a dough particle that sticks
  // out sideways past the target (drawn by squared overhang), square to the
  // target face; the rest favor the side behind the goal displacement.
  std::optional<double> surface_side_overhang_fraction;
  // T-042: if true, the press floor is the lowest EE height at which the EE
  // sphere (less candidate_press_floor_offset's 2 mm overshoot) stays out of
  // the target shape, not just out of the target right under its center.  The
  // two agree on flat tops; presses into concave targets need this one.
  std::optional<bool> candidate_press_tool_floor;
  // T-042: if set (> 0) [m], buffered samples (good and unsuccessful) are also
  // dropped once the dough point closest to their EE moved by more than this.
  // Without it only support-node motion outdates them, so a location keeps
  // its predicted gain after being pressed.
  std::optional<double> sample_buffer_local_retention;

  int num_internal_contacts;  // resolved from g_internal_slack.size()
  ElastoPlasticLCSFactoryOptions ep_lcs_factory_options;

  // Serialize.
  template <typename Archive>
  void Serialize(Archive* a) {
    SamplingC3Options::Serialize(a, true /* skip_setting_options */);
    ENUM_DESERIALIZE(a, deformation_model);
    a->Visit(DRAKE_NVP(g_internal_slack));
    a->Visit(DRAKE_NVP(g_internal_sigma));
    a->Visit(DRAKE_NVP(u_internal_slack));
    a->Visit(DRAKE_NVP(u_internal_sigma));
    a->Visit(DRAKE_NVP(g_eta_internal_slack));
    a->Visit(DRAKE_NVP(g_eta_internal_sigma));
    a->Visit(DRAKE_NVP(u_eta_internal_slack));
    a->Visit(DRAKE_NVP(u_eta_internal_sigma));
    a->Visit(DRAKE_NVP(shape_ranking_cost_scale));
    a->Visit(DRAKE_NVP(full_shape_ranking_cost));
    a->Visit(DRAKE_NVP(full_shape_push_slide));
    a->Visit(DRAKE_NVP(full_shape_node_motion));
    a->Visit(DRAKE_NVP(full_shape_push_slide_adds));
    a->Visit(DRAKE_NVP(full_shape_push_slide_beside_only));
    a->Visit(DRAKE_NVP(rest_ground_contacts));
    a->Visit(DRAKE_NVP(full_shape_terminal_cost));
    a->Visit(DRAKE_NVP(full_shape_centroid_weight));
    a->Visit(DRAKE_NVP(full_shape_flow_field));
    a->Visit(DRAKE_NVP(c3_refines_primitive));
    a->Visit(DRAKE_NVP(samples_start_at_rest));
    a->Visit(DRAKE_NVP(cem_rounds));
    a->Visit(DRAKE_NVP(cem_population));
    a->Visit(DRAKE_NVP(cem_elites));
    a->Visit(DRAKE_NVP(cem_around_elites));
    a->Visit(DRAKE_NVP(cem_max_stroke));
    a->Visit(DRAKE_NVP(cem_max_force));
    a->Visit(DRAKE_NVP(ps_samples));
    a->Visit(DRAKE_NVP(ps_knots));
    a->Visit(DRAKE_NVP(ps_noise));
    a->Visit(DRAKE_NVP(ps_force_noise));
    a->Visit(DRAKE_NVP(learned_model_file));
    a->Visit(DRAKE_NVP(c3_osqp_settings_file));
    a->Visit(DRAKE_NVP(c3_riccati_qp));
    a->Visit(DRAKE_NVP(ee_target_touches_target));
    a->Visit(DRAKE_NVP(target_mesh_file));
    a->Visit(DRAKE_NVP(plastic_flow_damping));
    a->Visit(DRAKE_NVP(plastic_creep_compliance));
    a->Visit(DRAKE_NVP(plastic_creep_gravity_compensation));
    a->Visit(DRAKE_NVP(clamp_penetration));
    a->Visit(DRAKE_NVP(constant_smooth_dynamics));
    a->Visit(DRAKE_NVP(candidate_press_forces));
    a->Visit(DRAKE_NVP(candidate_press_depths));
    a->Visit(DRAKE_NVP(candidate_press_floor_offset));
    a->Visit(DRAKE_NVP(rollout_guesses_contact_mode));
    a->Visit(DRAKE_NVP(rollout_fast_lemke));
    a->Visit(DRAKE_NVP(ablate_c3_plan));
    a->Visit(DRAKE_NVP(ninth_vertex_target_below_ee));
    a->Visit(DRAKE_NVP(ninth_vertex_cost_scale));
    a->Visit(DRAKE_NVP(ninth_vertex_side_goal_depth));
    a->Visit(DRAKE_NVP(c3_goal_fractions));
    a->Visit(DRAKE_NVP(no_downward_force_at_table));
    a->Visit(DRAKE_NVP(candidate_press_taper_force));
    a->Visit(DRAKE_NVP(candidate_press_commit));
    a->Visit(DRAKE_NVP(candidate_push_forces));
    a->Visit(DRAKE_NVP(candidate_push_distances));
    a->Visit(DRAKE_NVP(candidate_push_along_goal));
    a->Visit(DRAKE_NVP(candidate_push_max_height));
    a->Visit(DRAKE_NVP(push_max_target_entry));
    a->Visit(DRAKE_NVP(candidate_push_to_target_forces));
    a->Visit(DRAKE_NVP(candidate_push_to_target_speed));
    a->Visit(DRAKE_NVP(candidate_drag_forces));
    a->Visit(DRAKE_NVP(candidate_drag_directions));
    a->Visit(DRAKE_NVP(candidate_drag_length));
    a->Visit(DRAKE_NVP(rank_by_predicted_improvement));
    a->Visit(DRAKE_NVP(reposition_when_plan_holds));
    a->Visit(DRAKE_NVP(stall_requires_better_sample));
    a->Visit(DRAKE_NVP(surface_sample_fraction));
    a->Visit(DRAKE_NVP(surface_sample_excess_power));
    a->Visit(DRAKE_NVP(surface_sample_stratified));
    a->Visit(DRAKE_NVP(surface_side_fraction));
    a->Visit(DRAKE_NVP(surface_side_height));
    a->Visit(DRAKE_NVP(surface_side_overhang_fraction));
    a->Visit(DRAKE_NVP(candidate_press_tool_floor));
    a->Visit(DRAKE_NVP(sample_buffer_local_retention));

    num_internal_contacts = g_internal_slack.size();

    // Set the pose and postion tracking options to be the same.
    SetCommonOptions(&c3_options_pose, &lcs_factory_options_pose);
    SetElastoPlasticLCSFactoryOptions(c3_options_pose, lcs_factory_options_pose,
                                      &ep_lcs_factory_options);
    SetCommonOptions(&c3_options_position, &lcs_factory_options_position);
    SetElastoPlasticLCSFactoryOptions(c3_options_position,
                                      lcs_factory_options_position,
                                      &ep_lcs_factory_options);
  }

  /**
   * NOTES:
   *
   * For elastoplastic systems, there is no difference between position
   * and pose tracking mode since the system state is represented by 3D node
   * positions.  Thus, C3Options and LCSFactory options will always use the
   * pose parameters, and the position parameters are unused.
   *
   * There are getters that take in an unused boolean input to mimic the parent
   * class's inputs, but they will always return the pose tracking options and
   * will give a warning if position tracking options are requested.  There are
   * also getters without any inputs, and these are the preferred getters to
   * avoid confusion.
   */
  C3Options GetC3Options(const bool& is_pose_tracking) const override {
    if (!is_pose_tracking) {
      drake::log()->warn(
          "Position-tracking C3 options requested for elastoplastic system, but"
          " only pose-tracking options are defined.  Returning pose-tracking "
          "C3 options.");
    }
    return c3_options_pose;
  }
  C3Options GetC3Options() const { return c3_options_pose; }
  LCSFactoryOptions GetLCSFactoryOptions(
      const bool& is_pose_tracking) const override {
    if (!is_pose_tracking) {
      drake::log()->warn(
          "Position-tracking C3 options requested for elastoplastic system, but"
          " only pose-tracking options are defined.  Returning pose-tracking "
          "C3 options.");
    }
    return lcs_factory_options_pose;
  }
  LCSFactoryOptions GetLCSFactoryOptions() const {
    return lcs_factory_options_pose;
  }
  ElastoPlasticLCSFactoryOptions GetElastoPlasticLCSFactoryOptions() const {
    return ep_lcs_factory_options;
  }

 private:
  void PopulateCostMatricesFromVectors(C3Options* options) const override {
    std::vector<double> g_vector = std::vector<double>();
    g_vector.insert(g_vector.end(), options->g_x.begin(), options->g_x.end());
    if (contact_model == "stewart_and_trinkle") {
      g_vector.insert(g_vector.end(), options->g_gamma.begin(),
                      options->g_gamma.end());
      g_vector.insert(g_vector.end(), options->g_lambda_n.begin(),
                      options->g_lambda_n.end());
      g_vector.insert(g_vector.end(), options->g_lambda_t.begin(),
                      options->g_lambda_t.end());
    } else {
      g_vector.insert(g_vector.end(), options->g_lambda.begin(),
                      options->g_lambda.end());
    }
    // vv Internal contact terms added after external contact terms vv //
    g_vector.insert(g_vector.end(), options->g_internal_slack->begin(),
                    options->g_internal_slack->end());
    g_vector.insert(g_vector.end(), options->g_internal_sigma->begin(),
                    options->g_internal_sigma->end());
    // ^^ Internal contact terms added after external contact terms ^^ //
    g_vector.insert(g_vector.end(), options->g_u.begin(), options->g_u.end());

    if (projection_type == "C3+") {
      if (contact_model == "stewart_and_trinkle") {
        g_vector.insert(g_vector.end(), options->g_eta_slack->begin(),
                        options->g_eta_slack->end());
        g_vector.insert(g_vector.end(), options->g_eta_n->begin(),
                        options->g_eta_n->end());
        g_vector.insert(g_vector.end(), options->g_eta_t->begin(),
                        options->g_eta_t->end());
      } else {
        g_vector.insert(g_vector.end(), options->g_eta->begin(),
                        options->g_eta->end());
      }
      // vv Internal contact terms added after external contact terms vv //
      g_vector.insert(g_vector.end(), options->g_eta_internal_slack->begin(),
                      options->g_eta_internal_slack->end());
      g_vector.insert(g_vector.end(), options->g_eta_internal_sigma->begin(),
                      options->g_eta_internal_sigma->end());
      // ^^ Internal contact terms added after external contact terms ^^ //
    }

    std::vector<double> u_vector = std::vector<double>();
    u_vector.insert(u_vector.end(), options->u_x.begin(), options->u_x.end());
    if (contact_model == "stewart_and_trinkle") {
      u_vector.insert(u_vector.end(), options->u_gamma.begin(),
                      options->u_gamma.end());
      u_vector.insert(u_vector.end(), options->u_lambda_n.begin(),
                      options->u_lambda_n.end());
      u_vector.insert(u_vector.end(), options->u_lambda_t.begin(),
                      options->u_lambda_t.end());
    } else {
      u_vector.insert(u_vector.end(), options->u_lambda.begin(),
                      options->u_lambda.end());
    }
    // vv Internal contact terms added after external contact terms vv //
    u_vector.insert(u_vector.end(), options->u_internal_slack->begin(),
                    options->u_internal_slack->end());
    u_vector.insert(u_vector.end(), options->u_internal_sigma->begin(),
                    options->u_internal_sigma->end());
    // ^^ Internal contact terms added after external contact terms ^^ //
    u_vector.insert(u_vector.end(), options->u_u.begin(), options->u_u.end());

    if (projection_type == "C3+") {
      if (contact_model == "stewart_and_trinkle") {
        u_vector.insert(u_vector.end(), options->u_eta_slack->begin(),
                        options->u_eta_slack->end());
        u_vector.insert(u_vector.end(), options->u_eta_n->begin(),
                        options->u_eta_n->end());
        u_vector.insert(u_vector.end(), options->u_eta_t->begin(),
                        options->u_eta_t->end());
      } else {
        u_vector.insert(u_vector.end(), options->u_eta->begin(),
                        options->u_eta->end());
      }
      // vv Internal contact terms added after external contact terms vv //
      u_vector.insert(u_vector.end(), options->u_eta_internal_slack->begin(),
                      options->u_eta_internal_slack->end());
      u_vector.insert(u_vector.end(), options->u_eta_internal_sigma->begin(),
                      options->u_eta_internal_sigma->end());
      // ^^ Internal contact terms added after external contact terms ^^ //
    }

    Eigen::VectorXd q = Eigen::Map<const Eigen::VectorXd>(
        options->q_vector.data(), options->q_vector.size());
    Eigen::VectorXd r = Eigen::Map<const Eigen::VectorXd>(
        options->r_vector.data(), options->r_vector.size());
    Eigen::VectorXd g =
        Eigen::Map<const Eigen::VectorXd>(g_vector.data(), g_vector.size());
    Eigen::VectorXd u =
        Eigen::Map<const Eigen::VectorXd>(u_vector.data(), u_vector.size());

    options->Q = options->w_Q * q.asDiagonal();
    options->R = options->w_R * r.asDiagonal();
    options->G = options->w_G * g.asDiagonal();
    options->U = options->w_U * u.asDiagonal();
  }

  void SetCommonOptions(C3Options* c3_options,
                        LCSFactoryOptions* lcs_factory_options) const override {
    // Set the common options.
    SamplingC3Options::SetCommonOptions(c3_options, lcs_factory_options);

    // Set some elastoplastic-specific options.
    c3_options->g_internal_slack = g_internal_slack;
    c3_options->g_internal_sigma = g_internal_sigma;
    c3_options->u_internal_slack = u_internal_slack;
    c3_options->u_internal_sigma = u_internal_sigma;
    if (projection_type == "C3+") {
      c3_options->g_eta_internal_slack = g_eta_internal_slack;
      c3_options->g_eta_internal_sigma = g_eta_internal_sigma;
      c3_options->u_eta_internal_slack = u_eta_internal_slack;
      c3_options->u_eta_internal_sigma = u_eta_internal_sigma;
    }

    // Set the pose-specific options.
    SamplingC3Options::SetPoseTrackingOptions(c3_options, lcs_factory_options);
  }

  void SetElastoPlasticLCSFactoryOptions(
      const C3Options& c3_options, const LCSFactoryOptions& lcs_factory_options,
      ElastoPlasticLCSFactoryOptions* ep_lcs_factory_options) const {
    // Set the options inherited from LCSFactoryOptions.
    ep_lcs_factory_options->SetLCSFactoryOptionsFromBase(lcs_factory_options);

    // Set elastoplastic-specific options.
    ep_lcs_factory_options->deformation_model =
        GetDeformationModelMapToString().at(deformation_model);
    ep_lcs_factory_options->num_internal_contacts =
        c3_options.g_internal_slack->size();
    ep_lcs_factory_options->plastic_flow_damping = plastic_flow_damping;
    ep_lcs_factory_options->plastic_creep_compliance = plastic_creep_compliance;
    ep_lcs_factory_options->plastic_creep_gravity_compensation =
        plastic_creep_gravity_compensation;
    ep_lcs_factory_options->clamp_penetration = clamp_penetration;
    ep_lcs_factory_options->constant_smooth_dynamics = constant_smooth_dynamics;
  }
};
