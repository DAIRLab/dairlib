#include <gflags/gflags.h>
#include <limits>

#include "dairlib/lcmt_radio_out.hpp"
#include "examples/wuji/wuji_utils.h"
#include "systems/controllers/c3_inspection_publisher.h"
#include "examples/wuji/wuji_reduced_model.h"
#include "examples/wuji/wuji_reposition.h"
#include "examples/wuji/wuji_task.h"
#include "lcm/lcm_trajectory.h"
#include "systems/framework/lcm_driven_loop.h"
#include "systems/primitives/object_pose_noise.h"
#include "systems/robot_lcm_systems.h"

#include "drake/common/trajectories/piecewise_polynomial.h"
#include "drake/lcm/drake_lcm.h"
#include "drake/lcm/lcm_messages.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/systems/framework/diagram_builder.h"
#include "drake/systems/lcm/lcm_publisher_system.h"
#include "drake/systems/lcm/lcm_subscriber_system.h"

namespace dairlib::wuji {
using drake::math::RigidTransformd;
using drake::multibody::SpatialInertia;
using drake::multibody::UnitInertia;
constexpr int kActors = 5;
WujiC3Controller::WujiC3Controller(const Settings& settings)
    : params_(settings.controller), cube_max_dx_(settings.cube_max_dx),
      settings_(settings) {
  auto& params = params_;
  auto& options = params.sampling_c3_options;
  DRAKE_THROW_UNLESS(!options.warm_start && options.scale_lcs);
  // Full articulated hand: the first twenty q/v entries are hardware joints.
  options.end_effector_workspace_limits.clear();
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
  const auto hand = AddHand(&plant, &scene_graph, settings.hand);
  const auto cube = drake::multibody::Parser(&plant)
                        .AddModels(params.object_models.at(0))
                        .at(0);
  const auto palm_contacts = AddLcsPalmContacts(&plant, &scene_graph, cube, settings);
  pairs_ = HandCubeContactPairs(plant, hand, cube, settings.hand, palm_contacts);
  // Resolve the closest one (thumb) or two (other fingers) of each finger's
  // link/cube pairs, as the C3 options list them (thumb: four links; other
  // fingers: three, the first two from the palm counted as one).
  const auto& lists = options.resolve_contacts_to_lists;
  DRAKE_THROW_UNLESS(lists.size() == 1 && lists[0].size() == kFingers + 1);
  for (int f = 0; f < kFingers; ++f)
    DRAKE_THROW_UNLESS(lists[0][f] >= 1 && lists[0][f] <= 2);
  DRAKE_THROW_UNLESS(lists[0][kFingers] > 0);
  plant.Finalize();
  DRAKE_THROW_UNLESS(plant.num_positions() == 27 &&
                     plant.num_velocities() == 26 &&
                     plant.num_actuators() == 20);
  lower_ = plant.GetPositionLowerLimits().head(20);
  upper_ = plant.GetPositionUpperLimits().head(20);
  plant_ad_ = drake::systems::System<double>::ToAutoDiffXd(plant);
  diagram_ = builder.Build();
  model_context_ = diagram_->CreateDefaultContext();
  auto& pc = plant.GetMyMutableContextFromRoot(model_context_.get());
  autodiff_context_ = plant_ad_->CreateDefaultContext();
  controller_ = std::make_unique<dairlib::systems::LLMC3Controller>(
      plant, &pc, *plant_ad_, autodiff_context_.get(), pairs_, params,
      systems::LLMC3Controller::JointSpaceActor{20, 5});
  // Palm group: with cube spheres, distinct spheres (a sphere over a seam
  // between two palm pieces is not counted twice); with the cube mesh, its
  // closest (cube mesh, palm piece) pairs. Each finger group its closest
  // pairs on distinct links. Plans are timed from the measurement they were
  // solved from (--plan_clock=measurement).
  // Rod palm up: the palm group's contacts spread along the rod when more
  // of its spheres touch than it resolves.
  if (settings.palm_contact_spread_distance >= 0)
    controller_->set_spread_contact_groups({5}, settings.palm_contact_spread_distance);
  else if (settings.lcs_cube_palm == "spheres")
    controller_->set_one_contact_per_object_geometry_groups({5});
  controller_->set_one_contact_per_body_pair_groups({0, 1, 2, 3, 4});
  // Non-thumb fingers: the first two links from the palm count as one link,
  // so their two contacts come from three links (base, middle, distal).
  MergeBaseFingerLinksForContactResolution(plant, settings.hand, controller_.get());
  controller_->set_measurement_clock(true);
  context_ = controller_->CreateDefaultContext();
}
void WujiC3Controller::Update(const VectorXd& measured, const VectorXd& sample,
                              const VectorXd& subgoal, const VectorXd& final,
                              bool ready, double t, bool force_c3) {
  auto& controller = *controller_;
  auto* context = context_.get();
  context->SetTime(t);
  systems::TimestampedVector<double> state(measured);
  state.set_timestamp(t);
  lcmt_radio_out radio{};
  radio.channel[12] = force_c3 ? 1 : 0;
  controller.get_input_port_radio().FixValue(context, radio);
  controller.get_input_port_lcs_state().FixValue(context, state);
  // Cube near the palm centerline, near the subgoal's cube center along y
  // (together: on the palm) and out of the palm (state: cube position at
  // 24-26). C3 adds these at every knot, and to the final rollout's
  // mode-fixed QP.
  std::vector<systems::LLMC3Controller::StateConstraint> constraints;
  if (cube_max_dx_ >= 0)
    constraints.push_back(CubeCenterlineConstraint(cube_max_dx_, measured, 24));
  if (settings_.cube_max_dy >= 0) {
    // Before the first subgoal (zero quaternion): about the measured cube.
    const bool has_subgoal = subgoal.size() > 25 && subgoal.segment<4>(20).norm() > .5;
    constraints.push_back(CubeBandConstraint(has_subgoal ? subgoal[25] : measured[25],
                                             settings_.cube_max_dy, measured, 25));
  }
  if (std::isfinite(settings_.cube_min_y))
    constraints.push_back(CubeMinConstraint(settings_.cube_min_y, measured, 25));
  if (settings_.palm_max_penetration >= 0)
    constraints.push_back(PalmDepthConstraint(settings_, measured, 24, &support_level_));
  if (!constraints.empty()) controller.set_extra_state_constraints(constraints);
  controller.get_input_port_target().FixValue(context, subgoal);
  controller.get_input_port_final_target().FixValue(context, final);
  // LCM carries the sample as float32: a joint set exactly at its limit can
  // round just past it, which LLMC3Controller's limit check rejects.
  controller.get_input_port_sample().FixValue(
      context, sample.isZero(1e-8) ? sample
                                   : VectorXd(sample.cwiseMax(lower_).cwiseMin(upper_)));
  controller.get_input_port_reposition_ready().FixValue(
      context, VectorXd::Constant(1, ready));
  auto discrete = controller.AllocateDiscreteVariables();
  controller.CalcForcedDiscreteVariableUpdate(*context, discrete.get());
  context->get_mutable_discrete_state().SetFrom(*discrete);
}
}  // namespace dairlib::wuji

namespace dairlib::wuji {
namespace {
lcmt_c3_state StateMessage(const VectorXd& value, double time,
                           std::vector<std::string> names = {}) {
  lcmt_c3_state message{};
  message.utime = std::llround(time * 1e6);
  message.num_states = value.size();
  message.state.assign(value.data(), value.data() + value.size());
  if (names.empty())
    for (int i = 0; i < value.size(); ++i)
      names.push_back("x_" + std::to_string(i));
  message.state_names = std::move(names);
  return message;
}
VectorXd Read(const lcmt_c3_state& message, int size) {
  DRAKE_THROW_UNLESS(message.num_states == size &&
                     message.state.size() == static_cast<size_t>(size));
  VectorXd value = Eigen::Map<const Eigen::VectorXf>(message.state.data(), size)
                       .cast<double>();
  DRAKE_THROW_UNLESS(value.allFinite());
  return value;
}
double CubeYawError(const Eigen::Vector4d& goal,
                    const Eigen::Vector4d& measured) {
  const auto yaw = [](const Eigen::Vector4d& orientation) {
    const Eigen::Vector4d q = orientation.normalized();
    return std::atan2(2 * (q[0] * q[3] + q[1] * q[2]),
                      1 - 2 * (q[2] * q[2] + q[3] * q[3]));
  };
  return std::abs(std::remainder(yaw(goal) - yaw(measured), 2 * M_PI));
}
bool ValidReducedSubgoal(const lcmt_c3_state& message, const Settings& settings,
                         const VectorXd& measured, double max_angle,
                         const VectorXd& lower, const VectorXd& upper) {
  if (message.num_states != 53 || message.state.size() != 53 ||
      message.utime < 0)
    return false;
  const VectorXd value =
      Eigen::Map<const Eigen::VectorXf>(message.state.data(), 53)
          .cast<double>();
  // The query checks its proposal against an earlier measured pose. Allow a
  // half degree of passive settling between that check and LCM receipt.
  constexpr double kReceiptAngleTolerance = M_PI / 360.;
  if (!value.allFinite() || (value.head(20) - lower).minCoeff() < -1e-6 ||
      (upper - value.head(20)).minCoeff() < -1e-6 ||
      std::abs(value.segment<4>(20).norm() - 1) > .001 ||
      value.segment<2>(21).norm() > .01 ||
      std::abs(value[26] - (settings.geometry.palm_top + kCubeSize / 2)) > .001 ||
      QuaternionError(value.segment<4>(20), measured.segment<4>(20)) >
          max_angle + kReceiptAngleTolerance)
    return false;
  const auto& polygon = settings.geometry.palm_support_polygon;
  for (size_t i = 0; i < polygon.size(); ++i) {
    const Eigen::Vector2d edge = polygon[(i + 1) % polygon.size()] - polygon[i];
    const Eigen::Vector2d offset = value.segment<2>(24) - polygon[i];
    if ((edge.x() * offset.y() - edge.y() * offset.x()) / edge.norm() < .005)
      return false;
  }
  return true;
}
}  // namespace

WujiC3System::WujiC3System(const Settings& settings, bool continuous,
                           double yaw, bool reduced, bool llm_subgoals,
                           bool roll_mode, double goal_roll)
    : settings_(settings),
      continuous_c3_(continuous),
      goal_yaw_(yaw),
      reduced_model_(reduced),
      llm_subgoals_(llm_subgoals),
      roll_mode_(roll_mode),
      goal_roll_(goal_roll) {
  DRAKE_THROW_UNLESS(!llm_subgoals_ || (reduced_model_ && continuous_c3_));
  if (llm_subgoals_) {
    const auto llm = Load<ReducedLlmParams>(settings.reduced_llm_params_file);
    DRAKE_THROW_UNLESS(
        llm.stage_duration > 0 && llm.orientation_success_threshold > 0 &&
        llm.max_subgoal_yaw_degrees > 0 && llm.max_subgoal_yaw_degrees <= 180);
    llm_stage_duration_ = llm.stage_duration;
    llm_success_threshold_ = llm.orientation_success_threshold;
    llm_max_subgoal_angle_ = llm.max_subgoal_yaw_degrees * M_PI / 180.;
  }
  if (reduced_model_)
    reduced_planner_ = std::make_shared<WujiReducedModel>(
        settings, Load<ReducedOptions>(settings.reduced_c3_options_file));
  else
    planner_ = std::make_unique<WujiC3Controller>(settings);
  set_name("wuji_c3");
  DeclareVectorInputPort("lcs_state", systems::TimestampedVector<double>(53));
  for (const std::string name : {"sample", "subgoal", "reposition_ready", "sim_edit"})
    DeclareAbstractInputPort(name, drake::Value<lcmt_c3_state>{});
  DeclareAbstractInputPort("lqr_reference", drake::Value<lcmt_saved_traj>{});
  Output initial;
  initial.goal.head(20) = settings.initial_q;
  initial.goal.segment<4>(20) =
      settings.controller.goal_params.fixed_target_orientations.at(0);
  initial.goal.segment<3>(24) =
      settings.controller.goal_params.fixed_target_positions.at(0);
  if (settings.hand == "left") initial.goal[24] *= -1;
  initial.target = initial.final = StateMessage(initial.goal, 0);
  output_state_ = DeclareAbstractState(drake::Value<Output>(initial));
  DeclareForcedUnrestrictedUpdateEvent(&WujiC3System::Update);
  for (int i = 0; i < kNumTrajectories; ++i)
    DeclareAbstractOutputPort(
        "trajectory_" + std::to_string(i),
        [] {
          return drake::AbstractValue::Make(lcmt_timestamped_saved_traj{});
        },
        [this, i](const Context& c, drake::AbstractValue* value) {
          value->get_mutable_value<lcmt_timestamped_saved_traj>() =
              c.get_abstract_state<Output>(output_state_).trajectories[i];
        });
  DeclareAbstractOutputPort(
      "debug",
      [] { return drake::AbstractValue::Make(lcmt_sampling_c3_debug{}); },
      [this](const Context& c, drake::AbstractValue* value) {
        value->get_mutable_value<lcmt_sampling_c3_debug>() =
            c.get_abstract_state<Output>(output_state_).debug;
      });
  for (int i = 0; i < 3; ++i)
    DeclareAbstractOutputPort(
        "state_" + std::to_string(i),
        [] { return drake::AbstractValue::Make(lcmt_c3_state{}); },
        [this, i](const Context& c, drake::AbstractValue* value) {
          const auto& cached = c.get_abstract_state<Output>(output_state_);
          value->get_mutable_value<lcmt_c3_state>() =
              i == 0 ? cached.actual : (i == 1 ? cached.target : cached.final);
        });
  DeclareAbstractOutputPort(
      "c3_inspection",
      [] { return drake::AbstractValue::Make(lcmt_c3_inspection{}); },
      [this](const Context& c, drake::AbstractValue* value) {
        value->get_mutable_value<lcmt_c3_inspection>() =
            c.get_abstract_state<Output>(output_state_).inspection;
      });
}
void WujiC3System::EnableC3Inspection(bool on) {
  DRAKE_THROW_UNLESS(!on || !reduced_model_);
  c3_inspection_ = on;
  if (planner_) planner_->controller().set_c3_inspection(on);
}
void WujiC3System::EnableHybridLQR(
    const systems::LLMC3Controller::HybridLQROptions& options) {
  DRAKE_THROW_UNLESS(!continuous_c3_ && !reduced_model_ && planner_);
  hybrid_lqr_ = options;
  planner_->controller().set_hybrid_lqr(options);
}
void WujiC3System::EnableReposition(const RepositionParams& params) {
  DRAKE_THROW_UNLESS(!continuous_c3_ && !reduced_model_);
  reposition_params_ = std::make_shared<RepositionParams>(params);
  repositioner_ = std::make_shared<JointRepositioner>(settings_, params);
  // The repositioner settles within its own tolerance; a finger resting on
  // the cube stops short of the 5 mrad LLMC3Controller otherwise requires.
  planner_->controller().set_reposition_ready_decides(true);
}
drake::systems::EventStatus WujiC3System::Update(
    const Context& context, drake::systems::State<double>* state) const {
  const auto* input = EvalVectorInput<systems::TimestampedVector>(context, 0);
  const double t = input->get_timestamp();
  const auto& old = context.get_abstract_state<Output>(output_state_);
  const double period =
      reduced_model_
          ? reduced_planner_->options().dt
          : settings_.controller.sampling_c3_options.planning_dt_pose;
  if (t >= old.stamp && old.stamp >= 0 && t - old.stamp < period - 1e-9)
    return drake::systems::EventStatus::Succeeded();
  auto& out = state->get_mutable_abstract_state<Output>(output_state_);
  if (t < old.stamp) {
    if (reduced_model_)
      reduced_planner_ = std::make_shared<WujiReducedModel>(
          settings_, Load<ReducedOptions>(settings_.reduced_c3_options_file));
    else
      planner_ = std::make_unique<WujiC3Controller>(settings_);
    if (planner_) planner_->controller().set_c3_inspection(c3_inspection_);
    if (planner_ && hybrid_lqr_) planner_->controller().set_hybrid_lqr(*hybrid_lqr_);
    if (repositioner_) {
      repositioner_ = std::make_shared<JointRepositioner>(settings_, *reposition_params_);
      planner_->controller().set_reposition_ready_decides(true);
    }
    out.consumed.resize(0);
    out.aborted = false;
    out.stamp = -1;
    out.accepted_subgoal_stamp = -1;
    out.llm_active = false;
  }
  const VectorXd measured = input->get_data();
  if (continuous_c3_ && out.stamp < 0) {
    out.goal = measured;
    if (roll_mode_) {
      out.goal.segment<4>(20) = RollGoal(measured.segment<4>(20), goal_roll_);
    } else {
      out.goal.segment<4>(20) = YawGoal(measured.segment<4>(20), goal_yaw_);
    }
    out.goal.segment<3>(24) = settings_.initial_cube.tail<3>();
    out.goal.tail(26).setZero();
    out.hold_command = measured.head(20);
    out.llm_target = out.goal;
  }
  const auto& sample_msg = get_input_port_sample().Eval<lcmt_c3_state>(context);
  const auto& target_msg =
      get_input_port_subgoal().Eval<lcmt_c3_state>(context);
  const auto& ready_msg = get_input_port_ready().Eval<lcmt_c3_state>(context);
  const VectorXd sample = !continuous_c3_ && sample_msg.num_states == 20
                              ? Read(sample_msg, 20)
                              : VectorXd::Zero(20);
  VectorXd target = out.goal;
  if (!continuous_c3_ && target_msg.num_states == 53)
    target = Read(target_msg, 53);
  const bool ready = ready_msg.num_states == 1 && Read(ready_msg, 1)[0] > .5 &&
                     !sample.isZero(1e-8);
  if (reduced_model_) {
    const auto& options = reduced_planner_->options();
    if (llm_subgoals_) {
      bool accepted_this_update = false;
      if (target_msg.utime > out.accepted_subgoal_stamp &&
          ValidReducedSubgoal(target_msg, settings_, measured,
                              llm_max_subgoal_angle_, reduced_planner_->lower(),
                              reduced_planner_->upper())) {
        out.llm_target = Read(target_msg, 53);
        out.accepted_subgoal_stamp = target_msg.utime;
        out.stage_start = t;
        // Require at least two thirds of the requested yaw step, with the
        // configured absolute tolerance as a cap. A small LLM stage must not
        // start inside its own completion tolerance; larger stages can hand
        // control back for replanning before contact stiction traps the loop.
        out.stage_success_threshold = std::min(
            llm_success_threshold_,
            std::max(1e-4, CubeYawError(out.llm_target.segment<4>(20),
                                      measured.segment<4>(20)) / 3));
        out.llm_active = true;
        accepted_this_update = true;
      }
      target = out.llm_target;
      // Publish one active update even for an already reached subgoal. The
      // query's stage coordinator needs the active-to-hold transition to ask
      // for another proposal; skipping it silently deadlocks the query loop.
      if (out.llm_active && !accepted_this_update &&
          (t - out.stage_start >= llm_stage_duration_ - 1e-9 ||
           CubeYawError(target.segment<4>(20), measured.segment<4>(20)) <
               out.stage_success_threshold))
        out.llm_active = false;
    }
    const bool active = !llm_subgoals_ || out.llm_active;
    const VectorXd command =
        active ? reduced_planner_->Plan(measured.head(27), target.head(27))
               : out.hold_command;
    out.hold_command = command;
    const auto packet = PositionCommandTrajectory(command, options.stiffness, t,
                                                  options.dt * options.horizon);
    for (const auto port : {kTracking, kActorPlan, kC3Execution})
      out.trajectories[port] = packet;
    out.debug.utime = std::llround(t * 1e6);
    out.debug.is_c3_mode = active;
    out.debug.llm_sample_is_valid = llm_subgoals_ && active;
    out.debug.in_pose_tracking_mode = true;
    out.debug.current_rot_error =
        CubeYawError(target.segment<4>(20), measured.segment<4>(20));
    out.debug.current_pos_error =
        (target.segment<3>(24) - measured.segment<3>(24)).norm();
    out.actual = StateMessage(measured, t);
    out.target = StateMessage(target, t);
    out.final = StateMessage(out.goal, t);
    out.stamp = t;
    return drake::systems::EventStatus::Succeeded();
  }
  const bool was_active = out.debug.is_c3_mode;
  VectorXd request = sample;
  bool reposition_ready = ready;
  if (get_input_port_sim_edit().HasValue(context)) {
    const auto& edit = get_input_port_sim_edit().Eval<lcmt_c3_state>(context);
    if (edit.num_states >= 1 && !edit.state.empty() && edit.state[0] != out.edit_count) {
      out.edit_count = edit.state[0];
      // C3 replans from the measured state anyway; a reposition path from
      // the old posture must be planned again.
      if (repositioner_ && !was_active) repositioner_->Restart(measured.head(20), t);
    }
  }
  if (repositioner_) {
    // The sample a finished stage started from stays on its channel until the
    // query publishes the next one; it must not restart repositioning.
    if (out.consumed.size() == 20 &&
        (request - out.consumed).cwiseAbs().maxCoeff() < 1e-6)
      request.setZero();
    if (!was_active) repositioner_->Update(request, measured, t);
    reposition_ready = repositioner_->ready();
    if (repositioner_->aborted()) request.setZero();
  }
  if (hybrid_lqr_ && get_input_port_lqr_reference().HasValue(context))
    planner_->SetLQRReference(
        get_input_port_lqr_reference().Eval<lcmt_saved_traj>(context));
  planner_->Update(measured, request, target, out.goal, reposition_ready, t,
                   continuous_c3_ || (keep_c3_ && out.c3_entered));
  auto& controller = planner_->controller();
  if (repositioner_ && repositioner_->aborted() && !out.aborted)
    controller.AbortReposition();
  const auto& c = planner_->context();
  const std::array<const drake::systems::OutputPort<double>*, kNumTrajectories>
      ports{&controller.get_output_port_traj_execute_actor(),
            &controller.get_output_port_c3_solution_curr_plan_actor(),
            &controller.get_output_port_c3_solution_curr_plan_object(),
            &controller.get_output_port_c3_traj_execute_actor(),
            &controller.get_output_port_repos_traj_execute_actor(),
            &controller.get_output_port_dynamically_feasible_curr_plan_actor(),
            &controller.get_output_port_dynamically_feasible_curr_plan_object(),
            &controller.get_output_port_is_c3_mode()};
  for (int i = 0; i < kNumTrajectories; ++i)
    out.trajectories[i] = ports[i]->Eval<lcmt_timestamped_saved_traj>(c);
  out.debug =
      controller.get_output_port_debug().Eval<lcmt_sampling_c3_debug>(c);
  if (c3_inspection_)
    out.inspection =
        controller.get_output_port_c3_inspection().Eval<lcmt_c3_inspection>(c);
  if (out.debug.is_c3_mode) out.c3_entered = true;
  if (repositioner_) {
    const bool active = out.debug.is_c3_mode;
    if (was_active && !active) {
      out.consumed = sample;
      repositioner_->Reset(measured.head(20), t);
    }
    if (!active) out.trajectories[kTracking] = repositioner_->reference();
    out.aborted = repositioner_->aborted();
    if (out.aborted && !active) {
      // The shared query asks the LLM for a new proposal on this reason.
      out.debug.mode_switch_reason = systems::kRepositionTimeout;
      out.debug.llm_sample_is_valid = false;
    }
  }
  out.actual = StateMessage(measured, t);
  out.target = StateMessage(target, t);
  out.final = StateMessage(out.goal, t);
  out.stamp = t;
  return drake::systems::EventStatus::Succeeded();
}
}  // namespace dairlib::wuji

#ifndef DAIRLIB_WUJI_NO_MAIN
#include "systems/controllers/hybrid_lqr_flags.h"
namespace dairlib::wuji {
namespace {
// Publishes an lcmt_c3_state input only when its utime changes (forced
// publish events: each LcmDrivenLoop step checks it).
class NewC3StatePublisher final : public drake::systems::LeafSystem<double> {
 public:
  NewC3StatePublisher(std::string channel, drake::lcm::DrakeLcmInterface* lcm)
      : channel_(std::move(channel)), lcm_(lcm) {
    DeclareAbstractInputPort("state", drake::Value<lcmt_c3_state>{});
    DeclareForcedPublishEvent(&NewC3StatePublisher::Publish);
  }

 private:
  drake::systems::EventStatus Publish(const Context& context) const {
    const auto& message = get_input_port(0).Eval<lcmt_c3_state>(context);
    if (message.utime != last_utime_) {
      last_utime_ = message.utime;
      drake::lcm::Publish(lcm_, channel_, message);
    }
    return drake::systems::EventStatus::Succeeded();
  }
  std::string channel_;
  drake::lcm::DrakeLcmInterface* lcm_;
  mutable int64_t last_utime_{std::numeric_limits<int64_t>::min()};
};
}  // namespace
}  // namespace dairlib::wuji

DEFINE_string(hand, "right", "left or right hand");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_int32(steps, 0,
             "Synthetic planner smoke-test steps (0: live LCM diagram)");
DEFINE_bool(optuna_scenario, false,
            "Continuous +90 degree C3 MPC, without LLM or repositioning");
DEFINE_bool(reduced_model, false,
            "Use sphere-contact, joint-position-actuated quasidynamic C3");
DEFINE_bool(yaw_mpc, false, "Run continuous full-model yaw MPC without an LLM");
DEFINE_double(yaw_degrees, -30., "Signed yaw goal for reduced C3");
DEFINE_bool(roll_mpc, false, "Run continuous full-model roll MPC without an LLM");
DEFINE_double(roll_degrees, -90., "Signed roll goal for full C3");
DEFINE_bool(yaw_grasp, false,
            "Start from the yaw grasp (calibration/<hand>_contact_spheres.json), "
            "as --yaw_mpc, but with LLM samples/subgoals instead of continuous MPC");
DEFINE_bool(llm_subgoals, false,
            "Wait for LLM cube subgoals and retain the current grasp (requires "
            "reduced_model)");
DEFINE_string(c3_options_file, "",
              "Override C3 options with a private trial YAML");
DEFINE_string(grasp, "",
              "Start grasp, as wuji_sim/wuji_osc_controller --grasp (e.g. "
              "shelf_user_yaw0): initial joints and cube center; the final "
              "goal keeps that center");
DEFINE_string(lcs_palm, "",
              "LCS palm geometry: tiles, box, boxes or urdf "
              "(default: tiles for right, box for left)");
DEFINE_double(cube_max_dx, 0.02,
              "C3 keeps the cube center within this (m) of the palm "
              "centerline (world x = 0); negative: no such constraint");
DEFINE_double(palm_max_penetration, 0.002,
              "C3 keeps the object center at least its smallest resting "
              "depth from the palm, less this (m); negative: no such "
              "constraint (PalmDepthConstraint)");
DEFINE_string(lcs_cube_palm, "mesh",
              "LCS cube/palm contact pairs: mesh (the cube's collision mesh "
              "against each palm geometry; the palm group resolves the "
              "closest pairs) or spheres (cube corner/edge spheres against "
              "each palm geometry, at most one contact per sphere)");
DEFINE_bool(lcs_cube_edge_spheres, true,
            "LCS cube/palm contact spheres on the twelve edge midpoints as "
            "well as the eight corners");
DEFINE_string(task, "",
              "Object/scene task folder (wuji_task.h), e.g. jack/palm_up: its "
              "parameters, object, start and scene replace the other settings");
DEFINE_int32(goal_seed, -1,
             "--task: seed of the task's random final goal (negative: random)");
DEFINE_string(osqp_settings_file, "",
              "OSQP settings for C3 (empty: the controller params file's)");
DEFINE_bool(glove_covers, false,
            "The hardware's glove (urdf/<hand>_glove.urdf, as wuji_sim "
            "--glove_covers): "
            "the joint repositioner plans around its cover pieces");
DEFINE_bool(controller_reposition, false,
            "LLM mode: plan collision-free joint paths to LLM samples here and "
            "publish them for the joint OSC (wuji_osc_controller "
            "--controller_reposition), instead of the OSC's flatten-then-move");
DEFINE_string(do_final_rollout, "",
              "Override C3Options::do_final_rollout (final LCS rollout + "
              "mode-fixed QP): true or false; empty keeps the YAML's");
DEFINE_double(rollout_lambda_slack_cost, 0,
              "Override rollout_lambda_slack_costs (mode-fixed QP lambda-slack "
              "cost) with this one value for every contact variable (<= 0 "
              "keeps the YAML's)");
DEFINE_double(rollout_eta_slack_cost, 0,
              "Override rollout_eta_slack_costs (mode-fixed QP eta-slack "
              "cost) with this one value for every contact variable (<= 0 "
              "keeps the YAML's)");
DEFINE_string(c3_inspection_channel, "",
              "Publish every C3 solve's ADMM QPs, LCS rollout and mode-fixed "
              "QP (lcmt_c3_inspection) on this channel for the C3 inspector "
              "(wuji_visualizer --c3_inspection_channel); empty: off");
DEFINE_bool(keep_c3, false,
            "Test only: once the first C3 stage starts, never end it (no "
            "success / unproductive / cost switches)");
DEFINE_double(reposition_speed, 1., "Reposition path speed (rad/s, fastest joint)");
DEFINE_double(palm_skirt_inset, -2,
              "Override the task's palm_skirt_inset (m; negative: off); -2: keep the task's");
DEFINE_double(palm_skirt_angle_deg, -1,
              "Override the task's palm_skirt_angle_deg; negative: keep the task's");
DEFINE_double(reposition_clearance, 0,
              "Reposition path: minimum hand-cube/finger signed distance (m)");
DEFINE_double(reposition_tolerance, .05,
              "Reposition ready at once: largest joint error at the target (rad); "
              "otherwise ready once the hand rests after the path");
DEFINE_double(reposition_budget, 10,
              "Reposition: seconds of path planning before the request is rejected");
DEFINE_double(reposition_timeout, 4,
              "Reposition: seconds after the path ends before it is ready even "
              "if the hand is still moving (never an abort)");

namespace dairlib::wuji {
namespace {
int Synthetic(const Settings& settings) {
  WujiC3Controller planner(settings);
  HandModel model(settings);
  VectorXd object = VectorXd::Zero(13);
  object.head(7) = settings.initial_cube;
  const VectorXd measured =
      model.State(settings.initial_q, VectorXd::Zero(20), object);
  VectorXd goal = measured;
  goal.segment<4>(20) =
      settings.controller.goal_params.fixed_target_orientations.at(0);
  for (int i = 0; i < FLAGS_steps; ++i) {
    planner.Update(measured, VectorXd::Zero(20), goal, goal, false, 1 + i * .05,
                   true);
    const auto& solution =
        planner.controller()
            .get_output_port_c3_solution_curr_plan()
            .Eval<c3::systems::C3Output::C3Solution>(planner.context());
    DRAKE_THROW_UNLESS(solution.x_sol_.rows() == 53 &&
                       solution.u_sol_.rows() == 20);
    DRAKE_THROW_UNLESS(solution.x_sol_.allFinite() &&
                       solution.u_sol_.allFinite());
    DRAKE_THROW_UNLESS(solution.u_sol_.cwiseAbs().maxCoeff() > 1e-7);
    const auto& actor =
        planner.controller()
            .get_output_port_c3_solution_curr_plan_actor()
            .Eval<lcmt_timestamped_saved_traj>(planner.context());
    DRAKE_THROW_UNLESS(LcmTrajectory(actor.saved_traj)
                           .GetTrajectory("joint_position_target")
                           .datapoints.rows() == 40);
  }
  std::cout << "Wuji " << settings.hand << ": " << FLAGS_steps
            << " synthetic C3 solves" << std::endl;
  return 0;
}
}  // namespace

int DoMain(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  SetGloveCovers(FLAGS_glove_covers);
  const auto scenario =
      FLAGS_optuna_scenario
          ? Load<OptunaScenario>("examples/wuji/optuna_scenario.yaml")
          : OptunaScenario{};
  auto settings =
      FLAGS_reduced_model ? ReducedSettings(FLAGS_hand)
      : FLAGS_roll_mpc ? RollGraspSettings(FLAGS_hand)
      : FLAGS_yaw_mpc || FLAGS_yaw_grasp ? YawGraspSettings(FLAGS_hand)
      : FLAGS_optuna_scenario
          ? OptunaSettings(FLAGS_hand, scenario, FLAGS_c3_options_file)
          : Settings(FLAGS_hand);
  DRAKE_THROW_UNLESS(!FLAGS_llm_subgoals || FLAGS_reduced_model);
  double yaw_degrees = FLAGS_yaw_degrees;
  if (gflags::GetCommandLineFlagInfoOrDie("yaw_degrees").is_default) {
    if (FLAGS_llm_subgoals)
      yaw_degrees = Load<ReducedLlmParams>(settings.reduced_llm_params_file)
                        .goal_yaw_degrees;
    if (FLAGS_hand == "left") yaw_degrees *= -1;
  }
  if (!FLAGS_optuna_scenario && !FLAGS_c3_options_file.empty())
    settings.controller.sampling_c3_options =
        Load<SamplingC3Options>(FLAGS_c3_options_file);
  if (!FLAGS_lcs_palm.empty())
    settings.lcs_palm = FLAGS_lcs_palm;
  else if (settings.hand == "right")
    settings.lcs_palm = "tiles";
  settings.lcs_cube_edge_spheres = FLAGS_lcs_cube_edge_spheres;
  settings.lcs_cube_palm = FLAGS_lcs_cube_palm;
  settings.cube_max_dx = FLAGS_cube_max_dx;
  settings.palm_max_penetration = FLAGS_palm_max_penetration;
  if (!FLAGS_osqp_settings_file.empty())
    settings.controller.osqp_settings_file = FLAGS_osqp_settings_file;
  if (!FLAGS_grasp.empty()) {
    UseGrasp(FLAGS_grasp, &settings);
    // The table scene's own C3 options (unless --c3_options_file).
    if (settings.table && FLAGS_c3_options_file.empty())
      settings.controller.sampling_c3_options =
          Load<SamplingC3Options>("examples/wuji/parameters/table_c3plus_options.yaml");
    // The task: the same cube center, turned to the goal orientation.
    settings.controller.goal_params.fixed_target_positions.at(0) =
        settings.initial_cube.tail<3>();
  }
  if (!FLAGS_task.empty()) {
    UseTask(FLAGS_task, &settings);
    if (!FLAGS_c3_options_file.empty())
      settings.controller.sampling_c3_options =
          Load<SamplingC3Options>(FLAGS_c3_options_file);
    if (!FLAGS_osqp_settings_file.empty())
      settings.controller.osqp_settings_file = FLAGS_osqp_settings_file;
    SetTaskFinalGoal(&settings, FLAGS_goal_seed);
  }
  settings.controller.sampling_c3_options.OverrideFinalRollout(
      FLAGS_do_final_rollout, FLAGS_rollout_lambda_slack_cost,
      FLAGS_rollout_eta_slack_cost);
  if (FLAGS_palm_skirt_inset > -1.5) settings.palm_skirt_inset = FLAGS_palm_skirt_inset;
  if (FLAGS_palm_skirt_angle_deg >= 0) settings.palm_skirt_angle_deg = FLAGS_palm_skirt_angle_deg;
  if (FLAGS_steps > 0) return Synthetic(settings);
  Plant hand_plant(0), object_plant(0);
  AddHand(&hand_plant, nullptr, settings.hand);
  hand_plant.Finalize();
  drake::multibody::Parser(&object_plant)
      .AddModels(settings.sim.object_models.at(0));
  object_plant.Finalize();
  drake::lcm::DrakeLcm lcm(FLAGS_lcm_url);
  drake::systems::DiagramBuilder<double> builder;
  using drake::systems::lcm::LcmPublisherSystem;
  using drake::systems::lcm::LcmSubscriberSystem;
  const drake::systems::TriggerTypeSet forced{
      drake::systems::TriggerType::kForced};
  auto* hand_receiver =
      builder.AddSystem<systems::RobotOutputReceiver>(hand_plant);
  auto* cube_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<lcmt_object_state>(
          settings.channels.object_state_channels.at(0), &lcm));
  auto* cube_receiver =
      builder.AddSystem<systems::ObjectStateReceiver>(object_plant);
  auto* kinematics = builder.AddSystem<WujiKinematics>(settings);
  auto* controller = builder.AddSystem<WujiC3System>(
      settings,
      FLAGS_optuna_scenario || FLAGS_reduced_model || FLAGS_yaw_mpc ||
          FLAGS_roll_mpc,
      (FLAGS_reduced_model || FLAGS_yaw_mpc) ? yaw_degrees * M_PI / 180.
                                             : scenario.goal_yaw,
      FLAGS_reduced_model, FLAGS_llm_subgoals, FLAGS_roll_mpc,
      FLAGS_roll_degrees * M_PI / 180.);
  if (FLAGS_controller_reposition) {
    RepositionParams reposition;
    reposition.speed = FLAGS_reposition_speed;
    reposition.clearance = FLAGS_reposition_clearance;
    reposition.tolerance = FLAGS_reposition_tolerance;
    reposition.settled_velocity = settings.osc.settled_joint_velocity;
    reposition.stall_timeout = FLAGS_reposition_timeout;
    reposition.budget = FLAGS_reposition_budget;
    controller->EnableReposition(reposition);
  }
  controller->KeepC3AfterEntry(FLAGS_keep_c3);
  if (FLAGS_hybrid_lqr) {
    // Hybrid LQR about the LLM's predicted states (query_wuji_lqr).
    controller->EnableHybridLQR(systems::HybridLQROptionsFromFlags());
    auto* reference_sub = builder.AddSystem(
        LcmSubscriberSystem::Make<lcmt_saved_traj>(FLAGS_lqr_reference_channel, &lcm));
    builder.Connect(reference_sub->get_output_port(),
                    controller->get_input_port_lqr_reference());
  }
  if (!FLAGS_c3_inspection_channel.empty()) {
    controller->EnableC3Inspection(true);
    auto* inspection_pub = builder.AddSystem<systems::C3InspectionPublisher>(
        FLAGS_c3_inspection_channel, &lcm);
    builder.Connect(controller->get_output_port_c3_inspection(),
                    inspection_pub->get_input_port(0));
  }
  auto* noise = builder.AddSystem<systems::ObjectPoseNoise>(
      settings.controller.enable_object_pose_noise.value_or(false));
  builder.Connect(cube_sub->get_output_port(), noise->get_input_port());
  builder.Connect(noise->get_output_port(), cube_receiver->get_input_port());
  if (settings.controller.enable_object_pose_noise.value_or(false)) {
    auto* noisy_publisher = builder.AddSystem(
        LcmPublisherSystem::Make<lcmt_object_state>(
            systems::NoisyObjectStateChannel(
                settings.channels.object_state_channels.at(0)),
            &lcm, drake::systems::TriggerTypeSet{
                      drake::systems::TriggerType::kForced}));
    builder.Connect(noise->get_output_port(), noisy_publisher->get_input_port());
  }
  builder.Connect(hand_receiver->get_output_port(),
                  kinematics->get_input_port_hand_state());
  builder.Connect(cube_receiver->get_output_port(),
                  kinematics->get_input_port_object_state());
  builder.Connect(kinematics->get_output_port_lcs_state(),
                  controller->get_input_port_lcs_state());
  for (const auto& [channel, port] : std::vector<
           std::pair<std::string, const drake::systems::InputPort<double>*>>{
           {settings.channels.LLM_sample, &controller->get_input_port_sample()},
           {settings.channels.LLM_subgoal,
            &controller->get_input_port_subgoal()},
           {settings.channels.reposition_ready_channel,
            &controller->get_input_port_ready()},
           {std::string(kSimEditChannel), &controller->get_input_port_sim_edit()}}) {
    auto* sub = builder.AddSystem(
        LcmSubscriberSystem::Make<lcmt_c3_state>(channel, &lcm));
    builder.Connect(sub->get_output_port(), *port);
  }
  const std::array<std::string, WujiC3System::kNumTrajectories>
      trajectory_channels{
          settings.channels.tracking_trajectory_actor_channel,
          settings.channels.c3_actor_curr_plan_channel,
          settings.channels.c3_object_curr_plan_channel,
          settings.channels.c3_trajectory_exec_actor_channel,
          settings.channels.repos_trajectory_exec_actor_channel,
          settings.channels.dynamically_feasible_curr_actor_plan_channel,
          settings.channels.dynamically_feasible_curr_plan_channel,
          settings.channels.is_c3_mode_channel};
  for (int i = 0; i < WujiC3System::kNumTrajectories; ++i) {
    if (trajectory_channels[i].empty()) continue;
    auto* pub =
        builder.AddSystem(LcmPublisherSystem::Make<lcmt_timestamped_saved_traj>(
            trajectory_channels[i], &lcm, forced));
    builder.Connect(controller->get_output_port_trajectory(
                        static_cast<WujiC3System::TrajectoryPort>(i)),
                    pub->get_input_port());
  }
  auto* debug_pub =
      builder.AddSystem(LcmPublisherSystem::Make<lcmt_sampling_c3_debug>(
          settings.channels.sampling_c3_debug_channel, &lcm, forced));
  builder.Connect(controller->get_output_port_debug(),
                  debug_pub->get_input_port());
  for (const auto& [channel, port] : std::vector<
           std::pair<std::string, const drake::systems::OutputPort<double>*>>{
           {settings.channels.c3_actual_state_channel,
            &controller->get_output_port_actual()},
           {settings.channels.c3_final_target_state_channel,
            &controller->get_output_port_final()}}) {
    auto* pub = builder.AddSystem(
        LcmPublisherSystem::Make<lcmt_c3_state>(channel, &lcm, forced));
    builder.Connect(*port, pub->get_input_port());
  }
  // The C3 target only when C3 has run (a new update stamp), at C3's rate,
  // not re-sent on every 1 kHz hand state.
  auto* target_pub = builder.AddSystem<NewC3StatePublisher>(
      settings.channels.c3_target_state_channel, &lcm);
  builder.Connect(controller->get_output_port_target(), target_pub->get_input_port(0));
  std::shared_ptr<drake::systems::Diagram<double>> diagram = builder.Build();
  systems::LcmDrivenLoop<lcmt_robot_output> loop(
      &lcm, diagram, hand_receiver, settings.channels.wuji_state_channel, true);
  auto& cube_context = diagram->GetMutableSubsystemContext(
      *cube_sub, &loop.get_diagram_mutable_context());
  cube_receiver->InitializeSubscriberPositions(object_plant, cube_context);
  auto& initial = cube_context.get_mutable_abstract_state<lcmt_object_state>(0);
  initial.position.assign(settings.initial_cube.data(),
                          settings.initial_cube.data() + 7);
  loop.Simulate();
  return 0;
}
}  // namespace dairlib::wuji

int main(int argc, char** argv) { return dairlib::wuji::DoMain(argc, argv); }
#endif
