#include <algorithm>
#include <random>
#include <gflags/gflags.h>

#include "dairlib/lcmt_c3_state.hpp"
#include "dairlib/lcmt_radio_out.hpp"
#include "examples/trifinger_LLM/trifinger_utils.h"
#include "systems/robot_lcm_systems.h"

#include "drake/geometry/query_object.h"
#include "drake/lcm/drake_lcm.h"

namespace dairlib::trifinger_llm {
lcmt_timestamped_saved_traj MakeReference(const VectorXd& p,
                                          const VectorXd& velocity, double time,
                                          double duration) {
  LcmTrajectory saved({}, {}, "", "", false);
  for (const auto& name :
       {"end_effector_position_target", "end_effector_velocity_target",
        "end_effector_force_target"}) {
    LcmTrajectory::Trajectory block;
    block.traj_name = name;
    block.datatypes = std::vector<std::string>(9, "double");
    block.time_vector = Eigen::Vector2d(time, time + duration);
    block.datapoints = MatrixXd::Zero(9, 2);
    if (block.traj_name == "end_effector_position_target") {
      block.datapoints.col(0) = p;
      block.datapoints.col(1) = p + duration * velocity;
    } else if (block.traj_name == "end_effector_velocity_target") {
      block.datapoints.col(0) = velocity;
      block.datapoints.col(1) = velocity;
    }
    saved.AddTrajectory(name, block);
  }
  lcmt_timestamped_saved_traj result{};
  result.utime = time * 1e6;
  result.saved_traj = saved.GenerateLcmObject();
  return result;
}
void ClampToWorkspace(const Settings& settings,
                      lcmt_timestamped_saved_traj* reference) {
  // As the iC3 trifinger trajectory generator does, clamp every position knot
  // the OSC receives into the workspace; C3's own limits are wider.
  for (auto& block : reference->saved_traj.trajectories)
    if (block.trajectory_name == "end_effector_position_target")
      for (int axis = 0; axis < 9; ++axis)
        for (double& value : block.datapoints[axis])
          value = std::clamp(value, settings.lower[axis], settings.upper[axis]);
}
TrifingerLlmController::TrifingerLlmController(const Settings& settings,
                                               bool pd, bool spline)
    : model(settings.controller.object_models.at(0), settings.task.ground_contacts),
      settings_(settings),
      sample_(VectorXd::Zero(9)),
      subgoal_(settings.final),
      outward_(settings.initial_tips) {
  if (pd) {
    pd_ = std::make_unique<systems::LLMPDController>(16, 15,
                                                     settings.controller, 3);
    if (spline) pd_->UseCubicSpline();
    context_ = pd_->CreateDefaultContext();
  } else {
    c3_ = std::make_unique<systems::LLMC3Controller>(
        *model.plant, model.context, *model.autodiff, model.ad_context.get(),
        model.pairs, settings.controller, 3);
    c3_->set_workspace_checks_enabled(false);
    // As the iC3 trifinger trajectory generator does, remove the force
    // holding C3's floating fingertips against gravity: the OSC already
    // compensates the robot's gravity.
    c3_->set_remove_actor_gravity_from_force_target(true);
    c3_->set_position_constraints_enabled(settings.task.c3_position_constraints);
    c3_->set_velocity_constraints_enabled(settings.task.c3_velocity_constraints);
    context_ = c3_->CreateDefaultContext();
  }
  c3_output_context_ = c3_output_.CreateDefaultContext();
  c3_forces_context_ = c3_forces_.CreateDefaultContext();
}
bool TrifingerLlmController::SetSample(const VectorXd& p) {
  if (p.size() != 9 || !p.allFinite()) return false;
  if (p.isZero(1e-9)) {
    if (!active_) {
      have_sample_ = false;
      sample_.setZero();
      ready_ = false;
    }
    return true;
  }
  if (active_) return false;
  if (!have_sample_ || !p.isApprox(sample_, 1e-8)) {
    sample_ = p;
    new_sample_ = true;
    have_sample_ = true;
    ready_ = false;
  }
  return true;
}
bool TrifingerLlmController::SetSubgoal(const VectorXd& x) {
  if (x.size() != 31 || !x.allFinite() ||
      std::abs(x.segment<4>(9).norm() - 1) > 1e-3)
    return false;
  subgoal_ = x;
  return true;
}
bool TrifingerLlmController::SetTrajectory(const lcmt_saved_traj& message) {
  if (!ValidTrajectoryMessage(message, 9)) return false;
  try {
    const LcmTrajectory path(message);
    if (!path.HasTrajectory("end_effector_position") ||
        !path.HasTrajectory("end_effector_velocity"))
      return false;
    const auto& p = path.GetTrajectory("end_effector_position");
    const auto& v = path.GetTrajectory("end_effector_velocity");
    if (p.datapoints.rows() != 9 || p.time_vector.size() < 2 ||
        p.datapoints.cols() != p.time_vector.size() ||
        v.datapoints.rows() != 9 ||
        v.datapoints.cols() != p.datapoints.cols() ||
        !v.time_vector.isApprox(p.time_vector) || !p.datapoints.allFinite() ||
        !v.datapoints.allFinite() || !p.time_vector.allFinite())
      return false;
    for (int k = 0; k < p.time_vector.size(); ++k) {
      if ((k && p.time_vector[k] <= p.time_vector[k - 1]) ||
          !InWorkspace(settings_, p.datapoints.col(k), -1e-5) ||
          v.datapoints.col(k).cwiseAbs().maxCoeff() > .12 + 1e-8)
        return false;
    }
    trajectory_ = message;
    return true;
  } catch (const std::exception&) {
    return false;
  }
}
template <class T>
void TrifingerLlmController::Advance(T& controller, const VectorXd& x,
                                     double time) {
  context_->SetTime(time);
  systems::TimestampedVector<double> measured(x);
  measured.set_timestamp(time);
  controller.get_input_port_lcs_state().FixValue(context_.get(), measured);
  const VectorXd input_sample =
      c3_ && (clear_c3_sample_ || (!have_sample_ && !active_))
          ? VectorXd::Zero(9).eval()
          : sample_;
  controller.get_input_port_sample().FixValue(context_.get(), input_sample);
  controller.get_input_port_target().FixValue(context_.get(), subgoal_);
  controller.get_input_port_final_target().FixValue(context_.get(),
                                                    settings_.final);
  controller.get_input_port_reposition_ready().FixValue(
      context_.get(), VectorXd::Constant(1, ready_));
  controller.get_input_port_radio().FixValue(context_.get(), lcmt_radio_out{});
  auto discrete = controller.AllocateDiscreteVariables();
  controller.CalcForcedDiscreteVariableUpdate(*context_, discrete.get());
  context_->get_mutable_discrete_state().SetFrom(*discrete);
  debug_ =
      controller.get_output_port_debug().template Eval<lcmt_sampling_c3_debug>(
          *context_);
  mode_message_ = controller.get_output_port_is_c3_mode()
                      .template Eval<lcmt_timestamped_saved_traj>(*context_);
  active_ = debug_.is_c3_mode;
  if (active_) {
    tracking_ = controller.get_output_port_traj_execute_actor()
                    .template Eval<lcmt_timestamped_saved_traj>(*context_);
    ClampToWorkspace(settings_, &tracking_);
    // C3 may plan forces for fingertips that are not touching the object.
    // The OSC turns them into feedforward torque with nothing to push against,
    // and the light fingertips run away, so send only measured contacts' forces.
    if (c3_) {
      model.plant->SetPositions(model.context, x.head(model.plant->num_positions()));
      const auto& query =
          model.plant->get_geometry_query_input_port()
              .template Eval<drake::geometry::QueryObject<double>>(*model.context);
      for (auto& block : tracking_.saved_traj.trajectories) {
        if (block.trajectory_name != "end_effector_force_target") continue;
        for (int i = 0; i < 3; ++i) {
          double distance = std::numeric_limits<double>::infinity();
          for (const auto& pair : model.pairs[i])
            distance = std::min(distance, query.ComputeSignedDistancePairClosestPoints(
                                              pair.first(), pair.second()).distance);
          if (distance > settings_.execution.force_contact_distance)
            for (int axis = 3 * i; axis < 3 * i + 3; ++axis)
              std::fill(block.datapoints[axis].begin(),
                        block.datapoints[axis].end(), 0.);
        }
      }
    }
  }
}
lcmt_timestamped_saved_traj TrifingerLlmController::Reposition(
    const VectorXd& x, double time) {
  if (new_sample_) {
    outward_ = .5 * (x.head(9) + sample_);
    for (int i = 0; i < 3; ++i) {
      // Freeze a midpoint-bisector waypoint opposite the measured cube in XY
      // when the sample arrives; all fingers move to their waypoints together.
      const Eigen::Vector2d segment =
          sample_.segment<2>(3 * i) - x.segment<2>(3 * i);
      Eigen::Vector2d direction;
      if (segment.norm() > 1e-9) {
        direction = Eigen::Vector2d(-segment.y(), segment.x()).normalized();
        if (direction.dot(x.segment<2>(13) -
                          outward_.segment<2>(3 * i)) > 0)
          direction = -direction;
      } else {
        // Coincident XY endpoints have no unique bisector: move away from
        // the cube, using the finger's initial radial direction if necessary.
        direction = x.segment<2>(3 * i) - x.segment<2>(13);
        if (direction.norm() < 1e-9)
          direction = settings_.initial_tips.segment<2>(3 * i);
        direction.normalize();
      }
      outward_.segment<2>(3 * i) +=
          settings_.reposition.outward_distance * direction;
    }
    // Every OSC reference stays in the workspace, so the waypoints must too.
    outward_ = outward_.cwiseMax(settings_.lower).cwiseMin(settings_.upper);
    withdraw_ = true;
    new_sample_ = false;
  }
  const auto settled = [&](const VectorXd& goal) {
    for (int i = 0; i < 3; ++i)
      if ((x.segment<3>(3 * i) - goal.segment<3>(3 * i)).norm() >
          settings_.reposition.tolerance)
        return false;
    return x.segment(16, 9).cwiseAbs().maxCoeff() <
           settings_.reposition.settled_velocity;
  };
  if (have_sample_ && withdraw_ && settled(outward_)) withdraw_ = false;
  ready_ = have_sample_ && !withdraw_ && settled(sample_) &&
           (!require_start_ || start_requested_);
  VectorXd velocity = VectorXd::Zero(9);
  if (have_sample_) {
    const VectorXd goal = withdraw_ ? outward_ : sample_;
    for (int i = 0; i < 3; ++i) {
      const Vector3d delta = goal.segment<3>(3 * i) - x.segment<3>(3 * i);
      velocity.segment<3>(3 * i) =
          delta /
          std::max(.05,
                   delta.norm() / settings_.controller.reposition_params.speed);
    }
  }
  auto reference = MakeReference(x.head(9), velocity, time);
  ClampToWorkspace(settings_, &reference);
  return reference;
}
void TrifingerLlmController::Update(
    const VectorXd& x, double time,
    const std::function<void(const lcmt_timestamped_saved_traj&)>&
        publish_reposition) {
  DRAKE_THROW_UNLESS(x.size() == 31 && x.allFinite());
  const bool was_active = active_;
  reposition_ = Reposition(x, time);
  if (!active_ && publish_reposition) publish_reposition(reposition_);
  if (pd_) {
    // UDP publication order is not guaranteed; wait for a matching sample.
    if (have_sample_ && trajectory_.num_trajectories > 0) {
      const LcmTrajectory path(trajectory_);
      if ((path.GetTrajectory("end_effector_position").datapoints.col(0) -
           sample_)
              .cwiseAbs()
              .maxCoeff() < 1e-4)
        pd_->get_input_port_ee_trajectory().FixValue(context_.get(),
                                                     trajectory_);
    }
    Advance(*pd_, x, time);
  } else
    Advance(*c3_, x, time);
  clear_c3_sample_ = false;
  if (!active_) tracking_ = reposition_;
  if (was_active && !active_) {
    start_requested_ = false;
    have_sample_ = false;
    ready_ = false;
    clear_c3_sample_ = true;
  }
}
void TrifingerLlmController::PublishPlannerChannels(
    drake::lcm::DrakeLcmInterface* bus) const {
  const auto& channels = settings_.channels;
  const auto publish_trajectory = [&](const std::string& channel,
                                      const auto& port) {
    drake::lcm::Publish(
        bus, channel, port.template Eval<lcmt_timestamped_saved_traj>(*context_));
  };
  // The reposition channel carries this class's measured two-stage reference,
  // which replaces the shared controller's generic repositioning trajectory.
  drake::lcm::Publish(bus, channels.repos_trajectory_exec_actor_channel,
                      reposition_);
  if (pd_)
    publish_trajectory(channels.c3_trajectory_exec_actor_channel,
                       pd_->get_output_port_c3_traj_execute_actor());
  LcmTrajectory::Trajectory index;
  index.traj_name = "orientation_index";
  index.datatypes = {"int"};
  index.datapoints = MatrixXd::Constant(1, 1, settings_.final_orientation_index);
  index.time_vector = VectorXd::Constant(1, context_->get_time());
  lcmt_timestamped_saved_traj info{};
  info.utime = context_->get_time() * 1e6;
  info.saved_traj = LcmTrajectory({index}, {"orientation_index"},
                                  "orientation_index", "orientation_index", false)
                        .GenerateLcmObject();
  drake::lcm::Publish(bus, channels.target_generator_info_channel, info);
  if (!c3_) return;
  publish_trajectory(channels.c3_trajectory_exec_actor_channel,
                     c3_->get_output_port_c3_traj_execute_actor());
  publish_trajectory(channels.c3_actor_curr_plan_channel,
                     c3_->get_output_port_c3_solution_curr_plan_actor());
  publish_trajectory(channels.c3_object_curr_plan_channel,
                     c3_->get_output_port_c3_solution_curr_plan_object());
  publish_trajectory(channels.dynamically_feasible_curr_actor_plan_channel,
                     c3_->get_output_port_dynamically_feasible_curr_plan_actor());
  publish_trajectory(channels.dynamically_feasible_curr_plan_channel,
                     c3_->get_output_port_dynamically_feasible_curr_plan_object());
  const auto& solution =
      c3_->get_output_port_c3_solution_curr_plan().Eval<drake::AbstractValue>(
          *context_);
  c3_output_.get_input_port_c3_solution().FixValue(c3_output_context_.get(),
                                                   solution);
  c3_output_.get_input_port_c3_intermediates().FixValue(
      c3_output_context_.get(),
      c3_->get_output_port_c3_intermediates_curr_plan()
          .Eval<drake::AbstractValue>(*context_));
  drake::lcm::Publish(bus, channels.c3_debug_output_curr_channel,
                      c3_output_.get_output_port_c3_output()
                          .Eval<c3::lcmt_output>(*c3_output_context_));
  c3_forces_.get_input_port_c3_solution().FixValue(c3_forces_context_.get(),
                                                   solution);
  c3_forces_.get_input_port_lcs_contact_descriptions().FixValue(
      c3_forces_context_.get(),
      c3_->get_output_port_lcs_contact_jacobian_curr_plan()
          .Eval<drake::AbstractValue>(*context_));
  drake::lcm::Publish(bus, channels.c3_force_curr_channel,
                      c3_forces_.get_output_port_contact_force()
                          .Eval<c3::lcmt_contact_forces>(*c3_forces_context_));
}
}  // namespace dairlib::trifinger_llm

namespace dairlib::trifinger_llm {
namespace {
void PublishState(drake::lcm::DrakeLcm* bus, const std::string& channel,
                  const VectorXd& x, double time) {
  lcmt_c3_state message{};
  message.utime = time * 1e6;
  message.num_states = x.size();
  message.state.assign(x.data(), x.data() + x.size());
  message.state_names.resize(x.size());
  for (int i = 0; i < x.size(); ++i)
    message.state_names[i] = "x" + std::to_string(i);
  drake::lcm::Publish(bus, channel, message);
}
VectorXd Decode(const lcmt_c3_state& m) {
  return Eigen::Map<const Eigen::VectorXf>(m.state.data(), m.state.size())
      .cast<double>();
}
}  // namespace
int RunController(const Settings& settings, const std::string& lcm_url,
                  int steps, bool pd, bool manual_start, bool spline) {
  DRAKE_THROW_UNLESS(pd || !spline);
  TrifingerLlmController planner(settings, pd, spline);
  if (manual_start) planner.RequireStart();
  RobotModel robot;
  systems::RobotOutputReceiver receiver(robot.plant);
  auto receiver_context = receiver.CreateDefaultContext();
  drake::lcm::DrakeLcm bus(lcm_url);
  using drake::lcm::Subscriber;
  Subscriber<lcmt_robot_output> joints(&bus,
                                       settings.channels.franka_state_channel);
  Subscriber<lcmt_object_state> cube(
      &bus, settings.channels.object_state_channels.at(0));
  Subscriber<lcmt_c3_state> sample(&bus, settings.channels.LLM_sample),
      subgoal(&bus, settings.channels.LLM_subgoal);
  Subscriber<lcmt_saved_traj> trajectory(&bus,
                                         settings.channels.LLM_ee_trajectory);
  Subscriber<lcmt_radio_out> radio(&bus, settings.channels.radio_channel);
  int64_t radio_count = 0;
  bool radio_start = false;
  int64_t sample_count = 0, subgoal_count = 0, trajectory_count = 0;
  double last_time = -1;
  int updates = 0;
  while (!steps || updates < steps) {
    bus.HandleSubscriptions(20);
    if (!joints.count() || !cube.count()) continue;
    // During a long solve, liblcm queues only the oldest few dozen messages
    // and drops newer ones, so the drained state can be most of a solve old.
    // The next joint and object messages arrive after that backlog.
    const int64_t joint_count = joints.count(), cube_count = cube.count();
    while (joints.count() == joint_count || cube.count() == cube_count)
      bus.HandleSubscriptions(5);
    const double time = joints.message().utime * 1e-6;
    // MPC's prediction timestep is not a control-loop rate limit. Replan from
    // the latest measured state as soon as each solve finishes. PD playback
    // keeps its existing fixed update cadence.
    if (time <= last_time ||
        (pd && time - last_time <
                   settings.controller.sampling_c3_options.planning_dt_pose - 1e-6))
      continue;
    // Never plan from a stale object pose while the simulator is moving.
    if (std::abs(time - cube.message().utime * 1e-6) > .05 ||
        cube.message().position.size() != 7 ||
        cube.message().velocity.size() != 6)
      continue;
    if (sample.count() != sample_count) {
      planner.SetSample(Decode(sample.message()));
      sample_count = sample.count();
    }
    if (subgoal.count() != subgoal_count) {
      planner.SetSubgoal(Decode(subgoal.message()));
      subgoal_count = subgoal.count();
    }
    if (trajectory.count() != trajectory_count) {
      planner.SetTrajectory(trajectory.message());
      trajectory_count = trajectory.count();
    }
    // Only the latest radio message is seen each update, so a start is a
    // rising edge between updates; trifinger_manual_start holds it 0.5 s.
    if (manual_start && radio.count() != radio_count) {
      const bool pressed = radio.message().channel[12] > .5;
      if (pressed && !radio_start && !planner.active()) {
        planner.Start();
        std::cout << "Manual start: C3 begins once the fingertips settle on "
                     "the sample." << std::endl;
      }
      radio_start = pressed;
      radio_count = radio.count();
    }
    receiver.get_input_port().FixValue(receiver_context.get(),
                                       joints.message());
    const auto& state =
        receiver.get_output_port().Eval<systems::OutputVector<double>>(
            *receiver_context);
    VectorXd object(13);
    object << Eigen::Map<const VectorXd>(cube.message().position.data(), 7),
        Eigen::Map<const VectorXd>(cube.message().velocity.data(), 6);
    const VectorXd x =
        robot.State(state.GetPositions(), state.GetVelocities(), object);
    planner.Update(x, time, [&](const lcmt_timestamped_saved_traj& reposition) {
      drake::lcm::Publish(&bus,
                          settings.channels.tracking_trajectory_actor_channel,
                          reposition);
    });
    drake::lcm::Publish(&bus,
                        settings.channels.tracking_trajectory_actor_channel,
                        planner.tracking());
    drake::lcm::Publish(&bus, settings.channels.sampling_c3_debug_channel,
                        planner.debug());
    drake::lcm::Publish(&bus, settings.channels.is_c3_mode_channel,
                        planner.mode_message());
    planner.PublishPlannerChannels(&bus);
    PublishState(&bus, settings.channels.c3_actual_state_channel, x, time);
    PublishState(&bus, settings.channels.c3_target_state_channel,
                 planner.target(), time);
    PublishState(&bus, settings.channels.c3_final_target_state_channel,
                 settings.final, time);
    last_time = time;
    ++updates;
  }
  return 0;
}
}  // namespace dairlib::trifinger_llm

#ifndef DAIRLIB_TRIFINGER_NO_MAIN
DEFINE_string(task, "yaw_180", "Trifinger task: yaw_180, pivot, jack or anything");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_string(
    controller_parameters,
    "",
    "Controller parameter file");
DEFINE_int32(steps, 0,
             "Stop after this many measured controller updates (0: forever)");
DEFINE_int32(profile_c3_steps, 0,
             "Benchmark native C3 updates without LCM or simulation");
DEFINE_int32(goal_seed, -1,
             "Seed for a kRandom final goal (negative: nondeterministic)");
DEFINE_bool(manual, false,
            "Jack only: the final goal is one random topple of the initial "
            "stance, and C3 starts on a radio channel 12 rising edge "
            "(trifinger_manual_start or the Xbox Y button)");

int ProfileC3(const dairlib::trifinger_llm::Settings& settings, int steps) {
  using namespace dairlib::trifinger_llm;
  ReducedModel model(settings.controller.object_models.at(0),
                     settings.task.ground_contacts);
  dairlib::systems::LLMC3Controller controller(
      *model.plant, model.context, *model.autodiff, model.ad_context.get(),
      model.pairs, settings.controller, 3);
  controller.set_position_constraints_enabled(settings.task.c3_position_constraints);
  controller.set_velocity_constraints_enabled(settings.task.c3_velocity_constraints);
  auto context = controller.CreateDefaultContext();
  dairlib::lcmt_radio_out radio{};
  radio.channel[12] = 1;
  controller.get_input_port_radio().FixValue(context.get(), radio);
  controller.get_input_port_sample().FixValue(context.get(), settings.initial_tips);
  controller.get_input_port_target().FixValue(context.get(), settings.final);
  controller.get_input_port_final_target().FixValue(context.get(), settings.final);
  controller.get_input_port_reposition_ready().FixValue(context.get(), VectorXd::Ones(1));
  std::array<double, 6> totals{};
  std::vector<double> times;
  double first_ms = 0;
  const int warmup = 5;
  for (int i = 0; i < steps + warmup; ++i) {
    VectorXd x = settings.final;
    const double angle = .05 * std::sin(.2 * i);
    if (!model.plant->HasBodyNamed("cube")) {
      // Keep the jack's (or object's) resting support; perturb only its yaw.
      const Eigen::Vector4d q = settings.final.segment<4>(9);
      const Eigen::Quaterniond yawed =
          Eigen::Quaterniond(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ())) *
          Eigen::Quaterniond(q[0], q[1], q[2], q[3]);
      x.segment<4>(9) << yawed.w(), yawed.x(), yawed.y(), yawed.z();
    } else if (model.plant->HasBodyNamed("cube") &&
               settings.task.ground_contacts == 8) {
      x.segment<4>(9) = Eigen::Vector4d(std::cos(angle / 2), std::sin(angle / 2), 0, 0);
      x[15] = .05 * (std::abs(std::cos(angle)) + std::abs(std::sin(angle))) + .002;
    } else {
      x.segment<4>(9) = Eigen::Vector4d(std::cos(angle / 2), 0, 0, std::sin(angle / 2));
    }
    x[13] += .001 * std::sin(.1 * i);
    for (int finger = 0; finger < 3; ++finger)
      x[3 * finger] += .001 * std::sin(.17 * i + finger);
    const double time = (i + 1) * settings.controller.sampling_c3_options.planning_dt_pose;
    context->SetTime(time);
    dairlib::systems::TimestampedVector<double> measured(x);
    measured.set_timestamp(time);
    controller.get_input_port_lcs_state().FixValue(context.get(), measured);
    auto discrete = controller.AllocateDiscreteVariables();
    controller.CalcForcedDiscreteVariableUpdate(*context, discrete.get());
    context->get_mutable_discrete_state().SetFrom(*discrete);
    const auto& timing = controller.last_plan_timing();
    if (i == 0) first_ms = timing[5];
    if (i < warmup) continue;
    for (int stage = 0; stage < 6; ++stage) totals[stage] += timing[stage];
    times.push_back(timing[5]);
  }
  std::sort(times.begin(), times.end());
  std::cout << "C3_PROFILE {\"steps\":" << steps << ",\"first_ms\":" << first_ms;
  const std::array<const char*, 6> names{"preparation_ms", "lcs_ms", "qp_setup_ms", "solve_ms", "output_ms", "total_ms"};
  for (int stage = 0; stage < 6; ++stage)
    std::cout << ",\"" << names[stage] << "\":" << totals[stage] / steps;
  std::cout << ",\"p50_ms\":" << times[times.size() / 2]
            << ",\"p95_ms\":" << times[static_cast<size_t>(.95 * (times.size() - 1))]
            << ",\"compute_hz\":" << 1000 * steps / totals[5] << "}\n";
  return 0;
}
int main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  dairlib::trifinger_llm::Settings settings(FLAGS_controller_parameters, FLAGS_task);
  const unsigned seed =
      FLAGS_goal_seed < 0 ? std::random_device{}() : FLAGS_goal_seed;
  if (FLAGS_manual) {
    DRAKE_THROW_UNLESS(FLAGS_task == "jack");
    dairlib::trifinger_llm::ToppleFinalGoal(&settings, seed);
  } else {
    dairlib::trifinger_llm::RandomizeFinalGoal(&settings, seed);
  }
  if (FLAGS_profile_c3_steps > 0)
    return ProfileC3(settings, FLAGS_profile_c3_steps);
  return dairlib::trifinger_llm::RunController(settings, FLAGS_lcm_url,
                                               FLAGS_steps, false, FLAGS_manual);
}
#endif
