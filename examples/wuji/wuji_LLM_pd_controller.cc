#include <gflags/gflags.h>

#include "examples/wuji/wuji_utils.h"
#include "systems/framework/lcm_driven_loop.h"
#include "systems/robot_lcm_systems.h"

#include "drake/lcm/drake_lcm.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/systems/framework/diagram_builder.h"
#include "drake/systems/lcm/lcm_publisher_system.h"
#include "drake/systems/lcm/lcm_subscriber_system.h"

namespace dairlib::wuji {
namespace {
VectorXd Read(const lcmt_c3_state& msg, int n) {
  DRAKE_THROW_UNLESS(msg.num_states == n &&
                     msg.state.size() == static_cast<size_t>(n));
  VectorXd value =
      Eigen::Map<const Eigen::VectorXf>(msg.state.data(), n).cast<double>();
  DRAKE_THROW_UNLESS(value.allFinite());
  return value;
}
lcmt_c3_state Message(const VectorXd& value, double t) {
  lcmt_c3_state msg{};
  msg.utime = std::llround(t * 1e6);
  msg.num_states = value.size();
  msg.state.assign(value.data(), value.data() + value.size());
  for (int i = 0; i < value.size(); ++i)
    msg.state_names.push_back("x_" + std::to_string(i));
  return msg;
}
}  // namespace
WujiPdSystem::WujiPdSystem(const Settings& settings, bool spline)
    : settings_(settings), spline_(spline), model_(settings, false) {
  set_name("wuji_llm_pd");
  DeclareVectorInputPort("lcs_state", systems::TimestampedVector<double>(53));
  for (const std::string name : {"sample", "subgoal", "reposition_ready"})
    DeclareAbstractInputPort(name, drake::Value<lcmt_c3_state>{});
  DeclareAbstractInputPort("ee_trajectory", drake::Value<lcmt_saved_traj>{});
  final_goal_.head(20) = settings.initial_q;
  final_goal_.segment<4>(20) =
      settings.controller.goal_params.fixed_target_orientations.at(0);
  final_goal_.segment<3>(24) =
      settings.controller.goal_params.fixed_target_positions.at(0);
  if (settings.hand == "left") final_goal_[24] *= -1;
  output_state_ = DeclareAbstractState(drake::Value<Output>{});
  DeclareForcedUnrestrictedUpdateEvent(&WujiPdSystem::Update);
  for (int i = 0; i < 4; ++i)
    DeclareAbstractOutputPort(
        "trajectory_" + std::to_string(i),
        [] {
          return drake::AbstractValue::Make(lcmt_timestamped_saved_traj{});
        },
        [this, i](const Context& c, drake::AbstractValue* out) {
          out->get_mutable_value<lcmt_timestamped_saved_traj>() =
              c.get_abstract_state<Output>(output_state_).trajectories[i];
        });
  DeclareAbstractOutputPort(
      "debug",
      [] { return drake::AbstractValue::Make(lcmt_sampling_c3_debug{}); },
      [this](const Context& c, drake::AbstractValue* out) {
        out->get_mutable_value<lcmt_sampling_c3_debug>() =
            c.get_abstract_state<Output>(output_state_).debug;
      });
  for (int i = 0; i < 3; ++i)
    DeclareAbstractOutputPort(
        "state_" + std::to_string(i),
        [] { return drake::AbstractValue::Make(lcmt_c3_state{}); },
        [this, i](const Context& c, drake::AbstractValue* out) {
          out->get_mutable_value<lcmt_c3_state>() =
              c.get_abstract_state<Output>(output_state_).states[i];
        });
  ResetController();
}
void WujiPdSystem::ResetController() const {
  controller_ = std::make_unique<systems::LLMPDController>(
      27, 26, settings_.controller,
      systems::LLMPDController::JointSpaceActor{20, 5});
  if (spline_) controller_->UseCubicSpline();
  controller_context_ = controller_->CreateDefaultContext();
}
void WujiPdSystem::ValidateTrajectory(const lcmt_saved_traj& msg) const {
  if (msg.num_trajectories == 0) return;
  const auto& limits =
      settings_.controller.sampling_c3_options.ee_velocity_limits;
  const double cap = std::min(std::abs(limits[0]), std::abs(limits[1]));
  for (const auto& block : msg.trajectories) {
    DRAKE_THROW_UNLESS(block.num_datatypes == 20 &&
                       block.datapoints.size() == 20);
    for (int row = 0; row < 20; ++row) {
      DRAKE_THROW_UNLESS(block.datapoints[row].size() ==
                         static_cast<size_t>(block.num_points));
      for (const double value : block.datapoints[row]) {
        DRAKE_THROW_UNLESS(std::isfinite(value));
        if (block.trajectory_name == "joint_position")
          DRAKE_THROW_UNLESS(value >= model_.lower[row] - 1e-6 &&
                             value <= model_.upper[row] + 1e-6);
        else if (block.trajectory_name == "joint_velocity")
          DRAKE_THROW_UNLESS(std::abs(value) <= cap + 1e-9);
      }
    }
  }
}
drake::systems::EventStatus WujiPdSystem::Update(
    const Context& c, drake::systems::State<double>* state) const {
  const auto* measured = EvalVectorInput<systems::TimestampedVector>(c, 0);
  const double t = measured->get_timestamp();
  const auto& previous = c.get_abstract_state<Output>(output_state_);
  if (t >= previous.stamp && previous.stamp >= 0 &&
      t - previous.stamp <
          settings_.controller.sampling_c3_options.planning_dt_position - 1e-9)
    return drake::systems::EventStatus::Succeeded();
  if (t < previous.stamp) ResetController();
  auto& out = state->get_mutable_abstract_state<Output>(output_state_);
  const auto& sample_msg = get_input_port_sample().Eval<lcmt_c3_state>(c);
  const auto& goal_msg = get_input_port_subgoal().Eval<lcmt_c3_state>(c);
  const auto& ready_msg = get_input_port_ready().Eval<lcmt_c3_state>(c);
  const auto& trajectory = get_input_port_trajectory().Eval<lcmt_saved_traj>(c);
  const VectorXd sample =
      sample_msg.num_states == 20 ? Read(sample_msg, 20) : VectorXd::Zero(20);
  const VectorXd target =
      goal_msg.num_states == 53 ? Read(goal_msg, 53) : final_goal_;
  const bool ready = ready_msg.num_states == 1 && Read(ready_msg, 1)[0] > .5 &&
                     t - ready_msg.utime * 1e-6 >= -1e-6 &&
                     t - ready_msg.utime * 1e-6 <= settings_.osc.max_plan_age;
  controller_context_->SetTime(t);
  controller_->get_input_port_lcs_state().FixValue(controller_context_.get(),
                                                   *measured);
  controller_->get_input_port_sample().FixValue(controller_context_.get(),
                                                sample);
  controller_->get_input_port_target().FixValue(controller_context_.get(),
                                                target);
  controller_->get_input_port_final_target().FixValue(controller_context_.get(),
                                                      final_goal_);
  controller_->get_input_port_reposition_ready().FixValue(
      controller_context_.get(), VectorXd::Constant(1, ready));
  // The broadcaster sends sample/subgoal before the matching trajectory. Wait
  // for a complete proposal rather than accepting the subscriber's zero sample.
  if (!sample.isZero(1e-8)) ValidateTrajectory(trajectory);
  controller_->get_input_port_ee_trajectory().FixValue(
      controller_context_.get(),
      sample.isZero(1e-8) ? lcmt_saved_traj{} : trajectory);
  auto values = controller_->AllocateDiscreteVariables();
  controller_->CalcForcedDiscreteVariableUpdate(*controller_context_,
                                                values.get());
  controller_context_->get_mutable_discrete_state().SetFrom(*values);
  const std::array<const drake::systems::OutputPort<double>*, 4> ports{
      &controller_->get_output_port_traj_execute_actor(),
      &controller_->get_output_port_c3_traj_execute_actor(),
      &controller_->get_output_port_repos_traj_execute_actor(),
      &controller_->get_output_port_is_c3_mode()};
  for (int i = 0; i < 4; ++i)
    out.trajectories[i] =
        ports[i]->Eval<lcmt_timestamped_saved_traj>(*controller_context_);
  out.debug = controller_->get_output_port_debug().Eval<lcmt_sampling_c3_debug>(
      *controller_context_);
  out.states = {Message(measured->get_data(), t), Message(target, t),
                Message(final_goal_, t)};
  out.stamp = t;
  return drake::systems::EventStatus::Succeeded();
}
}  // namespace dairlib::wuji

#ifndef DAIRLIB_WUJI_NO_MAIN

DEFINE_string(hand, "right", "left or right hand");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_bool(spline, false,
            "Treat LLM trajectory knots as a cubic Hermite spline (positions with MuJoCo MPC finite-difference slopes; pair with query --spline) and resample it for the OSC, instead of first-order holds");
namespace dairlib::wuji {
int DoMain(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  const Settings settings(FLAGS_hand);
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
  auto* controller = builder.AddSystem<WujiPdSystem>(settings, FLAGS_spline);
  builder.Connect(cube_sub->get_output_port(), cube_receiver->get_input_port());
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
            &controller->get_input_port_ready()}}) {
    auto* sub = builder.AddSystem(
        LcmSubscriberSystem::Make<lcmt_c3_state>(channel, &lcm));
    builder.Connect(sub->get_output_port(), *port);
  }
  auto* trajectory_sub =
      builder.AddSystem(LcmSubscriberSystem::Make<lcmt_saved_traj>(
          settings.channels.LLM_ee_trajectory, &lcm));
  builder.Connect(trajectory_sub->get_output_port(),
                  controller->get_input_port_trajectory());
  for (const auto& [channel, port] : std::vector<
           std::pair<std::string, const drake::systems::OutputPort<double>*>>{
           {settings.channels.tracking_trajectory_actor_channel,
            &controller->get_output_port_tracking()},
           {settings.channels.c3_trajectory_exec_actor_channel,
            &controller->get_output_port_playback()},
           {settings.channels.repos_trajectory_exec_actor_channel,
            &controller->get_output_port_reposition()},
           {settings.channels.is_c3_mode_channel,
            &controller->get_output_port_mode()}}) {
    auto* pub =
        builder.AddSystem(LcmPublisherSystem::Make<lcmt_timestamped_saved_traj>(
            channel, &lcm, forced));
    builder.Connect(*port, pub->get_input_port());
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
           {settings.channels.c3_target_state_channel,
            &controller->get_output_port_target()},
           {settings.channels.c3_final_target_state_channel,
            &controller->get_output_port_final()}}) {
    auto* pub = builder.AddSystem(
        LcmPublisherSystem::Make<lcmt_c3_state>(channel, &lcm, forced));
    builder.Connect(*port, pub->get_input_port());
  }
  std::shared_ptr<drake::systems::Diagram<double>> diagram = builder.Build();
  systems::LcmDrivenLoop<lcmt_robot_output> loop(
      &lcm, diagram, hand_receiver, settings.channels.wuji_state_channel, true);
  auto& cube_context = diagram->GetMutableSubsystemContext(
      *cube_sub, &loop.get_diagram_mutable_context());
  cube_receiver->InitializeSubscriberPositions(object_plant, cube_context);
  auto& initial = cube_context.get_mutable_abstract_state<lcmt_object_state>(0);
  initial.position.assign(settings.initial_cube.data(),
                          settings.initial_cube.data() + 7);
  std::cout << "Wuji LLM PD: twenty-joint "
            << (FLAGS_spline ? "cubic-spline" : "first-order-hold")
            << " trajectory playback on "
            << settings.channels.LLM_ee_trajectory << std::endl;
  loop.Simulate();
  return 0;
}
}  // namespace dairlib::wuji

int main(int argc, char** argv) { return dairlib::wuji::DoMain(argc, argv); }
#endif
