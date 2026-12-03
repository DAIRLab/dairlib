#include <chrono>
#include <gflags/gflags.h>

#include "examples/trifinger_LLM/trifinger_utils.h"
#include "systems/robot_lcm_systems.h"

#include "drake/geometry/meshcat_visualizer.h"
#include "drake/lcm/drake_lcm.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"
#include "drake/systems/lcm/lcm_interface_system.h"
#include "drake/systems/lcm/lcm_publisher_system.h"
#include "drake/systems/lcm/lcm_subscriber_system.h"
#include "drake/systems/primitives/discrete_time_delay.h"

DEFINE_string(
    controller_parameters,
    "",
    "Controller parameter file");
DEFINE_string(task, "yaw_180", "Trifinger task: yaw_180, pivot, jack or anything");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_double(duration, std::numeric_limits<double>::infinity(),
              "Simulation seconds");
DEFINE_double(realtime_rate, -1, "Override YAML realtime rate");
DEFINE_bool(meshcat, false, "Display simulator in Meshcat");
DEFINE_double(object_dx, 0,
              "Shift the object's initial position (sim_params.yaml "
              "q_init_objects) by this much along world x (m); e.g. so a "
              "figure's start and goal poses don't overlap");
DEFINE_double(object_dy, 0, "As --object_dx, along world y (m)");

namespace dairlib::trifinger_llm {
class Actuation final : public drake::systems::LeafSystem<double> {
 public:
  explicit Actuation(const Settings& settings) : settings_(settings) {
    DeclareVectorInputPort("command", systems::TimestampedVector<double>(9));
    DeclareVectorInputPort("joints", 18);
    DeclareVectorOutputPort("torques", 9, &Actuation::Calc);
  }

 private:
  void Calc(const Context& c, drake::systems::BasicVector<double>* out) const {
    const auto& command =
        get_input_port(0).Eval<systems::TimestampedVector<double>>(c);
    VectorXd torque = command.get_data();
    if (c.get_time() - command.get_timestamp() > .1 ||
        command.get_timestamp() <= 0) {
      const VectorXd joints = get_input_port(1).Eval(c);
      model_.plant.SetPositions(model_.context.get(), joints.head(9));
      torque = 10 * (settings_.sim.q_init_franka - joints.head(9)) -
               joints.tail(9) -
               model_.plant.CalcGravityGeneralizedForces(*model_.context);
    }
    const VectorXd limits = model_.plant.GetEffortUpperLimits();
    out->SetFromVector(torque.cwiseMax(-limits).cwiseMin(limits));
  }
  Settings settings_;
  mutable RobotModel model_;
};
int Main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  Settings settings(FLAGS_controller_parameters, FLAGS_task);
  drake::lcm::DrakeLcm bus(FLAGS_lcm_url);
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, settings.sim.dt);
  const auto robot = AddRobot(&plant, &scene);
  const auto cube =
      AddCubeAndGround(&plant, false, settings.sim.object_models.at(0));
  plant.Finalize();
  auto* lcm = builder.AddSystem<drake::systems::lcm::LcmInterfaceSystem>(&bus);
  using drake::systems::lcm::LcmPublisherSystem;
  using drake::systems::lcm::LcmSubscriberSystem;
  auto* sub = builder.AddSystem(LcmSubscriberSystem::Make<lcmt_robot_input>(
      settings.channels.franka_input_channel, lcm));
  auto* receiver = builder.AddSystem<systems::RobotInputReceiver>(plant);
  auto* actuation = builder.AddSystem<Actuation>(settings);
  builder.Connect(sub->get_output_port(), receiver->get_input_port());
  builder.Connect(receiver->get_output_port(), actuation->get_input_port(0));
  builder.Connect(plant.get_state_output_port(robot),
                  actuation->get_input_port(1));
  const drake::systems::OutputPort<double>* applied =
      &actuation->get_output_port();
  if (settings.sim.actuator_delay > 0) {
    auto* delay = builder.AddSystem<drake::systems::DiscreteTimeDelay>(
        settings.sim.dt,
        static_cast<int>(
            std::ceil(settings.sim.actuator_delay / settings.sim.dt)),
        9);
    builder.Connect(*applied, delay->get_input_port());
    applied = &delay->get_output_port();
  }
  builder.Connect(*applied, plant.get_actuation_input_port(robot));
  auto* robot_sender = builder.AddSystem<systems::RobotOutputSender>(
      plant, robot, settings.sim.publish_efforts);
  auto* cube_sender =
      builder.AddSystem<systems::ObjectStateSender>(plant, true, cube);
  builder.Connect(plant.get_state_output_port(robot),
                  robot_sender->get_input_port_state());
  if (settings.sim.publish_efforts)
    builder.Connect(*applied, robot_sender->get_input_port_effort());
  builder.Connect(plant.get_state_output_port(cube),
                  cube_sender->get_input_port_state());
  auto* robot_pub =
      builder.AddSystem(LcmPublisherSystem::Make<lcmt_robot_output>(
          settings.channels.franka_state_channel, lcm,
          1 / settings.sim.franka_publish_rate));
  auto* cube_pub =
      builder.AddSystem(LcmPublisherSystem::Make<lcmt_object_state>(
          settings.channels.object_state_channels.at(0), lcm,
          1 / settings.sim.object_publish_rate));
  builder.Connect(robot_sender->get_output_port(), robot_pub->get_input_port());
  builder.Connect(cube_sender->get_output_port(), cube_pub->get_input_port());
  if (FLAGS_meshcat || settings.sim.visualize_drake_sim)
    drake::geometry::MeshcatVisualizer<double>::AddToBuilder(
        &builder, scene, std::make_shared<drake::geometry::Meshcat>());
  auto diagram = builder.Build();
  drake::systems::Simulator<double> simulator(*diagram);
  auto& pc =
      plant.GetMyMutableContextFromRoot(&simulator.get_mutable_context());
  plant.SetPositions(&pc, robot, settings.sim.q_init_franka);
  Eigen::VectorXd q_object = settings.sim.q_init_objects.at(0);
  q_object[4] += FLAGS_object_dx;
  q_object[5] += FLAGS_object_dy;
  plant.SetPositions(&pc, cube, q_object);
  simulator.set_target_realtime_rate(FLAGS_realtime_rate < 0
                                         ? settings.sim.realtime_rate
                                         : FLAGS_realtime_rate);
  simulator.set_publish_every_time_step(false);
  // A frozen experiment (SIGSTOP from the figure pmds' freeze_experiment.py)
  // must resume in real time, not fast-forward to catch up with the wall
  // clock: re-baseline the real-time pacing after a wall-clock gap.
  auto last_step_wall_time = std::chrono::steady_clock::now();
  simulator.set_monitor([&](const drake::systems::Context<double>&) {
    const auto now = std::chrono::steady_clock::now();
    if (now - last_step_wall_time > std::chrono::milliseconds(250))
      simulator.ResetStatistics();
    last_step_wall_time = now;
    return drake::systems::EventStatus::Succeeded();
  });
  simulator.Initialize();
  simulator.AdvanceTo(FLAGS_duration);
  return 0;
}
}  // namespace dairlib::trifinger_llm
int main(int argc, char** argv) {
  return dairlib::trifinger_llm::Main(argc, argv);
}
