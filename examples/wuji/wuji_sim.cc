#include <sstream>

#include <gflags/gflags.h>

#include "dairlib/lcmt_c3_state.hpp"
#include "examples/sampling_c3/parameter_headers/visualizer_params.h"
#include "examples/wuji/wuji_fingertip_model.h"
#include "examples/wuji/wuji_utils.h"
#include "examples/wuji/wuji_reduced_model.h"
#include "systems/robot_lcm_systems.h"

#include "drake/geometry/meshcat_visualizer.h"
#include "drake/geometry/proximity_properties.h"
#include "drake/lcm/drake_lcm.h"
#include "drake/multibody/meshcat/contact_visualizer.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"
#include "drake/systems/lcm/lcm_interface_system.h"
#include "drake/systems/lcm/lcm_publisher_system.h"
#include "drake/systems/lcm/lcm_subscriber_system.h"

namespace dairlib::wuji {
Actuation::Actuation(const Settings& s)
    : settings_(s), standby_q_(s.initial_q) {
  const auto hand = AddHand(&plant_, nullptr, s.hand);
  plant_.Finalize();
  plant_context_ = plant_.CreateDefaultContext();
  efforts_.resize(20);
  for (auto ai : plant_.GetJointActuatorIndices(hand))
    efforts_[plant_.get_joint_actuator(ai).input_start()] =
        plant_.get_joint_actuator(ai).effort_limit();
  DeclareVectorInputPort("hand_state", drake::systems::BasicVector<double>(40));
  DeclareVectorInputPort("command", systems::TimestampedVector<double>(20));
  DeclareDiscreteState(20);
  DeclarePeriodicDiscreteUpdateEvent(1 / s.sim.wuji_publish_rate, 0,
                                     &Actuation::Update);
  DeclareVectorOutputPort("torque", drake::systems::BasicVector<double>(20),
                          &Actuation::Output);
}
drake::systems::EventStatus Actuation::Update(
    const Context& context,
    drake::systems::DiscreteValues<double>* state) const {
  const auto qv = get_input_port_hand_state().Eval(context);
  const auto* command = EvalVectorInput<systems::TimestampedVector>(context, 1);
  if (command->get_timestamp() > 0 &&
      command->get_timestamp() > received_stamp_ &&
      command->get_data().allFinite()) {
    received_stamp_ = command->get_timestamp();
    pending_.push_back({received_stamp_ + settings_.sim.actuator_delay,
                        command->get_data(), std::chrono::steady_clock::now()});
    if (pending_.size() > 256) pending_.pop_front();
  }
  const auto& s = settings_.sim;
  while (!pending_.empty() &&
         pending_.front().time <= context.get_time() + 1e-9) {
    command_ = pending_.front();
    pending_.pop_front();
  }
  const bool active =
      command_ && context.get_time() - command_->time <= s.command_timeout &&
      std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                    command_->received)
              .count() <= s.command_timeout;
  VectorXd tau;
  if (active)
    tau = command_->torque;
  else {
    if (was_active_) standby_q_ = qv.head(20);
    plant_.SetPositions(plant_context_.get(), qv.head(20));
    plant_.SetVelocities(plant_context_.get(), qv.tail(20));
    const VectorXd accel = (s.standby_joint_kp * (standby_q_ - qv.head(20)) -
                            s.standby_joint_kd * qv.tail(20))
                               .cwiseMax(-s.standby_joint_acceleration)
                               .cwiseMin(s.standby_joint_acceleration);
    MatrixXd M(20, 20);
    plant_.CalcMassMatrix(*plant_context_, &M);
    VectorXd bias(20);
    plant_.CalcBiasTerm(*plant_context_, &bias);
    tau =
        M * accel + bias - plant_.CalcGravityGeneralizedForces(*plant_context_);
  }
  was_active_ = active;
  state->get_mutable_vector().SetFromVector(
      tau.cwiseMax(-efforts_).cwiseMin(efforts_));
  return drake::systems::EventStatus::Succeeded();
}
void Actuation::Output(const Context& context,
                       drake::systems::BasicVector<double>* out) const {
  out->SetFromVector(context.get_discrete_state_vector().get_value());
}

FingerForceSampler::FingerForceSampler(const Plant& plant, Index hand,
                                       const Settings& settings)
    : plant_(plant),
      hand_(hand),
      side_(settings.hand),
      samples_(std::llround(
          1 / (settings.sim.wuji_publish_rate * settings.sim.dt))) {
  DRAKE_THROW_UNLESS(samples_ > 0);
  set_name("wuji_contact_force_sampler");
  DeclareAbstractInputPort(
      "contact_results",
      drake::Value<drake::multibody::ContactResults<double>>{});
  DeclareVectorInputPort("joint_contact_torque",
                         drake::systems::BasicVector<double>(20));
  DeclareDiscreteState(71);  // sum35, previous mean35, count
  DeclarePeriodicDiscreteUpdateEvent(settings.sim.dt, 0,
                                     &FingerForceSampler::Update);
  DeclareVectorOutputPort("measured_force",
                          systems::TimestampedVector<double>(15),
                          &FingerForceSampler::Output);
  DeclareVectorOutputPort("measured_joint_torque",
                          systems::TimestampedVector<double>(20),
                          &FingerForceSampler::JointTorques);
}
drake::systems::EventStatus FingerForceSampler::Update(
    const Context& context,
    drake::systems::DiscreteValues<double>* values) const {
  VectorXd next = context.get_discrete_state_vector().get_value();
  next.head(15) += FingerContactForces(
      plant_,
      get_input_port(0).Eval<drake::multibody::ContactResults<double>>(context),
      hand_, side_);
  next.segment(15, 20) += get_input_port(1).Eval(context);
  ++next[70];
  if (next[70] >= samples_) {
    next.segment(35, 35) = next.head(35) / next[70];
    next.head(35).setZero();
    next[70] = 0;
  }
  values->get_mutable_vector().SetFromVector(next);
  return drake::systems::EventStatus::Succeeded();
}
void FingerForceSampler::Output(const Context& context,
                                systems::TimestampedVector<double>* out) const {
  out->get_mutable_data() =
      context.get_discrete_state_vector().get_value().segment(35, 15);
  out->set_timestamp(context.get_time());
}
void FingerForceSampler::JointTorques(
    const Context& context, systems::TimestampedVector<double>* out) const {
  out->get_mutable_data() =
      context.get_discrete_state_vector().get_value().segment(50, 20);
  out->set_timestamp(context.get_time());
}
SimulationHorizon::SimulationHorizon(double duration, double period)
    : duration_(duration) {
  DRAKE_THROW_UNLESS(duration > 0 && period > 0);
  DeclareAbstractInputPort("final_target", drake::Value<lcmt_c3_state>{});
  DeclareDiscreteState(
      VectorXd::Constant(1, std::numeric_limits<double>::infinity()));
  DeclarePeriodicDiscreteUpdateEvent(period, 0, &SimulationHorizon::Update);
}
drake::systems::EventStatus SimulationHorizon::Update(
    const Context& context,
    drake::systems::DiscreteValues<double>* values) const {
  const auto& goal = get_input_port().Eval<lcmt_c3_state>(context);
  double finish = end_time(context);
  if (!std::isfinite(finish) && goal.num_states == 53 &&
      goal.state.size() == 53)
    // The shared ObjectStateSender converts time to integer microseconds by
    // truncation. Stay just above the requested boundary so floating-point
    // addition cannot label the terminal sample one microsecond too early.
    finish = std::nextafter(goal.utime * 1e-6 + duration_,
                            std::numeric_limits<double>::infinity());
  values->get_mutable_vector().SetAtIndex(0, finish);
  return drake::systems::EventStatus::Succeeded();
}
}  // namespace dairlib::wuji

#ifndef DAIRLIB_WUJI_NO_MAIN

DEFINE_string(hand, "right", "left or right hand");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_double(duration, std::numeric_limits<double>::infinity(),
              "Simulation duration");
DEFINE_double(realtime_rate, -1, "Override realtime rate; negative uses YAML");
DEFINE_bool(meshcat, false, "Show Meshcat visualization");
DEFINE_int32(meshcat_port, 0,
             "Meshcat port; 0 selects a free port, -1 uses the YAML port");
DEFINE_bool(optuna_scenario, false,
            "Use the centered cube and curled tuning posture");
DEFINE_bool(reduced_model, false, "Use the sphere-contact yaw MPC setup");
DEFINE_bool(yaw_mpc, false, "Use the existing yaw grasp with full-model torque MPC");
DEFINE_bool(roll_mpc, false, "Use the 4cm cube roll grasp with full-model torque MPC");
DEFINE_double(publish_rate, 0.,
              "Override the state/object publish and actuation update rate "
              "(Hz; 0 = sim_params). The fingertip OSC runs at 1000 Hz");
DEFINE_string(object, "cube", "Manipulated object: cube or sphere (4 cm)");
DEFINE_double(tip_standoff, 0.,
              "Start each fingertip sphere this far (m) off the cube "
              "(yaw/roll grasps only)");
DEFINE_bool(true_palm, true,
            "Cube/palm contact against the true (non-convex) wrist mesh: "
            "rigid hydroelastic palm, compliant hydroelastic cube. Point "
            "contact would use the mesh's convex hull, which fills the cup");
DEFINE_double(friction, 0.4,
              "Coulomb friction (static = dynamic) of every hand and object "
              "collision geometry, so of every contact");
DEFINE_double(cube_hydroelastic_modulus, 1e6, "Cube hydroelastic modulus (Pa)");
DEFINE_double(cube_yaw_degrees, 0.,
              "Turn the cube's initial pose by this about the world z axis");
DEFINE_string(grasp, "designed",
              "Starting grasp: designed (the yaw grasp, with --tip_standoff) or "
              "shelf (calibration/<hand>_shelf_grasp.json: the cube on the "
              "middle/ring first links, the thumb behind it; fit_shelf_grasp.py)");
DEFINE_string(initial_q, "",
              "Initial hand posture: 20 comma-separated joint angles (empty: "
              "the standoff/grasp posture)");
DEFINE_double(cube_drop_height, .01,
              "The cube starts this far (m) above settings.initial_cube and "
              "falls onto the palm");
DEFINE_double(cube_hunt_crossley_dissipation, 5.,
              "Cube Hunt-Crossley dissipation (s/m)");
DEFINE_double(duration_from_c3_target, 0,
              "Simulated seconds after the first C3 target (0: disabled)");

namespace dairlib::wuji {
int DoMain(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  auto settings =
      FLAGS_reduced_model ? ReducedSettings(FLAGS_hand)
      : FLAGS_roll_mpc ? RollGraspSettings(FLAGS_hand)
      : FLAGS_yaw_mpc ? YawGraspSettings(FLAGS_hand)
      : FLAGS_optuna_scenario
          ? OptunaSettings(
                FLAGS_hand,
                Load<OptunaScenario>("examples/wuji/optuna_scenario.yaml"))
          : Settings(FLAGS_hand);
  if (FLAGS_reduced_model) settings.sim.publish_efforts = true;
  if (FLAGS_publish_rate > 0) {
    DRAKE_THROW_UNLESS(FLAGS_publish_rate * settings.sim.dt <= 1 + 1e-9);
    settings.sim.wuji_publish_rate = FLAGS_publish_rate;
    settings.sim.object_publish_rate = FLAGS_publish_rate;
  }
  // Fingertip spheres come from the designed cube grasp; then the object.
  const auto spheres = FLAGS_tip_standoff > 0
                           ? FingertipSpheres(settings)
                           : std::array<FingertipSphere, 5>{};
  if (FLAGS_object == "sphere") UseSphereObject(&settings);
  else DRAKE_THROW_UNLESS(FLAGS_object == "cube");
  if (FLAGS_tip_standoff > 0) {
    DRAKE_THROW_UNLESS(FLAGS_yaw_mpc || FLAGS_roll_mpc);
    settings.initial_q =
        StandoffPosture(settings, spheres, FLAGS_tip_standoff);
  }
  // The shelf grasp's posture and cube position replace the standoff's.
  UseGrasp(FLAGS_grasp, &settings);
  if (!FLAGS_initial_q.empty()) {
    // A given hand posture (e.g. fingers placed on a turned cube).
    std::vector<double> values;
    std::stringstream stream(FLAGS_initial_q);
    for (std::string item; std::getline(stream, item, ',');)
      values.push_back(std::stod(item));
    DRAKE_THROW_UNLESS(values.size() == 20);
    settings.initial_q = Eigen::Map<const VectorXd>(values.data(), 20);
  }
  if (FLAGS_cube_yaw_degrees != 0) {
    // The cube turned about the world z axis through its center.
    const Eigen::Quaterniond start(settings.initial_cube[0], settings.initial_cube[1],
                                   settings.initial_cube[2], settings.initial_cube[3]);
    const Eigen::Quaterniond turned =
        Eigen::Quaterniond(Eigen::AngleAxisd(FLAGS_cube_yaw_degrees * M_PI / 180,
                                             Vector3d::UnitZ())) *
        start.normalized();
    settings.initial_cube.head<4>() << turned.w(), turned.x(), turned.y(), turned.z();
  }
  drake::lcm::DrakeLcm bus(FLAGS_lcm_url);
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, settings.sim.dt);
  // Physics always uses the collision geometry declared in the URDF.
  // Inscribed contact spheres belong exclusively to the planning plant.
  const auto hand = AddHand(&plant, &scene_graph, settings.hand, "", false);
  const auto cube = drake::multibody::Parser(&plant)
                        .AddModels(settings.sim.object_models.at(0))
                        .at(0);
  // One Coulomb friction on every hand and object geometry, so every sim
  // contact pair has it (Drake combines a pair's values harmonically).
  {
    const auto& inspector = scene_graph.model_inspector();
    int count = 0;
    for (const auto model : {hand, cube})
      for (const auto body : plant.GetBodyIndices(model))
        for (const auto id : plant.GetCollisionGeometriesForBody(plant.get_body(body))) {
          auto props = *inspector.GetProximityProperties(id);
          const drake::multibody::CoulombFriction<double> friction(FLAGS_friction,
                                                                   FLAGS_friction);
          if (props.HasProperty("material", "coulomb_friction"))
            props.UpdateProperty("material", "coulomb_friction", friction);
          else
            props.AddProperty("material", "coulomb_friction", friction);
          scene_graph.AssignRole(*plant.get_source_id(), id, props,
                                 drake::geometry::RoleAssign::kReplace);
          ++count;
        }
    std::printf("Friction %g on %d hand and object geometries\n", FLAGS_friction, count);
  }
  if (FLAGS_true_palm) {
    // Hydroelastic only for the cube/palm pair; finger links have no
    // hydroelastic properties, so their cube contacts stay point contacts.
    const auto& inspector = scene_graph.model_inspector();
    const auto assign = [&](drake::geometry::GeometryId id, bool rigid) {
      auto props = *inspector.GetProximityProperties(id);
      if (rigid) {
        drake::geometry::AddRigidHydroelasticProperties(&props);
      } else {
        const auto& shape = inspector.GetShape(id);
        const auto* box = dynamic_cast<const drake::geometry::Box*>(&shape);
        const auto* ball = dynamic_cast<const drake::geometry::Sphere*>(&shape);
        DRAKE_THROW_UNLESS(box != nullptr || ball != nullptr);
        drake::geometry::AddCompliantHydroelasticProperties(
            box ? box->size().minCoeff() / 8 : ball->radius() / 4,
            FLAGS_cube_hydroelastic_modulus, &props);
        if (props.HasProperty("material", "hunt_crossley_dissipation"))
          props.UpdateProperty("material", "hunt_crossley_dissipation",
                               FLAGS_cube_hunt_crossley_dissipation);
        else
          props.AddProperty("material", "hunt_crossley_dissipation",
                            FLAGS_cube_hunt_crossley_dissipation);
      }
      scene_graph.AssignRole(*plant.get_source_id(), id, props,
                             drake::geometry::RoleAssign::kReplace);
    };
    const auto& wrist = plant.GetBodyByName(
        settings.hand.substr(0, 1) + "_wrist", hand);
    for (const auto id : plant.GetCollisionGeometriesForBody(wrist))
      assign(id, true);
    for (const auto id : plant.GetCollisionGeometriesForBody(
             plant.GetBodyByName("cube", cube)))
      assign(id, false);
    plant.set_contact_model(
        drake::multibody::ContactModel::kHydroelasticWithFallback);
  }
  plant.Finalize();

  using drake::systems::lcm::LcmPublisherSystem;
  using drake::systems::lcm::LcmSubscriberSystem;
  auto* lcm = builder.AddSystem<drake::systems::lcm::LcmInterfaceSystem>(&bus);
  const drake::systems::OutputPort<double>* actuation_port;
  if (FLAGS_reduced_model) {
    auto* subscriber = builder.AddSystem(
        LcmSubscriberSystem::Make<lcmt_timestamped_saved_traj>(
            settings.channels.tracking_trajectory_actor_channel, lcm));
    auto* actuator = builder.AddSystem<JointPositionActuation>(settings);
    builder.Connect(subscriber->get_output_port(), actuator->get_input_port(1));
    builder.Connect(plant.get_state_output_port(hand),
                    actuator->get_input_port(0));
    actuation_port = &actuator->get_output_port();
  } else {
    auto* command_sub =
        builder.AddSystem(LcmSubscriberSystem::Make<lcmt_robot_input>(
            settings.channels.wuji_input_channel, lcm));
    auto* command_receiver =
        builder.AddSystem<systems::RobotInputReceiver>(plant);
    auto* actuation = builder.AddSystem<Actuation>(settings);
    builder.Connect(command_sub->get_output_port(),
                    command_receiver->get_input_port());
    builder.Connect(command_receiver->get_output_port(),
                    actuation->get_input_port_command());
    builder.Connect(plant.get_state_output_port(hand),
                    actuation->get_input_port_hand_state());
    actuation_port = &actuation->get_output_port();
  }
  builder.Connect(*actuation_port, plant.get_actuation_input_port(hand));

  auto* hand_sender = builder.AddSystem<systems::RobotOutputSender>(
      plant, hand, settings.sim.publish_efforts);
  auto* cube_sender =
      builder.AddSystem<systems::ObjectStateSender>(plant, true, cube);
  auto* hand_pub =
      builder.AddSystem(LcmPublisherSystem::Make<lcmt_robot_output>(
          settings.channels.wuji_state_channel, lcm,
          1 / settings.sim.wuji_publish_rate));
  auto* cube_pub =
      builder.AddSystem(LcmPublisherSystem::Make<lcmt_object_state>(
          settings.channels.object_state_channels.at(0), lcm,
          1 / settings.sim.object_publish_rate));
  builder.Connect(plant.get_state_output_port(hand),
                  hand_sender->get_input_port_state());
  if (settings.sim.publish_efforts)
    builder.Connect(*actuation_port,
                    hand_sender->get_input_port_effort());
  builder.Connect(plant.get_state_output_port(cube),
                  cube_sender->get_input_port_state());
  builder.Connect(hand_sender->get_output_port(), hand_pub->get_input_port());
  builder.Connect(cube_sender->get_output_port(), cube_pub->get_input_port());

  // Keep the joint-state diagnostic available even before the planner starts.
  auto* hand_receiver =
      builder.AddSystem<systems::RobotOutputReceiver>(plant, hand);
  auto* cube_receiver =
      builder.AddSystem<systems::ObjectStateReceiver>(plant, cube);
  auto* kinematics = builder.AddSystem<WujiKinematics>(settings);
  auto* state_sender = builder.AddSystem<WujiStateSender>(53, "x");
  auto* state_pub = builder.AddSystem(LcmPublisherSystem::Make<lcmt_c3_state>(
      settings.channels.lcs_state_channel, lcm,
      1 / settings.sim.wuji_publish_rate));
  builder.Connect(hand_sender->get_output_port(),
                  hand_receiver->get_input_port());
  builder.Connect(cube_sender->get_output_port(),
                  cube_receiver->get_input_port());
  builder.Connect(hand_receiver->get_output_port(),
                  kinematics->get_input_port_hand_state());
  builder.Connect(cube_receiver->get_output_port(),
                  kinematics->get_input_port_object_state());
  builder.Connect(kinematics->get_output_port_lcs_state(),
                  state_sender->get_input_port());
  builder.Connect(state_sender->get_output_port(), state_pub->get_input_port());

  auto* contact_sampler =
      builder.AddSystem<FingerForceSampler>(plant, hand, settings);
  auto* force_sender =
      builder.AddSystem<WujiStateSender>(15, "fingertip_force");
  auto* force_pub = builder.AddSystem(LcmPublisherSystem::Make<lcmt_c3_state>(
      settings.channels.finger_contact_forces_channel, lcm,
      1 / settings.sim.wuji_publish_rate));
  builder.Connect(plant.get_contact_results_output_port(),
                  contact_sampler->get_input_port(0));
  builder.Connect(contact_sampler->get_output_port(0),
                  force_sender->get_input_port());
  builder.Connect(force_sender->get_output_port(), force_pub->get_input_port());

  builder.Connect(plant.get_generalized_contact_forces_output_port(hand),
                  contact_sampler->get_input_port(1));
  auto* torque_sender =
      builder.AddSystem<WujiStateSender>(20, "joint_contact_torque");
  auto* torque_pub = builder.AddSystem(LcmPublisherSystem::Make<lcmt_c3_state>(
      settings.channels.joint_contact_torques_channel, lcm,
      1 / settings.sim.wuji_publish_rate));
  builder.Connect(contact_sampler->get_output_port(1),
                  torque_sender->get_input_port());
  builder.Connect(torque_sender->get_output_port(),
                  torque_pub->get_input_port());

  SimulationHorizon* horizon = nullptr;
  DRAKE_THROW_UNLESS(FLAGS_duration_from_c3_target >= 0);
  if (FLAGS_duration_from_c3_target > 0) {
    auto* goal_sub = builder.AddSystem(LcmSubscriberSystem::Make<lcmt_c3_state>(
        settings.channels.c3_final_target_state_channel, lcm));
    horizon = builder.AddSystem<SimulationHorizon>(
        FLAGS_duration_from_c3_target, 1 / settings.sim.wuji_publish_rate);
    builder.Connect(goal_sub->get_output_port(), horizon->get_input_port());
  }
  if (FLAGS_meshcat || settings.sim.visualize_drake_sim) {
    const auto vis =
        Load<SamplingC3VisualizerParams>(settings.controller.vis_params_file);
    drake::geometry::MeshcatParams mp;
    if (FLAGS_meshcat_port == 0)
      mp.port = std::nullopt;
    else
      mp.port = FLAGS_meshcat_port < 0
                    ? Load<MeshcatSettings>(settings.controller.vis_params_file)
                          .meshcat_port
                    : FLAGS_meshcat_port;
    auto meshcat = std::make_shared<drake::geometry::Meshcat>(mp);
    meshcat->SetCameraPose(vis.camera_pose, vis.camera_target);
    drake::geometry::MeshcatVisualizerParams vp;
    vp.publish_period = 1 / vis.visualizer_publish_rate;
    drake::geometry::MeshcatVisualizer<double>::AddToBuilder(
        &builder, scene_graph, meshcat, vp);
    if (FLAGS_yaw_mpc || FLAGS_roll_mpc) {
      drake::multibody::meshcat::ContactVisualizer<double>::AddToBuilder(
          &builder, plant, meshcat);
      std::cout << "Green arrows show measured physical contact forces."
                << std::endl;
    }
    std::cout << meshcat->web_url() << std::endl;
  }
  auto diagram = builder.Build();
  drake::systems::Simulator<double> simulator(*diagram);
  simulator.set_target_realtime_rate(FLAGS_realtime_rate < 0
                                         ? settings.sim.realtime_rate
                                         : FLAGS_realtime_rate);
  auto& pc =
      plant.GetMyMutableContextFromRoot(&simulator.get_mutable_context());
  plant.SetPositions(&pc, hand, settings.initial_q);
  // The cube starts above its resting pose and falls onto the palm, so it
  // settles where the contact puts it (no initial penetration).
  VectorXd cube_start = settings.initial_cube;
  cube_start[6] += FLAGS_cube_drop_height;
  plant.SetPositions(&pc, cube, cube_start);
  simulator.Initialize();
  if (!horizon) {
    simulator.AdvanceTo(FLAGS_duration);
  } else {
    // LCM and all publishers remain diagram systems. This bounded AdvanceTo
    // only supplies the finite tuning horizon; it never polls or publishes LCM.
    const auto& hc = horizon->GetMyContextFromRoot(simulator.get_context());
    while (simulator.get_context().get_time() <
           std::min(FLAGS_duration, horizon->end_time(hc)) - 1e-12) {
      const double next = std::min({simulator.get_context().get_time() +
                                        1 / settings.sim.wuji_publish_rate,
                                    FLAGS_duration, horizon->end_time(hc)});
      simulator.AdvanceTo(next);
    }
    // AdvanceTo can merge the endpoint with a nearby periodic event (a few
    // floating-point ulps earlier). Pin the publication clock to the requested
    // boundary; the physical state is already there to the loop's 1 ps
    // tolerance.
    simulator.get_mutable_context().SetTime(
        std::min(FLAGS_duration, horizon->end_time(hc)));
    // Publish the terminal state even when the endpoint is between events.
    diagram->ForcedPublish(simulator.get_context());
  }
  std::cout << "Simulated " << simulator.get_context().get_time()
            << " seconds with the " << settings.hand << " hand." << std::endl;
  return 0;
}
}  // namespace dairlib::wuji

int main(int argc, char** argv) { return dairlib::wuji::DoMain(argc, argv); }
#endif
