#include <chrono>
#include <filesystem>
#include <future>
#include <optional>
#include <csignal>
#include <cstdio>
#include <set>
#include <sstream>

#include <gflags/gflags.h>

#include "dairlib/lcmt_c3_state.hpp"
#include "examples/sampling_c3/parameter_headers/visualizer_params.h"
#include "examples/wuji/fingertips/wuji_fingertip_model.h"
#include "examples/wuji/wuji_cube_placement.h"
#include "examples/wuji/wuji_task.h"
#include "examples/wuji/wuji_utils.h"
#include "examples/wuji/wuji_reduced_model.h"
#include "examples/wuji/wuji_reposition.h"
#include "systems/robot_lcm_systems.h"

#include "drake/geometry/meshcat_visualizer.h"
#include "drake/math/roll_pitch_yaw.h"
#include "drake/geometry/proximity_properties.h"
#include "drake/lcm/drake_lcm.h"
#include "drake/lcm/lcm_messages.h"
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
  // The simulated hand's model (with the glove's mass under --glove_covers)
  // for the standby hold's gravity compensation.
  const auto hand = AddHand(&plant_, nullptr, s.hand, HandModelPath(s.hand));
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
void Actuation::Restart(const VectorXd& q, double time) const {
  pending_.clear();
  command_.reset();
  standby_q_ = q;
  was_active_ = false;
  received_stamp_ = std::max(received_stamp_, time);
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
// Diagnostics: the contact wrench on the cube from each finger and the palm
// (6 groups x [force on the cube (3), torque about the cube center (3)],
// world frame) from the point contacts (finger links) and the hydroelastic
// cube/palm contact. Instrumentation only; the physics is unchanged.
class CubeContactWrench final : public drake::systems::LeafSystem<double> {
 public:
  CubeContactWrench(const Plant& plant, Index hand, Index cube,
                    const std::string& side)
      : plant_(plant), context_(plant.CreateDefaultContext()) {
    cube_ = plant.GetBodyByName("cube", cube).index();
    for (int i = 0; i < plant.num_bodies(); ++i) {
      const auto& body = plant.get_body(drake::multibody::BodyIndex(i));
      for (const auto id : plant.GetCollisionGeometriesForBody(body))
        body_of_[id] = body.index();
    }
    for (const auto& index : plant.GetBodyIndices(hand)) {
      const int finger = FingerOfLink(plant.get_body(index).name(), side);
      group_[index] = finger < 0 ? 5 : finger;  // 5: the palm
    }
    DeclareAbstractInputPort(
        "contact_results",
        drake::Value<drake::multibody::ContactResults<double>>{});
    DeclareVectorInputPort(
        "plant_state", drake::systems::BasicVector<double>(
                           plant.num_positions() + plant.num_velocities()));
    DeclareVectorOutputPort("wrench", systems::TimestampedVector<double>(36),
                            &CubeContactWrench::Output);
  }

 private:
  void Output(const Context& context,
              systems::TimestampedVector<double>* out) const {
    const auto& results =
        get_input_port(0).Eval<drake::multibody::ContactResults<double>>(context);
    plant_.SetPositions(context_.get(),
                        get_input_port(1).Eval(context).head(plant_.num_positions()));
    const Vector3d center =
        plant_.EvalBodyPoseInWorld(*context_, plant_.get_body(cube_)).translation();
    VectorXd w = VectorXd::Zero(36);
    // Adds force f on the cube at point p, plus a pure torque, to the group of
    // the body `other` touching it.
    const auto add = [&](drake::multibody::BodyIndex other, const Vector3d& f,
                         const Vector3d& p, const Vector3d& torque) {
      const auto it = group_.find(other);
      if (it == group_.end()) return;
      w.segment<3>(6 * it->second) += f;
      w.segment<3>(6 * it->second + 3) += (p - center).cross(f) + torque;
    };
    for (int k = 0; k < results.num_point_pair_contacts(); ++k) {
      const auto& c = results.point_pair_contact_info(k);
      // contact_force(): the force on body B at the contact point.
      if (c.bodyB_index() == cube_)
        add(c.bodyA_index(), c.contact_force(), c.contact_point(), Vector3d::Zero());
      else if (c.bodyA_index() == cube_)
        add(c.bodyB_index(), -c.contact_force(), c.contact_point(), Vector3d::Zero());
    }
    for (int k = 0; k < results.num_hydroelastic_contacts(); ++k) {
      const auto& c = results.hydroelastic_contact_info(k);
      const auto& surface = c.contact_surface();
      const auto m = body_of_.find(surface.id_M()), n = body_of_.find(surface.id_N());
      if (m == body_of_.end() || n == body_of_.end()) continue;
      // F_Ac_W: the spatial force on geometry M's body at the centroid.
      const auto& F = c.F_Ac_W();
      if (m->second == cube_)
        add(n->second, F.translational(), surface.centroid(), F.rotational());
      else if (n->second == cube_)
        add(m->second, -F.translational(), surface.centroid(), -F.rotational());
    }
    out->get_mutable_data() = w;
    out->set_timestamp(context.get_time());
  }
  const Plant& plant_;
  std::unique_ptr<Context> context_;
  drake::multibody::BodyIndex cube_;
  std::map<drake::geometry::GeometryId, drake::multibody::BodyIndex> body_of_;
  std::map<drake::multibody::BodyIndex, int> group_;
};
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
DEFINE_bool(roll_mpc, false, "Use the 5 cm cube roll grasp with full-model torque MPC");
DEFINE_double(publish_rate, 0.,
              "Override the state/object publish and actuation update rate "
              "(Hz; 0 = sim_params). The fingertip OSC runs at 1000 Hz");
DEFINE_string(object, "cube", "Manipulated object: cube (5 cm) or sphere (4 cm)");
DEFINE_double(tip_standoff, 0.,
              "Start each fingertip sphere this far (m) off the cube "
              "(yaw/roll grasps only)");
DEFINE_bool(true_palm, true,
            "Cube/palm contact against the true (non-convex) wrist mesh: "
            "rigid hydroelastic palm, compliant hydroelastic cube. Point "
            "contact would use the mesh's convex hull, which fills the cup");
DEFINE_double(friction, 0.5,
              "Coulomb friction (static = dynamic) of every hand and object "
              "collision geometry (0.5: the hardware's high-friction glove)");
DEFINE_double(table_friction, 0.3,
              "Coulomb friction (static = dynamic) of the table surface");
DEFINE_bool(compliant_contact, false,
            "--glove_covers: compliant glove contact (hydroelastic glove "
            "pieces, --glove_pressure_gradient, and the fingers' point-contact "
            "--glove_stiffness). false: rigid, like C3's model: the same glove "
            "pieces and object hull meet in Drake's stiff point contact");
DEFINE_bool(glove, true,
            "Model the hardware's compliant glove on the finger links (and "
            "the mount): their point contacts get --glove_stiffness and "
            "--glove_hunt_crossley_dissipation instead of Drake's near-rigid "
            "default. Hydroelastic finger links (contact patches) were tried "
            "and cost too much for real time at 1 kHz. The wrist stays a "
            "rigid hydroelastic mesh against the compliant object (its "
            "modulus is the palm's glove)");
DEFINE_bool(glove_covers, false,
            "Use the glove URDF (urdf/<hand>_glove.urdf, helpers/"
            "make_glove_urdf.py): Wuji's Hand 2.1 glove cover pieces over the "
            "palm, knuckles, MCP housings and middle phalanges. Contact: a "
            "rigid hydroelastic object against a compliant glove (the palm "
            "and each covered link as convex pieces, compliant.json; "
            "--glove_pressure_gradient); uncovered links keep point contact");
DEFINE_bool(coarse_object, true,
            "Object contact on its coarse hull (<mesh>_sim.obj next to the "
            "object's convex mesh, helpers/make_sim_object_meshes.py), for "
            "real time; the jack's capsules get a coarser mesh");
DEFINE_double(glove_pressure_gradient, 5e7,
              "--glove_covers: the compliant glove pieces' hydroelastic "
              "pressure gradient (Pa/m; each piece's modulus is this times its "
              "depth). 5e7 matches the old compliant cube's (1e6 Pa, 20 mm)");
DEFINE_double(glove_stiffness, 2000.,
              "Glove point-contact stiffness per finger-link contact (N/m): "
              "~1 mm of penetration at 2 N");
DEFINE_double(glove_hunt_crossley_dissipation, 10.,
              "Glove Hunt-Crossley dissipation (s/m)");
DEFINE_double(contact_report_period, 0.,
              "Diagnostics: print every this many simulated seconds each "
              "finger's and the palm's contact force on the object and the "
              "deepest finger/object penetration (convex hulls), plus the "
              "realtime factor (0: off)");
DEFINE_double(cube_hydroelastic_modulus, 1e6, "Cube hydroelastic modulus (Pa)");
DEFINE_double(cube_yaw_degrees, 0.,
              "Turn the cube's initial pose by this about the world z axis");
DEFINE_double(cube_start_dy, 0.,
              "Shift the cube's initial position by this (m) along world y "
              "(negative: toward the wrist); the hand posture is unchanged");
DEFINE_string(grasp, "designed",
              "Starting grasp: designed (the yaw grasp, with --tip_standoff) or "
              "shelf (calibration/<hand>_shelf_grasp.json: the cube on the "
              "middle/ring first links, the thumb behind it; fit_shelf_grasp.py)");
DEFINE_string(task, "",
              "Object/scene task folder (wuji_task.h), e.g. jack/palm_up: its "
              "parameters, object, start and scene replace the other settings");
DEFINE_string(initial_q, "",
              "Initial hand posture: 20 comma-separated joint angles (empty: "
              "the standoff/grasp posture)");
DEFINE_string(object_start, "",
              "Override the object's start pose: 7 comma-separated values, "
              "quaternion WXYZ then world XYZ (before --cube_start_dy, "
              "--cube_yaw_degrees and --cube_drop_height)");
DEFINE_bool(wait_for_command, false,
            "Hold simulated time at 0, publishing the initial state, until the "
            "first hand command arrives (in-hand starts: the object must not "
            "fall before the OSC holds it)");
DEFINE_double(cube_drop_height, .01,
              "The cube starts this far (m) above settings.initial_cube and "
              "falls onto the palm");
DEFINE_double(cube_hunt_crossley_dissipation, 5.,
              "Cube Hunt-Crossley dissipation (s/m)");
DEFINE_string(cube_wrench_channel, "WUJI_CUBE_CONTACT_WRENCH",
              "Diagnostics: lcmt_c3_state of the contact wrench on the cube "
              "per finger (thumb..pinky) and the palm, 6 x [force (3), torque "
              "about the cube center (3)], world frame (N, N m)");
DEFINE_double(duration_from_c3_target, 0,
              "Simulated seconds after the first C3 target (0: disabled)");
DEFINE_double(edit_clearance, .001,
              "Paused cube yaw edits (figure mode): the fingers' clearance "
              "from the turned cube (m)");
DEFINE_double(edit_budget, 2., "Paused cube yaw edits: IK time limit (s)");
DEFINE_double(edit_max_lift, .005,
              "Paused cube yaw edits: the most the turned cube is lifted to "
              "rest on the palm and first links as before (m)");
DEFINE_bool(start_pose_from_visualizer, false,
            "Start from the cube pose set on wuji_visualizer --cube_pose_edit's "
            "sliders (kSimStartPoseChannel, waited for up to 0.5 s; none heard "
            "or the sliders at their start: the usual start)");
DEFINE_double(edit_drop, .0005,
              "Cube pose edits (WUJI_SIM_EDIT_REQUEST cube_x..cube_yaw, e.g. "
              "the visualizer's --cube_pose_edit sliders): the cube is placed "
              "this far (m) above where it first touches the palm, then "
              "settles");

namespace dairlib::wuji {
namespace {
volatile std::sig_atomic_t g_paused = 0;
void OnPauseSignal(int signal) { g_paused = signal == SIGUSR1; }
}  // namespace
int DoMain(int argc, char** argv) {
  // First, so a pause signal never finds the default action (terminate).
  struct sigaction action {};
  action.sa_handler = OnPauseSignal;
  action.sa_flags = SA_RESTART;
  sigemptyset(&action.sa_mask);
  sigaction(SIGUSR1, &action, nullptr);
  sigaction(SIGUSR2, &action, nullptr);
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
  if (!FLAGS_task.empty()) {
    DRAKE_THROW_UNLESS(FLAGS_object == "cube" && FLAGS_tip_standoff == 0);
    UseTask(FLAGS_task, &settings);
  }
  if (!FLAGS_initial_q.empty()) {
    // A given hand posture (e.g. fingers placed on a turned cube).
    std::vector<double> values;
    std::stringstream stream(FLAGS_initial_q);
    for (std::string item; std::getline(stream, item, ',');)
      values.push_back(std::stod(item));
    DRAKE_THROW_UNLESS(values.size() == 20);
    settings.initial_q = Eigen::Map<const VectorXd>(values.data(), 20);
  }
  if (!FLAGS_object_start.empty()) {
    std::vector<double> values;
    std::stringstream stream(FLAGS_object_start);
    for (std::string item; std::getline(stream, item, ',');)
      values.push_back(std::stod(item));
    DRAKE_THROW_UNLESS(values.size() == 7);
    settings.initial_cube = Eigen::Map<const VectorXd>(values.data(), 7);
  }
  settings.initial_cube[5] += FLAGS_cube_start_dy;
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
  SetGloveCovers(FLAGS_glove_covers);
  const auto hand =
      AddHand(&plant, &scene_graph, settings.hand, HandModelPath(settings.hand), false);
  // The palm: the wrist and, with the glove covers, its pads (cover links
  // of no finger).
  std::set<drake::multibody::BodyIndex> palm_bodies;
  for (const auto body : plant.GetBodyIndices(hand)) {
    const std::string& name = plant.get_body(body).name();
    if (name == settings.hand.substr(0, 1) + "_wrist" ||
        (FingerOfLink(name, settings.hand) < 0 && IsCoverLink(name)))
      palm_bodies.insert(body);
  }
  const auto cube = drake::multibody::Parser(&plant)
                        .AddModels(settings.sim.object_models.at(0))
                        .at(0);
  // The table top (world z = 0) is rigid hydroelastic like the palm.
  std::optional<drake::geometry::GeometryId> table_geometry;
  if (settings.table) {
    const drake::math::RigidTransformd X_table(Vector3d(0, 0, -kTableSize.z() / 2));
    drake::geometry::ProximityProperties props;
    drake::geometry::AddContactMaterial(
        {}, {},
        drake::multibody::CoulombFriction<double>(FLAGS_table_friction, FLAGS_table_friction),
        &props);
    if (FLAGS_true_palm) drake::geometry::AddRigidHydroelasticProperties(&props);
    table_geometry = plant.RegisterCollisionGeometry(
        plant.world_body(), X_table, drake::geometry::Box(kTableSize), "table", props);
    plant.RegisterVisualGeometry(plant.world_body(), X_table,
                                 drake::geometry::Box(kTableSize), "table_visual",
                                 Eigen::Vector4d(.55, .45, .35, 1));
    std::printf("Table surface friction %g\n", FLAGS_table_friction);
  }
  // One Coulomb friction on every hand and object geometry. Drake combines
  // this with the table's coefficient for contact pairs involving the table.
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
    // The object's coarse hull (<mesh>_sim.obj), when it exists.
    const auto coarsen = [&](drake::geometry::GeometryId id) {
      const auto* convex =
          dynamic_cast<const drake::geometry::Convex*>(&inspector.GetShape(id));
      if (!convex || !FLAGS_coarse_object) return;
      const std::string path = convex->source().path().string();
      if (path.size() <= 4 || path.compare(path.size() - 4, 4, ".obj") != 0) return;
      const std::string coarse = path.substr(0, path.size() - 4) + "_sim.obj";
      if (!std::filesystem::exists(coarse)) return;
      scene_graph.ChangeShape(*plant.get_source_id(), id, drake::geometry::Convex(coarse));
      std::printf("Object contact on %s\n", coarse.c_str());
    };
    const auto assign = [&](drake::geometry::GeometryId id, bool rigid) {
      auto props = *inspector.GetProximityProperties(id);
      if (rigid) {
        drake::geometry::AddRigidHydroelasticProperties(&props);
      } else {
        const auto& shape = inspector.GetShape(id);
        // Yaw uses the filleted mesh, while roll uses a sharp box.
        const auto* convex = dynamic_cast<const drake::geometry::Convex*>(&shape);
        const auto* box = dynamic_cast<const drake::geometry::Box*>(&shape);
        const auto* ball = dynamic_cast<const drake::geometry::Sphere*>(&shape);
        // The jack (wuji_task.h): three capsules.
        const auto* capsule = dynamic_cast<const drake::geometry::Capsule*>(&shape);
        DRAKE_THROW_UNLESS(convex != nullptr || box != nullptr || ball != nullptr ||
                           capsule != nullptr);
        coarsen(id);
        drake::geometry::AddCompliantHydroelasticProperties(
            ball      ? ball->radius() / 4
            : capsule ? capsule->radius() * (FLAGS_coarse_object ? 1. : .5)
            // The 2 cm rod: a finer mesh than the 5 cm cube's.
            : settings.object == "rod" ? .004
                                       : kCubeSize / 8,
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
    if (!FLAGS_glove_covers) {
      // Bare hand: the rigid palm mesh against the compliant object.
      for (const auto body : palm_bodies)
        for (const auto id : plant.GetCollisionGeometriesForBody(plant.get_body(body)))
          assign(id, true);
      for (const auto id : plant.GetCollisionGeometriesForBody(
               plant.GetBodyByName("cube", cube)))
        assign(id, false);
    } else {
      // The glove: a rigid object against the compliant glove. The palm (the
      // wrist and its pads) and every covered finger link are convex
      // decompositions (compliant.json; their piece count is the contact
      // resolution), each piece's modulus scaled by its depth so the glove
      // has one pressure gradient. The bare and cover meshes of those bodies
      // stay for hand self collision only; the pieces touch only the object
      // and the scene. Uncovered links (the distal ones) keep point contact
      // (--glove_stiffness).
      const auto contact = Load<GloveContactPieces>("examples/wuji/urdf/wuji/meshes/" + settings.hand +
                                              "/cover/compliant/compliant.json");
      drake::geometry::GeometrySet object_set, originals, pieces, hand_geometry;
      for (const auto id : plant.GetCollisionGeometriesForBody(plant.GetBodyByName("cube", cube))) {
        coarsen(id);
        auto props = *inspector.GetProximityProperties(id);
        // Rigid primitives need a tessellation size: their radius (coarse,
        // for real time). Convex meshes use their own triangles.
        const auto& shape = inspector.GetShape(id);
        if (const auto* capsule = dynamic_cast<const drake::geometry::Capsule*>(&shape))
          drake::geometry::AddRigidHydroelasticProperties(capsule->radius(), &props);
        else if (const auto* ball = dynamic_cast<const drake::geometry::Sphere*>(&shape))
          drake::geometry::AddRigidHydroelasticProperties(ball->radius(), &props);
        else
          drake::geometry::AddRigidHydroelasticProperties(&props);
        scene_graph.AssignRole(*plant.get_source_id(), id, props,
                               drake::geometry::RoleAssign::kReplace);
        object_set.Add(id);
      }
      for (const auto body : plant.GetBodyIndices(hand)) {
        const std::string& name = plant.get_body(body).name();
        const auto ids = plant.GetCollisionGeometriesForBody(plant.get_body(body));
        hand_geometry.Add(ids);
        if (contact.bodies.count(name) || IsCoverLink(name)) originals.Add(ids);
      }
      int count = 0;
      for (const auto& [name, list] : contact.bodies) {
        const auto& body = plant.GetBodyByName(name, hand);
        for (size_t k = 0; k < list.size(); ++k) {
          drake::geometry::ProximityProperties props;
          drake::geometry::AddContactMaterial(
              FLAGS_glove_hunt_crossley_dissipation, {},
              drake::multibody::CoulombFriction<double>(FLAGS_friction, FLAGS_friction), &props);
          // Rigid: no hydroelastic properties, so the convex piece meets the
          // object in point contact.
          if (FLAGS_compliant_contact)
            drake::geometry::AddCompliantHydroelasticProperties(
                list[k].depth, FLAGS_glove_pressure_gradient * list[k].depth, &props);
          const auto id = plant.RegisterCollisionGeometry(
              body, drake::math::RigidTransformd(), drake::geometry::Convex(list[k].mesh),
              name + "_glove_" + std::to_string(k), props);
          pieces.Add(id);
          hand_geometry.Add(id);
          ++count;
        }
      }
      drake::geometry::GeometrySet scene = object_set;
      if (table_geometry) scene.Add(*table_geometry);
      auto filters = scene_graph.collision_filter_manager();
      filters.Apply(drake::geometry::CollisionFilterDeclaration()
                        .ExcludeBetween(originals, scene)
                        .ExcludeBetween(pieces, hand_geometry));
      if (FLAGS_compliant_contact)
        std::printf("Glove: %d compliant pieces (palm %d, %d per covered link), %g Pa/m; "
                    "rigid object\n", count, contact.palm_hulls, contact.cover_hulls,
                    FLAGS_glove_pressure_gradient);
      else
        std::printf("Glove: %d rigid pieces (palm %d, %d per covered link); rigid point "
                    "contact\n", count, contact.palm_hulls, contact.cover_hulls);
    }
    plant.set_contact_model(
        drake::multibody::ContactModel::kHydroelasticWithFallback);
  }
  if (FLAGS_glove && (FLAGS_compliant_contact || !FLAGS_glove_covers)) {
    // The glove: compliant point contact on every hand geometry but the
    // palm's (finger links, their covers and the mount). A finger/object pair combines the
    // two stiffnesses in series; the object's point stiffness is set stiff so
    // the glove's dominates.
    const auto& inspector = scene_graph.model_inspector();
    const auto set = [&](drake::geometry::GeometryId id, double stiffness,
                         double dissipation) {
      auto props = *inspector.GetProximityProperties(id);
      for (const auto& [name, value] :
           {std::pair<const char*, double>{"point_contact_stiffness", stiffness},
            {"hunt_crossley_dissipation", dissipation}}) {
        if (props.HasProperty("material", name))
          props.UpdateProperty("material", name, value);
        else
          props.AddProperty("material", name, value);
      }
      scene_graph.AssignRole(*plant.get_source_id(), id, props,
                             drake::geometry::RoleAssign::kReplace);
    };
    int count = 0;
    for (const auto body : plant.GetBodyIndices(hand)) {
      if (palm_bodies.count(body)) continue;
      for (const auto id : plant.GetCollisionGeometriesForBody(plant.get_body(body))) {
        set(id, FLAGS_glove_stiffness, FLAGS_glove_hunt_crossley_dissipation);
        ++count;
      }
    }
    for (const auto body : plant.GetBodyIndices(cube))
      for (const auto id : plant.GetCollisionGeometriesForBody(plant.get_body(body)))
        set(id, 1e3 * FLAGS_glove_stiffness,
            inspector.GetProximityProperties(id)->GetPropertyOrDefault(
                "material", "hunt_crossley_dissipation",
                FLAGS_cube_hunt_crossley_dissipation));
    std::printf("Glove: point contact %g N/m, %g s/m on %d hand geometries\n",
                FLAGS_glove_stiffness, FLAGS_glove_hunt_crossley_dissipation, count);
  }
  plant.Finalize();

  using drake::systems::lcm::LcmPublisherSystem;
  using drake::systems::lcm::LcmSubscriberSystem;
  auto* lcm = builder.AddSystem<drake::systems::lcm::LcmInterfaceSystem>(&bus);
  const drake::systems::OutputPort<double>* actuation_port;
  Actuation* actuation_system = nullptr;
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
    actuation_system = actuation;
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

  // Diagnostics: per-finger and palm contact wrench on the cube.
  auto* cube_wrench = builder.AddSystem<CubeContactWrench>(plant, hand, cube,
                                                           settings.hand);
  auto* cube_wrench_sender = builder.AddSystem<WujiStateSender>(36, "cube_wrench");
  auto* cube_wrench_pub = builder.AddSystem(LcmPublisherSystem::Make<lcmt_c3_state>(
      FLAGS_cube_wrench_channel, lcm, 1 / settings.sim.wuji_publish_rate));
  builder.Connect(plant.get_contact_results_output_port(),
                  cube_wrench->get_input_port(0));
  builder.Connect(plant.get_state_output_port(), cube_wrench->get_input_port(1));
  builder.Connect(cube_wrench->get_output_port(0),
                  cube_wrench_sender->get_input_port());
  builder.Connect(cube_wrench_sender->get_output_port(),
                  cube_wrench_pub->get_input_port());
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
    if (settings.table)
      meshcat->SetCameraPose(Vector3d(.25, .3, .2), Vector3d(0, -.03, .04));
    else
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
  // The cube's height lock for pose edits and the visualizer's start pose
  // (the same as wuji_visualizer's preview).
  const CubePlacer placer(settings, FLAGS_coarse_object);
  std::unique_ptr<JointRepositionPlanner> clearance_planner;
  // --start_pose_from_visualizer: the visualizer's slider pose, with the
  // fingers it computed (or, if it has not finished, computed here). The
  // start counts as an edit, so the controllers restart from it.
  int start_edits = 0;
  if (FLAGS_start_pose_from_visualizer) {
    drake::lcm::Subscriber<lcmt_c3_state> start_pose(&bus, kSimStartPoseChannel);
    const auto waited = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - waited < std::chrono::milliseconds(500) &&
           start_pose.count() == 0)
      bus.HandleSubscriptions(10);
    const auto& message = start_pose.message();
    if (start_pose.count() == 0 || message.state.size() < 5) {
      std::printf("[wuji_sim] no start pose from the visualizer: the usual start\n");
    } else {
      const auto& v = message.state;
      std::optional<VectorXd> pose;
      VectorXd q;
      if (v.size() == 32) {
        pose = Eigen::Map<const Eigen::VectorXf>(v.data() + 5, 7).cast<double>();
        q = Eigen::Map<const Eigen::VectorXf>(v.data() + 12, 20).cast<double>();
      } else {
        pose = placer.Place(v[0], v[1], v[2], v[3], v[4], FLAGS_edit_drop);
        if (pose) {
          clearance_planner = std::make_unique<JointRepositionPlanner>(settings);
          q = clearance_planner
                  ->ClearOfCube(settings.initial_q, settings.initial_cube, *pose,
                                FLAGS_edit_clearance, FLAGS_edit_budget)
                  .q;
        }
      }
      if (!pose || !pose->allFinite() || !q.allFinite()) {
        std::printf("[wuji_sim] the visualizer's start pose (%.1f, %.1f) mm is not over the "
                    "palm: the usual start\n", 1e3 * v[0], 1e3 * v[1]);
      } else {
        pose->head<4>().normalize();
        plant.SetPositions(&pc, hand, q);
        plant.SetPositions(&pc, cube, *pose);
        start_edits = 1;
        std::printf("[wuji_sim] start pose from the visualizer: xyz (%.1f, %.1f, %.1f) mm, rpy "
                    "(%.0f, %.0f, %.0f) deg, fingers %s\n",
                    1e3 * (*pose)[4], 1e3 * (*pose)[5], 1e3 * (*pose)[6], v[2], v[3], v[4],
                    v.size() == 32 ? "from the visualizer" : "computed here");
        // The edit notice before the first state: the OSC restarts from the
        // measured posture, not settings.initial_q.
        lcmt_c3_state status{};
        status.num_states = 3;
        status.state = {1.f, 0.f, 0.f};
        status.state_names = {"edit_count", "paused", "cube_yaw_degrees"};
        drake::lcm::Publish(&bus, kSimEditChannel, status);
      }
    }
    std::fflush(stdout);
  }
  // After a pause (e.g. figure mode's freeze, SIGSTOP), re-baseline realtime
  // pacing instead of fast-forwarding to catch up with the wall clock.
  auto last_step = std::chrono::steady_clock::now();
  simulator.set_monitor([&](const drake::systems::Context<double>&) {
    const auto now = std::chrono::steady_clock::now();
    if (now - last_step > std::chrono::milliseconds(250))
      simulator.ResetStatistics();
    last_step = now;
    return drake::systems::EventStatus::Succeeded();
  });
  simulator.Initialize();
  if (FLAGS_wait_for_command) {
    drake::lcm::Subscriber<lcmt_robot_input> first_command(
        &bus, settings.channels.wuji_input_channel);
    std::printf("Waiting for the first command on %s\n",
                settings.channels.wuji_input_channel.c_str());
    std::fflush(stdout);
    while (first_command.count() == 0) {
      diagram->ForcedPublish(simulator.get_context());
      bus.HandleSubscriptions(10);
    }
    simulator.ResetStatistics();
  }
  // The run advances in publish periods so it can pause between them:
  // SIGUSR1 pauses (figure mode's freeze, freeze_experiment.py "pause:"),
  // SIGUSR2 resumes. While paused, LCM is still served: the visualizer may
  // turn the cube about the world z axis (kSimEditRequestChannel: degrees
  // from its pose at the pause), and the fingers are moved clear of it.
  const double period = 1 / settings.sim.wuji_publish_rate;
  const auto end_time = [&] {
    return horizon ? std::min(FLAGS_duration,
                              horizon->end_time(horizon->GetMyContextFromRoot(
                                  simulator.get_context())))
                   : FLAGS_duration;
  };
  drake::lcm::Subscriber<lcmt_c3_state> edit_requests(&bus, kSimEditRequestChannel);
  int edit_count = start_edits;
  double edit_time = 0, last_status = -1;
  const auto publish_status = [&](bool paused, double yaw_degrees) {
    lcmt_c3_state status{};
    status.utime = std::llround(edit_time * 1e6);
    status.num_states = 3;
    status.state = {static_cast<float>(edit_count), paused ? 1.f : 0.f,
                    static_cast<float>(yaw_degrees)};
    status.state_names = {"edit_count", "paused", "cube_yaw_degrees"};
    drake::lcm::Publish(&bus, kSimEditChannel, status);
  };
  // Publishes the hand and cube states now (the visualizer draws them).
  const auto publish_state = [&] {
    const auto& root = simulator.get_context();
    drake::lcm::Publish(&bus, settings.channels.wuji_state_channel,
                        hand_sender->get_output_port().Eval<lcmt_robot_output>(
                            hand_sender->GetMyContextFromRoot(root)));
    drake::lcm::Publish(&bus, settings.channels.object_state_channels.at(0),
                        cube_sender->get_output_port().Eval<lcmt_object_state>(
                            cube_sender->GetMyContextFromRoot(root)));
  };
  // How hard the hand holds the cube up: the palm's hydroelastic force
  // estimate (N, the pressure integrated over the contact surface) and the
  // deepest point contact pushing the cube up (m, first links).
  std::set<drake::geometry::GeometryId> cube_geometry;
  for (const auto id : plant.GetCollisionGeometriesForBody(plant.GetBodyByName("cube", cube)))
    cube_geometry.insert(id);
  const auto support = [&](const Context& context) {
    const auto& query = plant.get_geometry_query_input_port()
                            .Eval<drake::geometry::QueryObject<double>>(context);
    std::vector<drake::geometry::ContactSurface<double>> surfaces;
    std::vector<drake::geometry::PenetrationAsPointPair<double>> pairs;
    query.ComputeContactSurfacesWithFallback(
        drake::geometry::HydroelasticContactRepresentation::kTriangle, &surfaces, &pairs);
    double force = 0, depth = 0;
    for (const auto& surface : surfaces) {
      if (!cube_geometry.count(surface.id_M()) && !cube_geometry.count(surface.id_N()))
        continue;
      for (int f = 0; f < surface.num_faces(); ++f)
        force += surface.area(f) *
                 std::max(0., surface.tri_e_MN().EvaluateCartesian(f, surface.centroid(f)));
    }
    for (const auto& pair : pairs) {
      // nhat_BA_W: the direction of the force on A.
      const double up = cube_geometry.count(pair.id_A)   ? pair.nhat_BA_W.z()
                        : cube_geometry.count(pair.id_B) ? -pair.nhat_BA_W.z()
                                                         : 0;
      if (up > .5) depth = std::max(depth, pair.depth);
    }
    return std::pair(force, depth);
  };
  // Cube pose edits (kSimEditRequestChannel, state_names cube_x, cube_y,
  // cube_roll_degrees, cube_pitch_degrees, cube_yaw_degrees): served any time,
  // running or paused. The cube goes to world x, y and the start orientation
  // turned by roll, pitch, yaw (world axes, about its center); its height is
  // locked to where it touches the palm (the wrist and its pads) plus
  // --edit_drop, so it settles in the palm. The fingers go to the IK posture
  // nearest the start posture that clears it (as if the cube had been moved
  // there from its start); velocities are zeroed. While requests keep
  // coming (a slider dragged) simulated time holds and only the cube moves,
  // at once; the fingers move once their IK for the latest pose is done
  // (edit_session).
  const auto is_pose_request = [](const lcmt_c3_state& request) {
    return request.state.size() == 5 && request.state_names.size() == 5 &&
           request.state_names[0] == "cube_x";
  };
  // Moves the cube to the request's pose at once and publishes it (the
  // visualizer draws it while a slider is dragged); false if not over the palm.
  const auto place_cube = [&](const lcmt_c3_state& request) {
    for (const float v : request.state)
      if (!std::isfinite(v)) return false;
    auto& context = plant.GetMyMutableContextFromRoot(&simulator.get_mutable_context());
    const double x = request.state[0], y = request.state[1];
    const auto placed = placer.Place(x, y, request.state[2], request.state[3],
                                     request.state[4], FLAGS_edit_drop);
    if (!placed) {
      std::printf("[wuji_sim] cube pose edit (%.1f, %.1f) mm: REJECTED, not over the palm\n",
                  1e3 * x, 1e3 * y);
      std::fflush(stdout);
      return false;
    }
    const VectorXd& target = *placed;
    plant.SetPositions(&context, cube, target);
    plant.SetVelocities(&context, cube, VectorXd::Zero(plant.num_velocities(cube)));
    publish_state();
    return true;
  };
  // An edit session, from its first request: simulated time holds while the
  // cube is being placed. Each pose request moves the cube at once. 0.2 s
  // after the latest one, the fingers' IK (the posture nearest the start
  // posture that clears the cube) starts on a worker thread, so requests keep
  // moving the cube while it runs; its result is used only if the cube has not
  // moved since. Then the controllers are told (edit notice) and time resumes.
  // True if the cube moved.
  const auto edit_session = [&](bool paused) {
    using Clock = std::chrono::steady_clock;
    int64_t seen = edit_requests.count();
    bool moved = place_cube(edit_requests.message());
    lcmt_c3_state last = edit_requests.message();
    auto changed = Clock::now();
    std::future<JointRepositionPlanner::Clearance> job;
    VectorXd job_cube;
    auto& context = plant.GetMyMutableContextFromRoot(&simulator.get_mutable_context());
    std::optional<JointRepositionPlanner::Clearance> clear;
    double ik_ms = 0;
    Clock::time_point job_started;
    while (true) {
      bus.HandleSubscriptions(5);
      if (edit_requests.count() != seen) {
        seen = edit_requests.count();
        if (is_pose_request(edit_requests.message()) && place_cube(edit_requests.message())) {
          last = edit_requests.message();
          moved = true;
        }
        changed = Clock::now();
      }
      const VectorXd cube_now = plant.GetPositions(context, cube);
      if (job.valid() &&
          job.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        auto result = job.get();
        if (job_cube == cube_now) {
          clear = std::move(result);
          ik_ms = 1e3 * std::chrono::duration<double>(Clock::now() - job_started).count();
          break;
        }
      }
      if (!moved && Clock::now() - changed > std::chrono::milliseconds(200)) break;
      if (moved && !job.valid() && Clock::now() - changed > std::chrono::milliseconds(200)) {
        if (!clearance_planner)
          clearance_planner = std::make_unique<JointRepositionPlanner>(settings);
        job_cube = cube_now;
        job_started = Clock::now();
        job = std::async(std::launch::async, [&planner = *clearance_planner, &settings,
                                              target = cube_now] {
          return planner.ClearOfCube(settings.initial_q, settings.initial_cube, target,
                                     FLAGS_edit_clearance, FLAGS_edit_budget);
        });
      }
    }
    if (!moved) {
      simulator.ResetStatistics();
      return false;
    }
    const double t = simulator.get_context().get_time();
    const VectorXd target = plant.GetPositions(context, cube);
    plant.SetPositions(&context, hand, clear->q);
    plant.SetVelocities(&context, hand, VectorXd::Zero(plant.num_velocities(hand)));
    std::printf("[wuji_sim] cube pose edit: xyz (%.1f, %.1f, %.1f) mm, rpy (%.0f, %.0f, %.0f) "
                "deg: fingers %s (largest joint move from the start posture %.2f rad, "
                "closest finger-cube distance %.1f mm, IK %.0f ms)\n",
                1e3 * target[4], 1e3 * target[5], 1e3 * target[6], last.state[2],
                last.state[3], last.state[4], clear->success ? "clear" : "NOT fully clear",
                (clear->q - settings.initial_q).cwiseAbs().maxCoeff(),
                1e3 * clear->cube_distance, ik_ms);
    std::fflush(stdout);
    ++edit_count;
    edit_time = t;
    // The edit notice first: a controller reading the new state then
    // already knows it was edited.
    publish_status(paused, last.state[4]);
    publish_state();
    if (!paused && actuation_system) actuation_system->Restart(clear->q, t);
    simulator.ResetStatistics();
    return true;
  };
  const auto pause = [&] {
    auto& context = plant.GetMyMutableContextFromRoot(&simulator.get_mutable_context());
    const double t = simulator.get_context().get_time();
    const VectorXd hand_q = plant.GetPositions(context, hand),
                   hand_v = plant.GetVelocities(context, hand),
                   cube_q = plant.GetPositions(context, cube),
                   cube_v = plant.GetVelocities(context, cube);
    const auto [paused_force, paused_depth] = support(context);
    std::printf("[wuji_sim] paused at t = %.3f s\n", t);
    std::fflush(stdout);
    // Requests sent while running are ignored.
    int64_t seen = edit_requests.count();
    double yaw = 0;
    bool edited = false;
    for (int k = 0; k < 3; ++k) publish_status(true, yaw);
    while (g_paused) {
      bus.HandleSubscriptions(20);
      if (edit_requests.count() == seen) continue;
      seen = edit_requests.count();
      const auto& request = edit_requests.message();
      if (is_pose_request(request)) {
        edited = edit_session(true) || edited;
        seen = edit_requests.count();
        continue;
      }
      if (request.state.empty() || !std::isfinite(request.state[0])) continue;
      const double degrees = request.state[0];
      if (degrees == yaw) continue;
      yaw = degrees;
      if (degrees == 0) {
        // Back to the paused state, velocities included.
        plant.SetPositions(&context, hand, hand_q);
        plant.SetVelocities(&context, hand, hand_v);
        plant.SetPositions(&context, cube, cube_q);
        plant.SetVelocities(&context, cube, cube_v);
        std::printf("[wuji_sim] cube yaw edit 0: the paused state\n");
      } else {
        const Eigen::Quaterniond start(cube_q[0], cube_q[1], cube_q[2], cube_q[3]);
        const Eigen::Quaterniond turned =
            Eigen::Quaterniond(Eigen::AngleAxisd(degrees * M_PI / 180, Vector3d::UnitZ())) *
            start.normalized();
        VectorXd turned_q = cube_q;
        turned_q.head<4>() << turned.w(), turned.x(), turned.y(), turned.z();
        // Turned in place, its corners may sink into the palm or a first
        // link: lift it until they hold it about as at the pause (it settles
        // back that far on resume).
        double lift = 0;
        plant.SetPositions(&context, hand, hand_q);
        for (; lift < FLAGS_edit_max_lift; lift += 1e-4) {
          VectorXd lifted = turned_q;
          lifted[6] += lift;
          plant.SetPositions(&context, cube, lifted);
          const auto [force, depth] = support(context);
          if (force <= std::max(1.5 * paused_force, paused_force + .05) &&
              depth <= paused_depth + 1e-4)
            break;
        }
        turned_q[6] += lift;
        if (!clearance_planner)
          clearance_planner = std::make_unique<JointRepositionPlanner>(settings);
        const auto tic = std::chrono::steady_clock::now();
        const auto clear = clearance_planner->ClearOfCube(
            hand_q, cube_q, turned_q, FLAGS_edit_clearance, FLAGS_edit_budget);
        plant.SetPositions(&context, hand, clear.q);
        plant.SetVelocities(&context, hand, VectorXd::Zero(hand_v.size()));
        plant.SetPositions(&context, cube, turned_q);
        plant.SetVelocities(&context, cube, VectorXd::Zero(cube_v.size()));
        std::printf("[wuji_sim] cube yaw edit %+.0f deg (lifted %.1f mm): fingers %s "
                    "(largest joint move %.2f rad, closest finger-cube distance %.1f mm, "
                    "%.0f ms)\n",
                    degrees, 1e3 * lift, clear.success ? "moved clear" : "NOT fully clear",
                    (clear.q - hand_q).cwiseAbs().maxCoeff(), 1e3 * clear.cube_distance,
                    1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - tic)
                              .count());
      }
      std::fflush(stdout);
      edited = true;
      ++edit_count;
      edit_time = t;
      // The edit notice first: a controller reading the new state then
      // already knows it was edited.
      publish_status(true, yaw);
      publish_state();
    }
    if (edited && actuation_system)
      actuation_system->Restart(plant.GetPositions(context, hand), t);
    simulator.ResetStatistics();
    std::printf("[wuji_sim] resumed%s\n", edited ? " from the edited state" : "");
    std::fflush(stdout);
  };
  // Diagnostics (--contact_report_period): per-finger/palm force on the
  // object and the deepest finger/object penetration of the convex hulls.
  std::map<drake::geometry::GeometryId, int> finger_of;
  for (const auto index : plant.GetBodyIndices(hand)) {
    const int f = FingerOfLink(plant.get_body(index).name(), settings.hand);
    if (f >= 0)
      for (const auto id : plant.GetCollisionGeometriesForBody(plant.get_body(index)))
        finger_of[id] = f;
  }
  double next_report = FLAGS_contact_report_period;
  double report_sim = 0;
  auto report_wall = std::chrono::steady_clock::now();
  const auto report_contacts = [&] {
    const auto& root = simulator.get_context();
    const auto& wrench =
        cube_wrench->get_output_port(0)
            .Eval<systems::TimestampedVector<double>>(cube_wrench->GetMyContextFromRoot(root))
            .get_data();
    const auto& query =
        plant.get_geometry_query_input_port()
            .Eval<drake::geometry::QueryObject<double>>(plant.GetMyContextFromRoot(root));
    std::array<double, 5> depth{};
    for (const auto& pair : query.ComputePointPairPenetration()) {
      const bool a = cube_geometry.count(pair.id_A), b = cube_geometry.count(pair.id_B);
      if (a == b) continue;
      const auto it = finger_of.find(a ? pair.id_B : pair.id_A);
      if (it != finger_of.end()) depth[it->second] = std::max(depth[it->second], pair.depth);
    }
    const auto now = std::chrono::steady_clock::now();
    const double t = root.get_time();
    const double rate = (t - report_sim) /
                        std::max(1e-9, std::chrono::duration<double>(now - report_wall).count());
    report_sim = t;
    report_wall = now;
    const Eigen::VectorXd object_q =
        plant.GetPositions(plant.GetMyContextFromRoot(root), cube);
    std::printf("[contact] t=%.2f rt=%.2f object xyz %.4f %.4f %.4f wxyz %.3f %.3f %.3f %.3f",
                t, rate, object_q[4], object_q[5], object_q[6], object_q[0], object_q[1],
                object_q[2], object_q[3]);
    for (int g = 0; g < 6; ++g) {
      std::printf(" | %s %.2fN", g < 5 ? kFingerNames[g].c_str() : "palm",
                  wrench.segment<3>(6 * g).norm());
      if (g < 5) std::printf(" %.0fum", 1e6 * depth[g]);
    }
    std::printf("\n");
    std::fflush(stdout);
  };
  int64_t running_seen = edit_requests.count();
  while (simulator.get_context().get_time() < end_time() - 1e-12) {
    // The sim keeps running while an LLM query is in progress (the
    // controller holds the hand still); only figure mode's freeze pauses it.
    if (g_paused) {
      pause();
      running_seen = edit_requests.count();
    }
    if (edit_requests.count() != running_seen) {
      running_seen = edit_requests.count();
      if (is_pose_request(edit_requests.message())) edit_session(false);
      running_seen = edit_requests.count();
    }
    const double next = std::min(simulator.get_context().get_time() + period, end_time());
    simulator.AdvanceTo(next);
    if (FLAGS_contact_report_period > 0 && next >= next_report - 1e-9) {
      next_report += FLAGS_contact_report_period;
      report_contacts();
    }
    if (next - last_status >= .05 - 1e-9) {
      last_status = next;
      publish_status(false, 0);
    }
  }
  if (horizon) {
    // AdvanceTo can merge the endpoint with a nearby periodic event (a few
    // floating-point ulps earlier). Pin the publication clock to the requested
    // boundary; the physical state is already there to the loop's 1 ps
    // tolerance.
    simulator.get_mutable_context().SetTime(end_time());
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
