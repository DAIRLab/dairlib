// Toy C3 test: the fingertip-only model (five floating XYZ spheres, the cube,
// and the LCS palm box/corner proxies) is both C3's LCS model and the
// simulated plant. A PD or Cartesian impedance controller tracks a
// first-order hold of C3's planned tip positions. C3 and the simulator run in lockstep: each plan is solved on
// the state at t and takes effect at t + solve time (measured wall time, or
// --control_period), with the previous plan applied in between.
#include <chrono>
#include <fstream>
#include <thread>

#include <gflags/gflags.h>

#include "dairlib/lcmt_radio_out.hpp"
#include "examples/wuji/fingertips/wuji_fingertip_model.h"
#include "examples/wuji/fingertips/wuji_fingertip_regrasp.h"
#include "examples/wuji/wuji_reduced_model.h"
#include "examples/wuji/wuji_utils.h"
#include "lcm/lcm_trajectory.h"
#include "systems/controllers/LLM_c3_controller.h"

#include "drake/common/text_logging.h"
#include "drake/common/trajectories/piecewise_polynomial.h"
#include "drake/geometry/meshcat_visualizer.h"
#include "drake/multibody/plant/contact_results.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"
#include "drake/systems/framework/leaf_system.h"

DEFINE_string(hand, "right", "left or right hand");
DEFINE_string(goal_position, "initial",
              "Object position goal: initial (the designed start) or current "
              "(where it rests when C3 starts)");
DEFINE_string(object, "cube", "Manipulated object: cube (5 cm) or sphere (4 cm)");
DEFINE_string(lcs_palm, "box",
              "LCS palm model: box, boxes (tiles of the true wrist mesh), or "
              "urdf (the true wrist mesh surface)");
DEFINE_bool(yaw_mpc, false, "Yaw task (yaw grasp)");
DEFINE_bool(roll_mpc, false, "Roll task (roll grasp)");
DEFINE_double(yaw_degrees, -30., "Signed yaw goal");
DEFINE_double(roll_degrees, -90., "Signed roll goal");
DEFINE_string(c3_options_file,
              "examples/wuji/parameters/fingertip_c3plus_options.yaml",
              "Fingertip-model C3 options");
DEFINE_double(max_reach, .03, "Largest per-axis fingertip workspace (m)");
DEFINE_double(tip_mass, .01, "Fingertip mass (kg), planner and sim");
DEFINE_double(duration, 10., "Simulated seconds");
DEFINE_double(sim_dt, 1e-3, "Simulator time step (s)");
DEFINE_double(kp, 200., "Tip PD stiffness (N/m)");
DEFINE_double(kd, -1., "Tip PD damping (N s/m); negative = critical");
DEFINE_double(max_force, 3., "Per-axis tip force limit (N)");
DEFINE_bool(feedforward, false, "Add C3's planned u to the PD force");
DEFINE_string(controller, "pd", "Tip controller: pd or impedance");
DEFINE_double(impedance_k, 500., "Impedance stiffness K (N/m)");
DEFINE_double(impedance_zeta, 1., "Impedance damping ratio; D = 2 zeta sqrt(K M)");
DEFINE_double(impedance_mass, -1.,
              "Impedance apparent mass M (kg); negative = tip mass");
DEFINE_double(impedance_force_gain, 1.,
              "Scale on C3's planned push u used as the desired contact force");
DEFINE_double(control_period, 0.,
              "Fixed plan latency/period (s); 0 = measured solve time");
DEFINE_string(csv, "", "Per-plan log (CSV)");
DEFINE_double(tip_target_height, NAN,
              "If set, C3's target tip heights are cube center z + this (m)");
DEFINE_double(lookahead_angle, 0.261799,
              "Sub-goal orientation lookahead (rad), as sampling_c3's goal "
              "generator; 0 = target the final goal directly");
DEFINE_double(lookahead_step, 0.01, "Sub-goal position lookahead (m)");
DEFINE_bool(regrasp, false,
            "When C3 stalls, move the tips to new contact locations and resume");
DEFINE_double(stall_window, 1.5, "Regrasp if error drops < stall_progress over this (s)");
DEFINE_double(stall_progress, 1.0, "Minimum progress over stall_window (deg)");
DEFINE_double(success_degrees, 5.73, "Stop when the orientation error is below this");
DEFINE_double(regrasp_clearance, .01, "Back-off distance when repositioning (m)");
DEFINE_string(regrasp_path, "arc",
              "Reposition path: arc or flatten (open flat, then curl)");
DEFINE_double(tip_box_halfwidth, .015,
              "C3 tip workspace: current tip +/- this, every solve (m)");
DEFINE_double(regrasp_gap, .005,
              "Regrasp targets sit this far (m) off the cube surface; C3 "
              "makes the contact");
DEFINE_double(regrasp_segment, .3, "Duration of each reposition segment (s)");
DEFINE_string(regrasp_mode, "ratchet",
              "nearest: face spot nearest the finger's home; ratchet: spot "
              "maximizing yaw lever arm x travel before leaving the box");
DEFINE_double(tip_standoff, 0.,
              "Start the tips this far (m) off the cube, let the cube settle "
              "for --settle s, then reposition (--initial_reposition)");
DEFINE_double(settle, 1., "Settling time before the initial reposition (s)");
DEFINE_string(initial_reposition, "grasp",
              "grasp: back to the designed grasp, carried to the cube's "
              "resting pose");
DEFINE_double(cube_target_dx, 0.,
              "Offset of the cube position target along world x (m)");
DEFINE_double(cube_target_dy, 0.,
              "Offset of the cube position target along world y (m)");
DEFINE_string(c3_log_level, "", "drake log level for C3 internals, e.g. trace");
DEFINE_bool(meshcat, false, "Record the run to meshcat and hold at the end");

namespace dairlib::wuji {
namespace {
using drake::trajectories::PiecewisePolynomial;

// Tracks a first-order hold of planned tip positions. Before the first knot
// and after the last, the reference is clamped and its velocity is zero.
//  pd:        u = Kp e + Kd de [+ u_plan]
//  impedance: closed loop M dde + D de + K e = F_c - F_d per tip, where e =
//             p_ref - p (so the error terms pull toward the plan), F_c is the
//             measured contact force on the tip (previous sim step), and
//             F_d = -gain * u_plan is the desired force on the tip, i.e. the
//             tip pushes the cube with C3's planned u. For a tip of mass m:
//             u = m * pdd_cmd - F_c, pdd_cmd = (K e + D de + F_c - F_d) / M.
class TipController final : public drake::systems::LeafSystem<double> {
 public:
  struct Gains {
    bool impedance;
    double kp, kd, mass, tip_mass, force_gain, max_force;
    bool feedforward;
  };
  TipController(const Gains& gains,
                const std::array<drake::multibody::BodyIndex, 5>& tips)
      : gains_(gains), tips_(tips) {
    DeclareVectorInputPort("x", 43);
    contact_port_ =
        DeclareAbstractInputPort(
            "contact", drake::Value<drake::multibody::ContactResults<double>>())
            .get_index();
    DeclareVectorOutputPort("u", 15, &TipController::Calc);
  }
  const drake::systems::InputPort<double>& get_contact_input_port() const {
    return get_input_port(contact_port_);
  }
  void Hold(const VectorXd& p) {
    positions_ = PiecewisePolynomial<double>(p);
    rates_ = PiecewisePolynomial<double>(VectorXd::Zero(15));
    forces_ = PiecewisePolynomial<double>(VectorXd::Zero(15));
  }
  void SetPlan(const VectorXd& times, const MatrixXd& p, const MatrixXd& u) {
    positions_ = PiecewisePolynomial<double>::FirstOrderHold(times, p);
    rates_ = positions_.derivative();
    forces_ = PiecewisePolynomial<double>::FirstOrderHold(times, u);
  }

 private:
  // Contact force on each tip, world frame.
  VectorXd TipContactForces(const drake::systems::Context<double>& context) const {
    VectorXd force = VectorXd::Zero(15);
    const auto& results =
        get_contact_input_port()
            .Eval<drake::multibody::ContactResults<double>>(context);
    for (int i = 0; i < results.num_point_pair_contacts(); ++i) {
      const auto& info = results.point_pair_contact_info(i);
      for (int f = 0; f < kFingers; ++f) {
        // contact_force() acts on body B; body A gets the opposite.
        if (info.bodyB_index() == tips_[f])
          force.segment<3>(3 * f) += info.contact_force();
        else if (info.bodyA_index() == tips_[f])
          force.segment<3>(3 * f) -= info.contact_force();
      }
    }
    return force;
  }
  void Calc(const drake::systems::Context<double>& context,
            drake::systems::BasicVector<double>* output) const {
    const VectorXd x = get_input_port(0).Eval(context);
    const double t = context.get_time();
    const bool inside =
        t >= positions_.start_time() && t <= positions_.end_time();
    const VectorXd v_ref = inside ? rates_.value(t) : VectorXd::Zero(15);
    const VectorXd e = positions_.value(t) - x.head(15);
    const VectorXd de = v_ref - x.segment(22, 15);
    VectorXd u;
    if (gains_.impedance) {
      const VectorXd contact = TipContactForces(context);
      const VectorXd desired = -gains_.force_gain * forces_.value(t);
      const VectorXd accel =
          (gains_.kp * e + gains_.kd * de + contact - desired) / gains_.mass;
      u = gains_.tip_mass * accel - contact;
    } else {
      u = gains_.kp * e + gains_.kd * de;
      if (gains_.feedforward) u += forces_.value(t);
    }
    output->SetFromVector(
        u.cwiseMax(-gains_.max_force).cwiseMin(gains_.max_force));
  }
  Gains gains_;
  std::array<drake::multibody::BodyIndex, 5> tips_;
  drake::systems::InputPortIndex contact_port_;
  PiecewisePolynomial<double> positions_, rates_, forces_;
};

// Sets one Coulomb friction on a proximity geometry, so every sim contact
// pair has exactly C3's mu_per_pair_type value.
void SetFriction(SceneGraph* scene_graph, const Plant& plant,
                 drake::geometry::GeometryId id, double mu) {
  auto props = *scene_graph->model_inspector().GetProximityProperties(id);
  props.UpdateProperty("material", "coulomb_friction",
                       drake::multibody::CoulombFriction<double>(mu, mu));
  scene_graph->AssignRole(*plant.get_source_id(), id, props,
                          drake::geometry::RoleAssign::kReplace);
}

Vector3d RotationVector(const Eigen::Vector4d& from, const Eigen::Vector4d& to) {
  const Eigen::Quaterniond a(from[0], from[1], from[2], from[3]);
  const Eigen::Quaterniond b(to[0], to[1], to[2], to[3]);
  const Eigen::AngleAxisd delta(b.normalized() * a.normalized().conjugate());
  return delta.angle() * delta.axis();
}

}  // namespace

int DoMain(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  DRAKE_THROW_UNLESS(FLAGS_yaw_mpc != FLAGS_roll_mpc);
  if (!FLAGS_c3_log_level.empty())
    drake::logging::set_log_level(FLAGS_c3_log_level);
  auto settings = FLAGS_roll_mpc ? RollGraspSettings(FLAGS_hand)
                                 : YawGraspSettings(FLAGS_hand);
  settings.lcs_palm = FLAGS_lcs_palm;
  auto& params = settings.controller;
  params.sampling_c3_options = Load<SamplingC3Options>(FLAGS_c3_options_file);
  const auto& options = params.sampling_c3_options;
  DRAKE_THROW_UNLESS(options.resolve_contacts_to_lists ==
                     std::vector<std::vector<int>>({{1, 1, 1, 1, 1, 8}}));
  const auto spheres = FingertipSpheres(settings);
  const VectorXd grasp_q = settings.initial_q;
  const VectorXd grasp_tips =
      FingertipKinematics(settings, spheres).Positions(grasp_q);
  // The fingertip spheres always come from the designed cube grasp (as in
  // the OSC); only then switch the object.
  if (FLAGS_object == "sphere") UseSphereObject(&settings);
  else DRAKE_THROW_UNLESS(FLAGS_object == "cube");
  const ObjectShape shape = LoadObjectShape(settings);
  settings.initial_q = StandoffPosture(settings, spheres, FLAGS_tip_standoff);
  // A sphere is caged by the standoff posture itself (the cube grasp's spots
  // do not lie on it): the grasp reposition closes that standoff radially.
  const VectorXd grasp_seed = shape.sphere ? settings.initial_q : grasp_q;
  const VectorXd grasp_spots =
      shape.sphere
          ? FingertipKinematics(settings, spheres).Positions(settings.initial_q)
          : grasp_tips;
  FingertipKinematics kinematics(settings, spheres);
  FingertipLimits limits =
      FingertipWorkspace(&kinematics, settings.initial_q, FLAGS_max_reach);
  // With regrasps, reachability is checked by IK and C3's workspace boxes
  // move with each grasp, so the toy joints themselves get wide limits.
  const FingertipLimits* joint_limits =
      FLAGS_regrasp || FLAGS_tip_standoff > 0 ? nullptr : &limits;
  params.sampling_c3_options.end_effector_workspace_limits = limits;
  const VectorXd tips0 = kinematics.Positions(settings.initial_q);
  for (int f = 0; f < kFingers; ++f) {
    std::cout << kFingerNames[f] << " tip - cube center (mm): "
              << 1e3 * (tips0.segment<3>(3 * f) -
                        settings.initial_cube.tail<3>()).transpose()
              << " | box rel. cube (mm)";
    for (int axis = 0; axis < 3; ++axis)
      std::cout << " [" << 1e3 * (limits[f][axis][3] - settings.initial_cube[4 + axis])
                << ", " << 1e3 * (limits[f][axis][4] - settings.initial_cube[4 + axis]) << "]";
    std::cout << std::endl;
  }

  // Planner: C3 on the toy model.
  FingertipLcsModel model(settings, spheres, FLAGS_tip_mass, joint_limits);
  systems::LLMC3Controller controller(*model.plant, model.context,
                                      *model.autodiff, model.ad_context.get(),
                                      model.pairs, params, kFingers);
  controller.set_workspace_checks_enabled(false);
  auto c3_context = controller.CreateDefaultContext();
  lcmt_radio_out radio{};
  radio.channel[12] = 1;  // Continuous C3 (no repositioning).
  controller.get_input_port_radio().FixValue(c3_context.get(), radio);
  controller.get_input_port_sample().FixValue(c3_context.get(),
                                              VectorXd::Zero(15));
  controller.get_input_port_reposition_ready().FixValue(c3_context.get(),
                                                        VectorXd::Ones(1));

  // Simulator: the same scene, discrete, point contact, with each contact
  // pair's friction set to C3's per-group mu.
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, FLAGS_sim_dt);
  plant.set_contact_model(drake::multibody::ContactModel::kPoint);
  const auto pairs = AddFingertipScene(&plant, &scene_graph, settings, spheres,
                                       FLAGS_tip_mass, joint_limits);
  const auto& mu = options.mu_per_pair_type;
  for (int f = 0; f < kFingers; ++f) DRAKE_THROW_UNLESS(mu.at(f) == mu.at(0));
  for (int f = 0; f < kFingers; ++f)
    for (const auto id : {pairs[f][0].first(), pairs[f][0].second()})
      SetFriction(&scene_graph, plant, id, mu.at(0));
  for (const auto& pair : pairs.back()) {
    SetFriction(&scene_graph, plant, pair.first(), mu.at(5));
    SetFriction(&scene_graph, plant, pair.second(), mu.at(5));
  }
  plant.Finalize();
  DRAKE_THROW_UNLESS(plant.num_positions() == 22 &&
                     plant.num_velocities() == 21);
  std::array<drake::multibody::BodyIndex, 5> tip_bodies;
  for (int f = 0; f < kFingers; ++f)
    tip_bodies[f] = plant.GetBodyByName("tip_" + kFingerNames[f]).index();
  DRAKE_THROW_UNLESS(FLAGS_controller == "pd" ||
                     FLAGS_controller == "impedance");
  TipController::Gains gains;
  gains.impedance = FLAGS_controller == "impedance";
  gains.tip_mass = FLAGS_tip_mass;
  gains.mass = FLAGS_impedance_mass > 0 ? FLAGS_impedance_mass : FLAGS_tip_mass;
  if (gains.impedance) {
    gains.kp = FLAGS_impedance_k;
    gains.kd = 2 * FLAGS_impedance_zeta * std::sqrt(gains.kp * gains.mass);
  } else {
    gains.kp = FLAGS_kp;
    gains.kd = FLAGS_kd >= 0 ? FLAGS_kd
                             : 2 * std::sqrt(FLAGS_kp * FLAGS_tip_mass);
  }
  gains.force_gain = FLAGS_impedance_force_gain;
  gains.max_force = FLAGS_max_force;
  gains.feedforward = FLAGS_feedforward;
  auto* pd = builder.AddSystem<TipController>(gains, tip_bodies);
  builder.Connect(plant.get_state_output_port(), pd->get_input_port(0));
  builder.Connect(plant.get_contact_results_output_port(),
                  pd->get_contact_input_port());
  builder.Connect(pd->get_output_port(0), plant.get_actuation_input_port());
  std::shared_ptr<drake::geometry::Meshcat> meshcat;
  drake::geometry::MeshcatVisualizer<double>* visualizer = nullptr;
  if (FLAGS_meshcat) {
    meshcat = std::make_shared<drake::geometry::Meshcat>();
    drake::geometry::MeshcatVisualizerParams vis;
    vis.role = drake::geometry::Role::kProximity;
    vis.prefix = "proximity";
    visualizer = &drake::geometry::MeshcatVisualizer<double>::AddToBuilder(
        &builder, scene_graph, meshcat, vis);
  }
  auto diagram = builder.Build();
  drake::systems::Simulator<double> simulator(*diagram);
  auto& pc = plant.GetMyMutableContextFromRoot(&simulator.get_mutable_context());
  VectorXd q0(22);
  q0 << tips0, settings.initial_cube;
  plant.SetPositions(&pc, q0);
  pd->Hold(tips0);
  if (visualizer) visualizer->StartRecording();
  simulator.Initialize();
  int regrasps = 0;
  if (FLAGS_tip_standoff > 0) {
    // Let the cube settle in the palm, then move the tips onto the designed
    // grasp carried to the cube's resting pose (C3 is not running).
    DRAKE_THROW_UNLESS(FLAGS_initial_reposition == "grasp");
    simulator.AdvanceTo(FLAGS_settle);
    VectorXd x = plant.GetPositionsAndVelocities(pc);
    x.segment<4>(15).normalize();
    const RegraspPlan plan =
        PlanGraspReturn(&kinematics, grasp_seed, grasp_spots,
                        settings.initial_cube, x, FLAGS_regrasp_clearance,
                        FLAGS_max_reach, shape);
    limits = plan.limits;
    controller.set_end_effector_workspace_limits(limits);
    const double t = simulator.get_context().get_time();
    const int knots = plan.path.cols();
    VectorXd times(knots);
    for (int k = 0; k < knots; ++k) times[k] = t + k * FLAGS_regrasp_segment;
    pd->SetPlan(times, plan.path, MatrixXd::Zero(15, knots));
    simulator.AdvanceTo(times[knots - 1] + FLAGS_regrasp_segment);
    ++regrasps;
    const VectorXd xs = plant.GetPositions(pc);
    std::printf("settled object position (mm): %.1f %.1f %.1f\n",
                1e3 * x[19], 1e3 * x[20], 1e3 * x[21]);
    std::printf("INITIAL REPOSITION (grasp) at t=%.2f, placed:", t);
    for (int f = 0; f < kFingers; ++f) std::printf(" %d", int(plan.placed[f]));
    std::printf(" | tip error after move (mm):");
    for (int f = 0; f < kFingers; ++f)
      std::printf(" %.1f",
                  1e3 * (xs.segment<3>(3 * f) - plan.targets.segment<3>(3 * f)).norm());
    std::printf("\n");
  }

  const auto cube_body = plant.GetBodyByName("cube").index();
  // Per finger, the cube-normal contact force magnitude; and the palm total.
  const auto contact_forces = [&]() {
    VectorXd force = VectorXd::Zero(6);
    const auto& results =
        plant.get_contact_results_output_port()
            .Eval<drake::multibody::ContactResults<double>>(pc);
    for (int i = 0; i < results.num_point_pair_contacts(); ++i) {
      const auto& info = results.point_pair_contact_info(i);
      const double magnitude = info.contact_force().norm();
      int slot = 5;
      for (int f = 0; f < kFingers; ++f)
        if (info.bodyA_index() == tip_bodies[f] ||
            info.bodyB_index() == tip_bodies[f])
          slot = f;
      if (slot == 5 && info.bodyA_index() != cube_body &&
          info.bodyB_index() != cube_body)
        continue;
      force[slot] += magnitude;
    }
    return force;
  };

  VectorXd goal;
  std::ofstream csv;
  if (!FLAGS_csv.empty()) {
    csv.open(FLAGS_csv);
    csv << "t,solve_ms,err_deg,rx,ry,rz,px,py,pz,wx,wy,wz,plan_rx,plan_ry,plan_rz";
    for (int f = 0; f < kFingers; ++f) csv << ",F_" << kFingerNames[f];
    csv << ",F_palm";
    for (int f = 0; f < kFingers; ++f)
      csv << ",dtip_" << kFingerNames[f] << ",u_" << kFingerNames[f]
          << ",plan_" << kFingerNames[f];
    csv << "\n";
  }
  Eigen::Vector4d quat0;
  double min_error = 1e9, next_print = 0, solve_total = 0;
  int plans = 0;
  Eigen::Matrix<double, 5, 1> touching = Eigen::Matrix<double, 5, 1>::Zero();
  std::cout << "t(s)  rotvec from start (deg)   err(deg)  |F| T/I/M/R/P palm (N)"
               "       tip move (mm)            solve ms"
            << std::endl;
  std::vector<std::pair<double, double>> history;  // (t, error deg)
  double stage_start = simulator.get_context().get_time();
  while (simulator.get_context().get_time() < FLAGS_duration) {
    double t = simulator.get_context().get_time();
    VectorXd x = plant.GetPositionsAndVelocities(pc);
    x.segment<4>(15).normalize();
    if (goal.size() && FLAGS_regrasp) {
      const double error =
          QuaternionError(goal.segment<4>(15), x.segment<4>(15)) * 180 / M_PI;
      if (error < FLAGS_success_degrees) {
        std::printf("SUCCESS at t=%.2f, error %.2f deg, %d regrasps\n", t,
                    error, regrasps);
        break;
      }
      history.emplace_back(t, error);
      // Error FLAGS_stall_window ago (within this stage).
      double past = NAN;
      for (const auto& [th, eh] : history)
        if (th >= stage_start && th <= t - FLAGS_stall_window) past = eh;
      if (!std::isnan(past) && past - error < FLAGS_stall_progress) {
        // New contacts (IK-checked), then a simultaneous reposition: every
        // finger backs off radially from the cube, moves to its target's
        // back-off point, and approaches. The cube rests on the palm.
        const Vector3d center = x.segment<3>(19);
        const Eigen::Quaterniond qc(x[15], x[16], x[17], x[18]);
        const RegraspPlan plan =
            PlanRegrasp(&kinematics, settings.initial_q, tips0, x, goal,
                        FLAGS_regrasp_mode, FLAGS_regrasp_clearance, FLAGS_max_reach,
                        nullptr, shape, FLAGS_regrasp_gap);
        const VectorXd& targets = plan.targets;
        const auto& placed = plan.placed;
        limits = plan.limits;
        controller.set_end_effector_workspace_limits(limits);
        MatrixXd path = plan.path;
        if (FLAGS_regrasp_path == "flatten") {
          // Toy tips have no joints: the hand posture reaching them (IK).
          VectorXd q_now = settings.initial_q;
          for (int f = 0; f < kFingers; ++f)
            kinematics.FingerIk(f, x.segment<3>(3 * f), &q_now);
          path = FlattenCurlPath(&kinematics, q_now, plan.q, plan.targets, x,
                                 FLAGS_regrasp_clearance);
        } else {
          DRAKE_THROW_UNLESS(FLAGS_regrasp_path == "arc");
        }
        const int knots = path.cols();
        VectorXd times(knots);
        for (int k = 0; k < knots; ++k) times[k] = t + k * FLAGS_regrasp_segment;
        pd->SetPlan(times, path, MatrixXd::Zero(15, knots));
        simulator.AdvanceTo(times[knots - 1] + FLAGS_regrasp_segment);
        std::printf("placed:");
        for (int f = 0; f < kFingers; ++f) std::printf(" %d", int(placed[f]));
        std::printf(" | ");
        ++regrasps;
        // The tips stop `regrasp_gap` short; C3's tip goal is the contact.
        goal.head(15) = plan.contacts.size() ? plan.contacts : targets;
        controller.get_input_port_final_target().FixValue(c3_context.get(), goal);
        if (FLAGS_lookahead_angle <= 0)
          controller.get_input_port_target().FixValue(c3_context.get(), goal);
        const VectorXd xs = plant.GetPositions(pc);
        std::printf("REGRASP %d at t=%.2f (error %.1f deg): tip error after move (mm):",
                    regrasps, t, error);
        for (int f = 0; f < kFingers; ++f)
          std::printf(" %.1f", 1e3 * (xs.segment<3>(3 * f) - targets.segment<3>(3 * f)).norm());
        {
          std::printf(" | targets in cube frame (mm):");
          for (int f = 0; f < kFingers; ++f) {
            const Vector3d c = 1e3 * (qc.conjugate() * (targets.segment<3>(3 * f) - center));
            std::printf(" [%.0f %.0f %.0f]", c.x(), c.y(), c.z());
          }
        }
        std::printf(" | cube err now %.1f\n",
                    QuaternionError(goal.segment<4>(15), xs.segment<4>(15)) * 180 / M_PI);
        stage_start = simulator.get_context().get_time();
        continue;
      }
    }
    if (!goal.size()) {
      quat0 = x.segment<4>(15);
      goal = x;
      goal.segment<4>(15) =
          FLAGS_roll_mpc ? RollGoal(quat0, FLAGS_roll_degrees * M_PI / 180)
                         : YawGoal(quat0, FLAGS_yaw_degrees * M_PI / 180);
      goal.segment<3>(19) = FLAGS_goal_position == "current"
                                ? Vector3d(x.segment<3>(19))
                                : Vector3d(settings.initial_cube.tail<3>());
      goal[19] += FLAGS_cube_target_dx;
      goal[20] += FLAGS_cube_target_dy;
      if (!std::isnan(FLAGS_tip_target_height))
        for (int f = 0; f < kFingers; ++f)
          goal[3 * f + 2] = settings.initial_cube[6] + FLAGS_tip_target_height;
      goal.tail(21).setZero();
      controller.get_input_port_target().FixValue(c3_context.get(), goal);
      controller.get_input_port_final_target().FixValue(c3_context.get(), goal);
    }
    if (FLAGS_lookahead_angle > 0) {
      // sampling_c3 GenerateLineTrajectoryWithLookahead: step the cube pose
      // toward the final goal by at most the lookahead angle and distance.
      VectorXd target = goal;
      const Eigen::Quaterniond current(x[15], x[16], x[17], x[18]);
      const Eigen::Quaterniond final_quat(goal[15], goal[16], goal[17], goal[18]);
      const Eigen::AngleAxisd diff(final_quat * current.inverse());
      const Eigen::Quaterniond step(Eigen::AngleAxisd(
          std::min(diff.angle(), FLAGS_lookahead_angle), diff.axis()));
      const Eigen::Quaterniond sub = step * current;
      target.segment<4>(15) << sub.w(), sub.x(), sub.y(), sub.z();
      const Vector3d to_goal = goal.segment<3>(19) - x.segment<3>(19);
      target.segment<3>(19) =
          x.segment<3>(19) +
          (to_goal.norm() > 1e-12
               ? Vector3d(std::min(FLAGS_lookahead_step, to_goal.norm()) *
                          to_goal.normalized())
               : Vector3d::Zero());
      controller.get_input_port_target().FixValue(c3_context.get(), target);
    }
    c3_context->SetTime(t);
    // Workspace boxes follow the tips (as in the C3 controller), so the
    // initial state is always feasible.
    controller.set_end_effector_workspace_limits(
        TipBoxes(x, FLAGS_tip_box_halfwidth));
    const auto& velocity_limits = params.sampling_c3_options.ee_velocity_limits;
    systems::TimestampedVector<double> measured(ClipTipVelocities(
        x, .99 * velocity_limits[0], .99 * velocity_limits[1]));
    measured.set_timestamp(t);
    controller.get_input_port_lcs_state().FixValue(c3_context.get(), measured);
    const auto start = std::chrono::steady_clock::now();
    auto discrete = controller.AllocateDiscreteVariables();
    controller.CalcForcedDiscreteVariableUpdate(*c3_context, discrete.get());
    c3_context->get_mutable_discrete_state().SetFrom(*discrete);
    const auto& message = controller.get_output_port_c3_traj_execute_actor()
                              .Eval<lcmt_timestamped_saved_traj>(*c3_context);
    const double solve = std::chrono::duration<double>(
                             std::chrono::steady_clock::now() - start)
                             .count();
    // Cube rotation C3 plans over its horizon (deg, world frame).
    const LcmTrajectory object(
        controller.get_output_port_c3_solution_curr_plan_object()
            .Eval<lcmt_timestamped_saved_traj>(*c3_context)
            .saved_traj);
    const MatrixXd& plan_quat =
        object.GetTrajectory("object_orientation_target_0").datapoints;
    const Vector3d plan_rotation =
        RotationVector(plan_quat.col(0), plan_quat.col(plan_quat.cols() - 1)) *
        180 / M_PI;
    const LcmTrajectory saved(message.saved_traj);
    const auto& p = saved.GetTrajectory("end_effector_position_target");
    const auto& u = saved.GetTrajectory("end_effector_force_target");
    DRAKE_THROW_UNLESS(p.datapoints.rows() == 15 && p.time_vector.size() >= 2 &&
                       p.datapoints.allFinite() && u.datapoints.allFinite());

    // The previous plan runs while this one is being solved.
    const double period =
        FLAGS_control_period > 0 ? FLAGS_control_period : solve;
    simulator.AdvanceTo(t + period);
    // The plan starts when it takes effect (sampling_c3 convention: knot 0 at
    // arrival). The controller stamps knot 0 at t + its filtered wall-clock
    // solve time, which would make fixed-period runs depend on CPU load.
    const VectorXd times =
        p.time_vector.array() - p.time_vector[0] + (t + period);
    pd->SetPlan(times, p.datapoints, u.datapoints);
    ++plans;
    solve_total += solve;

    const VectorXd force = contact_forces();
    for (int f = 0; f < kFingers; ++f) touching[f] += force[f] > .05;
    const VectorXd xs = plant.GetPositions(pc);
    const Eigen::Vector4d quat = xs.segment<4>(15);
    const double error =
        QuaternionError(goal.segment<4>(15), quat) * 180 / M_PI;
    min_error = std::min(min_error, error);
    const Vector3d rotvec = RotationVector(quat0, quat) * 180 / M_PI;
    const Vector3d drift = xs.segment<3>(19) - settings.initial_cube.tail<3>();
    if (csv.is_open()) {
      csv << t + period << "," << 1e3 * solve << "," << error << ","
          << rotvec[0] << "," << rotvec[1] << "," << rotvec[2] << ","
          << drift[0] << "," << drift[1] << "," << drift[2];
      const VectorXd vs = plant.GetVelocities(pc);
      csv << "," << vs[15] << "," << vs[16] << "," << vs[17];
      csv << "," << plan_rotation[0] << "," << plan_rotation[1] << ","
          << plan_rotation[2];
      for (int i = 0; i < 6; ++i) csv << "," << force[i];
      for (int f = 0; f < kFingers; ++f)
        csv << "," << (xs.segment<3>(3 * f) - tips0.segment<3>(3 * f)).norm()
            << "," << u.datapoints.col(0).segment<3>(3 * f).norm() << ","
            << (p.datapoints.col(p.datapoints.cols() - 1).segment<3>(3 * f) -
                x.segment<3>(3 * f))
                   .norm();
      csv << "\n";
    }
    if (t + period >= next_print) {
      next_print += .5;
      std::printf("%5.2f [%6.1f %6.1f %6.1f] %6.1f   ", t + period, rotvec[0],
                  rotvec[1], rotvec[2], error);
      for (int i = 0; i < 6; ++i) std::printf("%5.2f ", force[i]);
      std::printf("  ");
      for (int f = 0; f < kFingers; ++f)
        std::printf("%5.1f ",
                    1e3 * (xs.segment<3>(3 * f) - tips0.segment<3>(3 * f)).norm());
      std::printf("  %5.1f\n", 1e3 * solve);
    }
    if (drift.norm() > .05) {
      std::cout << "cube left the hand" << std::endl;
      break;
    }
  }
  const VectorXd xs = plant.GetPositions(pc);
  std::printf(
      "SUMMARY plans=%d rate=%.1fHz mean_solve=%.1fms final_err=%.1fdeg "
      "min_err=%.1fdeg drift=%.1fmm contact_frac T/I/M/R/P=",
      plans, plans / simulator.get_context().get_time(),
      1e3 * solve_total / plans,
      QuaternionError(goal.segment<4>(15), xs.segment<4>(15)) * 180 / M_PI,
      min_error,
      1e3 * (xs.segment<3>(19) - settings.initial_cube.tail<3>()).norm());
  for (int f = 0; f < kFingers; ++f) std::printf("%.2f ", touching[f] / plans);
  std::printf("\n");
  if (visualizer) {
    visualizer->PublishRecording();
    std::cout << "meshcat: " << meshcat->web_url() << " (Ctrl-C to exit)"
              << std::endl;
    while (true) std::this_thread::sleep_for(std::chrono::seconds(1));
  }
  return 0;
}
}  // namespace dairlib::wuji

int main(int argc, char** argv) { return dairlib::wuji::DoMain(argc, argv); }
