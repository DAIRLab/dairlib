// Palm-down table example: the hand above a table (--grasp=table: the
// scene of calibration/<hand>_table_grasp.json, fit_table_grasp.py), the 5 cm
// cube resting on the table under it; joint-space C3 turns the cube about
// the world z axis by --yaw_degrees.
//
// Stages: C3 (LLMC3Controller on the articulated hand, the cube, and the
// cube's corners against the table) turns the cube toward a lookahead yaw
// target while holding the stage's grasp posture (Q on the joints) and the
// cube at its home on the table. A stage ends after --stage_degrees of turn
// or a stall; then every finger lets go together (the table holds the cube)
// and regrasps at the fitted grasp for the cube's current yaw (mod 90 deg,
// the nearest of calibration/<hand>_table_grasp_yaw{0,15,..,75}.json): every
// tip backs out and up from the cube (Retract), moves across to the new
// grasp's pre-grasp backed off the same way, down to the pre-grasp (tips
// ~1 cm off their faces), then onto the faces. The joint path goes to the
// joint OSC (wuji_osc_controller --grasp=table), like C3's plans.
#include <cmath>
#include <cstdio>

#include <gflags/gflags.h>

#include "dairlib/lcmt_radio_out.hpp"
#include "examples/wuji/wuji_reduced_model.h"
#include "examples/wuji/wuji_utils.h"
#include "lcm/lcm_trajectory.h"
#include "systems/robot_lcm_systems.h"

#include "drake/lcm/drake_lcm.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/systems/framework/diagram_builder.h"

DEFINE_string(hand, "right", "left or right hand (table grasps: right)");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0", "LCM URL");
DEFINE_string(grasp, "table",
              "The scene and starting grasp: table (yaw 0) or table_yaw<deg> "
              "(with wuji_sim --cube_yaw_degrees=<deg>)");
DEFINE_double(yaw_degrees, 180, "Turn the cube by this about world z (+: CCW from above)");
DEFINE_string(c3_options_file, "examples/wuji/parameters/table_c3plus_options.yaml",
              "C3 options");
DEFINE_double(lookahead_angle, .785,
              "C3's running target: the cube yaw this far (rad) ahead of the "
              "measured yaw, toward the goal");
DEFINE_double(stage_degrees, 35,
              "Regrasp once the cube turned this much in the current stage");
DEFINE_double(stall_seconds, 4,
              "Regrasp when the cube turned less than --stall_degrees over "
              "this long (s, sim time)");
DEFINE_double(stall_degrees, 3, "See --stall_seconds");
DEFINE_double(success_degrees, 5.73, "Done when the yaw error is below this");
DEFINE_double(reposition_speed, 2, "Regrasp joint speed (rad/s, the largest joint)");
DEFINE_double(release_distance, .02,
              "Regrasp release: each fingertip first backs this far (m) away from "
              "the cube (horizontally out, and up toward the palm)");
DEFINE_bool(c3_joint_limits, false,
            "Joint position limits as C3 state constraints (off: the OSC clamps)");
DEFINE_bool(c3_joint_velocity_limits, true,
            "Joint velocity limits as C3 state constraints");

namespace dairlib::wuji {
namespace {
constexpr int kGraspStep = 15;  // Fitted grasp yaws: 0, 15, .., 75.

lcmt_c3_state StateMessage(const VectorXd& value, double time) {
  lcmt_c3_state message{};
  message.utime = std::llround(time * 1e6);
  message.num_states = value.size();
  message.state.assign(value.data(), value.data() + value.size());
  for (int i = 0; i < value.size(); ++i)
    message.state_names.push_back("x_" + std::to_string(i));
  return message;
}
lcmt_timestamped_saved_traj JointTrackingMessage(const VectorXd& times,
                                                 const MatrixXd& joints, double t) {
  LcmTrajectory::Trajectory j;
  j.traj_name = "joint_position_target";
  j.datatypes = std::vector<std::string>(20, "double");
  j.datapoints = joints;
  j.time_vector = times;
  LcmTrajectory traj({j}, {j.traj_name}, j.traj_name, j.traj_name, false);
  lcmt_timestamped_saved_traj message;
  message.saved_traj = traj.GenerateLcmObject();
  message.utime = std::llround(t * 1e6);
  return message;
}
double Yaw(const Eigen::Vector4d& wxyz) {
  const Eigen::Vector4d q = wxyz.normalized();
  return std::atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
}
Eigen::Vector4d YawQuaternion(double yaw) {
  return Eigen::Vector4d(std::cos(yaw / 2), 0, 0, std::sin(yaw / 2));
}
struct Grasp {
  VectorXd q, pre;
};
struct GraspFile {
  VectorXd joint_positions, pre_joint_positions;
  template <class A>
  void Serialize(A* a) {
    a->Visit(DRAKE_NVP(joint_positions));
    a->Visit(DRAKE_NVP(pre_joint_positions));
  }
};
// Each fingertip (the URDF's <hand>_<finger>_tip frame) backs `distance`
// away from the cube along the horizontal direction from the cube's center
// to it, tilted up (toward the palm) by 45 deg: damped least squares per
// finger in small steps, inside the joint limits.
VectorXd Retract(const Plant& plant, Context* context, const std::string& hand,
                 const VectorXd& q, const Vector3d& cube_center, double distance,
                 const VectorXd& lower, const VectorXd& upper) {
  VectorXd positions = plant.GetPositions(*context);
  positions.head(20) = q;
  VectorXd result = q;
  constexpr int kSteps = 10;
  for (int step = 0; step < kSteps; ++step) {
    plant.SetPositions(context, positions);
    for (int f = 0; f < kFingers; ++f) {
      const auto& frame = plant.GetFrameByName(hand.substr(0, 1) + "_" + kFingerNames[f] + "_tip");
      const Vector3d tip = frame.CalcPoseInWorld(*context).translation();
      Vector3d out = tip - cube_center;
      out.z() = 0;
      if (out.norm() < 1e-6) out = Vector3d::UnitX();
      const Vector3d direction =
          (std::cos(M_PI / 4) * out.normalized() + std::sin(M_PI / 4) * Vector3d::UnitZ());
      MatrixXd J(3, plant.num_velocities());
      plant.CalcJacobianTranslationalVelocity(*context, drake::multibody::JacobianWrtVariable::kV,
                                              frame, Vector3d::Zero(), plant.world_frame(),
                                              plant.world_frame(), &J);
      const MatrixXd Jf = J.middleCols(4 * f, 4);
      const Eigen::Matrix3d A = Jf * Jf.transpose() + 1e-6 * Eigen::Matrix3d::Identity();
      const Eigen::Vector4d dq = Jf.transpose() * A.ldlt().solve(distance / kSteps * direction);
      result.segment<4>(4 * f) += dq;
    }
    result = result.cwiseMax(lower).cwiseMin(upper);
    positions.head(20) = result;
  }
  return result;
}
// The articulated hand (in the table scene's pose), the cube, and the
// cube's corner spheres against the table: the joint-space C3 model.
struct TableLcsModel {
  explicit TableLcsModel(const Settings& settings) {
    drake::systems::DiagramBuilder<double> builder;
    auto [p, scene_graph] = drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
    plant = &p;
    const auto hand = AddHand(plant, &scene_graph, settings.hand);
    const auto cube = drake::multibody::Parser(plant)
                          .AddModels(settings.controller.object_models.at(0))
                          .at(0);
    const auto table = AddLcsPalmContacts(plant, &scene_graph, cube, settings);
    pairs = HandCubeContactPairs(*plant, hand, cube, settings.hand, table);
    plant->Finalize();
    DRAKE_THROW_UNLESS(plant->num_positions() == 27 && plant->num_velocities() == 26 &&
                       plant->num_actuators() == 20);
    lower = plant->GetPositionLowerLimits().head(20);
    upper = plant->GetPositionUpperLimits().head(20);
    velocity = plant->GetVelocityUpperLimits().head(20);
    autodiff = drake::systems::System<double>::ToAutoDiffXd(*plant);
    ad_context = autodiff->CreateDefaultContext();
    diagram = builder.Build();
    root_context = diagram->CreateDefaultContext();
    context = &plant->GetMyMutableContextFromRoot(root_context.get());
  }
  Plant* plant;
  std::unique_ptr<drake::systems::Diagram<double>> diagram;
  std::unique_ptr<Context> root_context;
  Context* context;
  std::unique_ptr<drake::multibody::MultibodyPlant<drake::AutoDiffXd>> autodiff;
  std::unique_ptr<drake::systems::Context<drake::AutoDiffXd>> ad_context;
  ContactGroups pairs;
  VectorXd lower, upper, velocity;
};
}  // namespace

int DoMain(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  DRAKE_THROW_UNLESS(FLAGS_grasp.rfind("table", 0) == 0);
  auto settings = YawGraspSettings(FLAGS_hand);
  UseGrasp(FLAGS_grasp, &settings);  // The table scene: hand pose, LCS table.
  DRAKE_THROW_UNLESS(settings.table);
  auto& params = settings.controller;
  params.sampling_c3_options = Load<SamplingC3Options>(FLAGS_c3_options_file);
  params.sampling_c3_options.end_effector_workspace_limits.clear();
  {
    const auto& lists = params.sampling_c3_options.resolve_contacts_to_lists;
    DRAKE_THROW_UNLESS(lists.size() == 1 && lists[0].size() == kFingers + 1);
    for (int f = 0; f < kFingers; ++f)
      DRAKE_THROW_UNLESS(lists[0][f] >= 1 && lists[0][f] <= 2);
    DRAKE_THROW_UNLESS(lists[0][kFingers] > 0 && lists[0][kFingers] <= 8);
  }
  std::vector<Grasp> grasps;
  for (int deg = 0; deg < 90; deg += kGraspStep) {
    const std::string path = "examples/wuji/calibration/" + settings.hand +
                             "_table_grasp_yaw" + std::to_string(deg) + ".json";
    const auto file = Load<GraspFile>(path);
    DRAKE_THROW_UNLESS(file.joint_positions.size() == 20 &&
                       file.pre_joint_positions.size() == 20);
    grasps.push_back({file.joint_positions, file.pre_joint_positions});
  }

  TableLcsModel model(settings);
  systems::LLMC3Controller controller(
      *model.plant, model.context, *model.autodiff, model.ad_context.get(), model.pairs,
      params, systems::LLMC3Controller::JointSpaceActor{20, kFingers});
  controller.set_measurement_clock(true);
  controller.set_workspace_checks_enabled(false);
  // Table group: distinct cube corners; each finger group its closest pairs
  // on distinct links, the first two links from the palm counted as one.
  controller.set_one_contact_per_object_geometry_groups({kFingers});
  controller.set_one_contact_per_body_pair_groups({0, 1, 2, 3, 4});
  MergeBaseFingerLinksForContactResolution(*model.plant, settings.hand, &controller);
  controller.set_joint_limit_constraints_enabled(FLAGS_c3_joint_limits);
  controller.set_velocity_constraints_enabled(FLAGS_c3_joint_velocity_limits);
  auto context = controller.CreateDefaultContext();
  lcmt_radio_out radio{};
  radio.channel[12] = 1;  // Continuous C3.
  controller.get_input_port_radio().FixValue(context.get(), radio);
  controller.get_input_port_sample().FixValue(context.get(), VectorXd::Zero(20));
  controller.get_input_port_reposition_ready().FixValue(context.get(), VectorXd::Ones(1));

  Plant hand_plant(0);
  AddHand(&hand_plant, nullptr, settings.hand);
  hand_plant.Finalize();
  systems::RobotOutputReceiver receiver(hand_plant);
  auto receiver_context = receiver.CreateDefaultContext();
  drake::lcm::DrakeLcm bus(FLAGS_lcm_url);
  const auto& channels = settings.channels;
  drake::lcm::Subscriber<lcmt_robot_output> hand(&bus, channels.wuji_state_channel);
  drake::lcm::Subscriber<lcmt_object_state> cube(&bus, channels.object_state_channels.at(0));

  const Vector3d home = settings.initial_cube.tail<3>();
  // C3 state target: the stage's grasp posture, the cube at `yaw` and home.
  const auto target = [&](const VectorXd& q_stage, double yaw) {
    VectorXd g = VectorXd::Zero(53);
    g.head(20) = q_stage;
    g.segment<4>(20) = YawQuaternion(yaw);
    g.segment<3>(24) = home;
    return g;
  };
  // Joint path through `postures` from q_now (linear legs at
  // --reposition_speed), held at the last; returns when it is reached.
  const auto publish_path = [&](double t, const VectorXd& q_now,
                                const std::vector<VectorXd>& postures) {
    std::vector<VectorXd> knots{q_now};
    std::vector<double> stamps{t};
    for (const VectorXd& end : postures) {
      const VectorXd from = knots.back();
      const double duration =
          std::max(.3, (end - from).cwiseAbs().maxCoeff() / FLAGS_reposition_speed);
      for (int k = 1; k <= 8; ++k) {
        knots.push_back(from + k / 8. * (end - from));
        stamps.push_back(stamps.back() + duration / 8);
      }
    }
    const double reached = stamps.back();
    knots.push_back(knots.back());
    stamps.push_back(reached + 1e3);
    MatrixXd joints(20, knots.size());
    VectorXd times(knots.size());
    for (size_t k = 0; k < knots.size(); ++k) {
      joints.col(k) = knots[k];
      times[k] = stamps[k];
    }
    drake::lcm::Publish(&bus, channels.tracking_trajectory_actor_channel,
                        JointTrackingMessage(times, joints, t));
    return reached;
  };

  double last = -1, start_yaw = 0, unwrapped = 0, previous_yaw = 0;
  double stage_start_yaw = 0, regrasp_until = -1;
  std::deque<std::pair<double, double>> history;  // (time, unwrapped yaw)
  VectorXd q_stage = settings.initial_q;
  int regrasps = 0;
  bool started = false, done = false;
  std::printf("Table scene: turning the cube by %.0f deg; C3 options %s\n", FLAGS_yaw_degrees,
              FLAGS_c3_options_file.c_str());
  while (true) {
    // Act on the newest state (bounded drain: the sim publishes at 1 kHz).
    if (bus.HandleSubscriptions(20) > 0)
      for (int k = 0; k < 2000 && bus.HandleSubscriptions(1) > 0; ++k) {}
    if (!hand.count() || !cube.count()) continue;
    const double time = hand.message().utime * 1e-6;
    if (time <= last || cube.message().position.size() != 7 ||
        std::abs(time - cube.message().utime * 1e-6) > .05)
      continue;
    receiver.get_input_port().FixValue(receiver_context.get(), hand.message());
    const auto& state =
        receiver.get_output_port().Eval<systems::OutputVector<double>>(*receiver_context);
    VectorXd object(13);
    object << Eigen::Map<const VectorXd>(cube.message().position.data(), 7),
        Eigen::Map<const VectorXd>(cube.message().velocity.data(), 6);
    object.head<4>().normalize();
    const VectorXd q = state.GetPositions();
    const VectorXd x = JointState(q, state.GetVelocities(), object);
    const double yaw = Yaw(x.segment<4>(20));
    if (!started) {
      started = true;
      start_yaw = unwrapped = previous_yaw = stage_start_yaw = yaw;
    }
    unwrapped += std::remainder(yaw - previous_yaw, 2 * M_PI);
    previous_yaw = yaw;
    const double goal_yaw = start_yaw + FLAGS_yaw_degrees * M_PI / 180;
    const double error = std::abs(goal_yaw - unwrapped);
    last = time;
    if (done) continue;
    if (error < FLAGS_success_degrees * M_PI / 180) {
      std::printf("SUCCESS at t=%.2f, error %.2f deg, %d regrasps\n", time,
                  error * 180 / M_PI, regrasps);
      publish_path(time, q, {});  // Hold the current posture.
      done = true;
      continue;
    }
    if (time < regrasp_until) continue;  // The regrasp path is running.
    history.emplace_back(time, unwrapped);
    while (history.size() > 1 && history.front().first < time - FLAGS_stall_seconds)
      history.pop_front();
    const bool stalled = time - history.front().first > .9 * FLAGS_stall_seconds &&
                         unwrapped - history.front().second <
                             FLAGS_stall_degrees * M_PI / 180;
    if (unwrapped - stage_start_yaw > FLAGS_stage_degrees * M_PI / 180 || stalled) {
      // Regrasp at the fitted grasp nearest the cube's yaw (mod 90 deg).
      const double relative = std::fmod(std::fmod(yaw * 180 / M_PI, 90) + 90, 90);
      const int k = static_cast<int>(std::lround(relative / kGraspStep)) % grasps.size();
      const Grasp& g = grasps[k];
      const double reached =
          publish_path(time, q,
                       {Retract(*model.plant, model.context, settings.hand, q,
                                x.segment<3>(24), FLAGS_release_distance, model.lower,
                                model.upper),
                        Retract(*model.plant, model.context, settings.hand, g.pre,
                                x.segment<3>(24), FLAGS_release_distance, model.lower,
                                model.upper),
                        g.pre, g.q});
      ++regrasps;
      std::printf("REGRASP %d at t=%.2f (%s; turned %.1f deg this stage, error %.1f deg): "
                  "grasp yaw %d for cube yaw %.1f (mod 90), path ends at t=%.2f\n",
                  regrasps, time, stalled ? "stall" : "stage done",
                  (unwrapped - stage_start_yaw) * 180 / M_PI, error * 180 / M_PI,
                  k * kGraspStep, relative, reached);
      regrasp_until = reached + .3;
      q_stage = g.q;
      history.clear();
      stage_start_yaw = unwrapped;  // Updated again when C3 resumes.
      continue;
    }
    if (history.size() == 1) stage_start_yaw = unwrapped;  // Fresh stage.
    // C3 bounds the initial state: joints inside their limits, velocities
    // inside .99 of their limits.
    VectorXd c3_state = x;
    c3_state.head<20>() = c3_state.head<20>()
                              .cwiseMax(model.lower + VectorXd::Constant(20, 1e-4))
                              .cwiseMin(model.upper - VectorXd::Constant(20, 1e-4));
    const auto& limits = params.sampling_c3_options.ee_velocity_limits;
    const VectorXd v_max = model.velocity.cwiseMin(limits[1]);
    const VectorXd v_min = (-model.velocity).cwiseMax(limits[0]);
    c3_state.segment<20>(27) = c3_state.segment<20>(27).cwiseMax(.99 * v_min).cwiseMin(.99 * v_max);
    const double remaining = goal_yaw - unwrapped;
    const double ahead =
        unwrapped + std::copysign(std::min(std::abs(remaining), FLAGS_lookahead_angle), remaining);
    // The quaternion targets use the measured (wrapped) yaw's branch.
    const VectorXd running = target(q_stage, yaw + (ahead - unwrapped));
    const VectorXd final_target = target(q_stage, yaw + remaining);
    context->SetTime(time);
    systems::TimestampedVector<double> measured(c3_state);
    measured.set_timestamp(time);
    controller.get_input_port_lcs_state().FixValue(context.get(), measured);
    controller.get_input_port_target().FixValue(context.get(), running);
    controller.get_input_port_final_target().FixValue(context.get(), final_target);
    auto discrete = controller.AllocateDiscreteVariables();
    controller.CalcForcedDiscreteVariableUpdate(*context, discrete.get());
    context->get_mutable_discrete_state().SetFrom(*discrete);
    drake::lcm::Publish(&bus, channels.tracking_trajectory_actor_channel,
                        controller.get_output_port_traj_execute_actor()
                            .Eval<lcmt_timestamped_saved_traj>(*context));
    drake::lcm::Publish(&bus, channels.c3_actor_curr_plan_channel,
                        controller.get_output_port_c3_solution_curr_plan_actor()
                            .Eval<lcmt_timestamped_saved_traj>(*context));
    drake::lcm::Publish(&bus, channels.c3_object_curr_plan_channel,
                        controller.get_output_port_c3_solution_curr_plan_object()
                            .Eval<lcmt_timestamped_saved_traj>(*context));
    drake::lcm::Publish(&bus, channels.c3_actual_state_channel, StateMessage(x, time));
    drake::lcm::Publish(&bus, channels.c3_target_state_channel, StateMessage(running, time));
    drake::lcm::Publish(&bus, channels.c3_final_target_state_channel,
                        StateMessage(final_target, time));
  }
  return 0;
}
}  // namespace dairlib::wuji

int main(int argc, char** argv) { return dairlib::wuji::DoMain(argc, argv); }
