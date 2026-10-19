#include "examples/wuji/wuji_control.h"

#include <gtest/gtest.h>

#include "examples/wuji/wuji_planner.h"
#include "lcm/lcm_trajectory.h"

#include "drake/multibody/parsing/parser.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"
namespace dairlib::wuji {
namespace {
// The controller's static palm must have the same contact surface and world
// pose as the full URDF, including offsets and the left-hand mount transform.
TEST(PalmGeometry, MatchesUrdfContactSurfaceBothHands) {
  for (const std::string side : {"right", "left"}) {
    const Settings settings(side);
    HandModel source(settings, false);
    drake::systems::DiagramBuilder<double> builder;
    auto [plant, sg] =
        drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
    const auto palms = AddFixedUrdfPalm(&plant, settings);
    const auto& probe = plant.AddRigidBody(
        "probe", plant.AddModelInstance("probe"),
        drake::multibody::SpatialInertia<double>(
                     1, Vector3d::Zero(),
                     drake::multibody::UnitInertia<double>::SolidSphere(kTipRadius)));
    const auto probe_geometry = plant.RegisterCollisionGeometry(
        probe, drake::math::RigidTransformd(),
        drake::geometry::Sphere(kTipRadius), "probe",
        drake::multibody::CoulombFriction<double>(.8, .7));
    plant.Finalize();
    EXPECT_EQ(plant.num_positions(), 7);  // Only the free probe has DOFs.
    EXPECT_FALSE(plant.HasBodyNamed("palm_slab"));
    EXPECT_FALSE(source.plant->HasBodyNamed("palm_slab"));
    const auto source_palms = source.plant->GetCollisionGeometriesForBody(
        source.plant->GetBodyByName(side.substr(0, 1) + "_wrist"));
    ASSERT_EQ(palms.size(), source_palms.size());
    auto diagram = builder.Build();
    auto context = diagram->CreateDefaultContext();
    auto& pc = plant.GetMyMutableContextFromRoot(context.get());
    for (const auto& q : {settings.initial_q, settings.geometry.flat_q}) {
      const auto xyz = source.Positions(q);
      const auto& source_query = source.scene_graph->get_query_output_port()
                                    .Eval<drake::geometry::QueryObject<double>>(
                                        source.scene_graph->GetMyContextFromRoot(
                                            *source.context));
      for (int i = 0; i < 5; ++i) {
        drake::geometry::GeometryId tip;
        for (auto id : source.plant->GetCollisionGeometriesForBody(
                 source.tips[i]->body()))
          if (source_query.inspector().GetName(id).find("_tip_patch") !=
              std::string::npos)
            tip = id;
        plant.SetFreeBodyPose(&pc, probe, drake::math::RigidTransformd(
                                             xyz.row(i).transpose()));
        const auto& query = sg.get_query_output_port()
                                .Eval<drake::geometry::QueryObject<double>>(
                                    sg.GetMyContextFromRoot(*context));
        for (int j = 0; j < static_cast<int>(palms.size()); ++j) {
          const double expected = source_query.ComputeSignedDistancePairClosestPoints(
              tip, source_palms[j]).distance;
          const double actual = query.ComputeSignedDistancePairClosestPoints(
              probe_geometry, palms[j]).distance;
          EXPECT_NEAR(actual, expected, 1e-9) << side << " finger=" << i;
        }
      }
    }
  }
}
class ClosedLoop
    : public ::testing::TestWithParam<std::tuple<std::string, bool>> {};
TEST_P(ClosedLoop, RepositionActualC3PlansAndNativeTrackingDebug) {
  const Settings settings(std::get<0>(GetParam()));
  WujiControl osc(settings, std::get<1>(GetParam()));
  WujiPlanner planner(settings);
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, sg] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, settings.sim.dt);
  const auto hand = AddHand(&plant, &sg, settings.hand);
  const auto cube = drake::multibody::Parser(&plant)
                        .AddModels(settings.sim.object_models.at(0))
                        .at(0);
  plant.Finalize();
  auto diagram = builder.Build();
  drake::systems::Simulator<double> sim(*diagram);
  auto& pc = plant.GetMyMutableContextFromRoot(&sim.get_mutable_context());
  plant.SetPositions(&pc, hand, settings.initial_q);
  plant.SetPositions(&pc, cube, settings.initial_cube);
  plant.get_actuation_input_port(hand).FixValue(&pc, VectorXd::Zero(20));
  sim.Initialize();
  const VectorXd sample_q = settings.initial_q;
  MatrixXd targets = osc.model.Positions(sample_q);
  constexpr int kContactFinger = 2;  // Middle finger, clear of adjacent links.
  // Put the middle fingertip near the rear cube face. A free-space hold does not
  // exercise the contact loads present in the reported mode-switch failure.
  targets.row(kContactFinger) << settings.initial_cube[4],
      // Leave a 1 mm approach gap for the initial settling motion. The
      // fixture applies a measured 5 um preload on C3 entry below.
      settings.initial_cube[5] + kCubeSize / 2 + kTipRadius + .001,
      settings.geometry.palm_top + kCubeSize / 2 + .020;
  VectorXd sample(15);
  for (int i = 0; i < 5; ++i)
    sample.segment(3 * i, 3) = targets.row(i).transpose();
  {
    VectorXd seed = settings.geometry.flat_q;
    const MatrixXd start = osc.model.Positions(seed);
    for (int k = 0; k <= 30; ++k) {
      VectorXd next;
      const MatrixXd target = start + (k / 30.0) * (targets - start);
      const bool solved = osc.model.SolveIk(target, seed, &next,
                                            settings.osc.non_tip_clearance);
      if (!solved) {
        const VectorXd failed_q = osc.model.plant->GetPositions(
            *osc.model.pc, osc.model.hand_index);
        std::cout << "Failed q " << failed_q.transpose()
                  << " error " << (osc.model.Positions(failed_q)-target).rowwise().norm().transpose()
                  << std::endl;
        const auto& query = osc.model.scene_graph->get_query_output_port()
                                .Eval<drake::geometry::QueryObject<double>>(
                                    osc.model.scene_graph->GetMyContextFromRoot(
                                        *osc.model.context));
        for (const auto& pair : query.ComputePointPairPenetration())
          std::cout << osc.model.plant->GetBodyFromFrameId(query.inspector().GetFrameId(pair.id_A))->name()
                    << " / " << osc.model.plant->GetBodyFromFrameId(query.inspector().GetFrameId(pair.id_B))->name()
                    << " depth " << pair.depth << std::endl;
      }
      ASSERT_TRUE(solved) << "Initial approach knot " << k;
      seed = next;
    }
  }
  ASSERT_TRUE(osc.SetSample(sample));
  bool entered = false;
  double entered_at = -1, max_speed = 0, max_error = 0, max_contact_force = 0;
  int plans = 0;
  VectorXd final = VectorXd::Zero(43);
  final.segment(15, 4) << 0, 0, 0, 1;
  final.segment(19, 3) =
      settings.controller.goal_params.fixed_target_positions.at(0);
  if (settings.hand == "left") final[19] *= -1;
  VectorXd sensed_force = VectorXd::Zero(15);
  VectorXd subgoal = final;
  const double stage_half_angle = settings.hand == "right" ? .15 : -.15;
  subgoal.segment(15, 4) << std::cos(stage_half_angle), 0, 0,
      std::sin(stage_half_angle);
  for (int k = 0; k < 6000; ++k) {
    const double t = k * .005;
    const VectorXd q = plant.GetPositions(pc, hand),
                   v = plant.GetVelocities(pc, hand);
    VectorXd c(13);
    c << plant.GetPositions(pc, cube), plant.GetVelocities(pc, cube);
    ASSERT_GT(c[6], settings.geometry.palm_top + kCubeSize / 2 - .002)
        << "Cube lost palm support at t=" << t;
    if (osc.ready() && !entered) {
      // Bring the cube into a 5 um preload against the measured middle fingertip.
      // This guarantees an actual contact load rather than relying on a
      // nominally tangent sample and finite tracking tolerances.
      const auto X =
          plant.EvalBodyPoseInWorld(pc, plant.GetBodyByName("cube", cube));
      const Vector3d normal = X.rotation().matrix().col(1);
      const Vector3d tip = osc.model.Positions(q).row(kContactFinger).transpose();
      const double gap =
          normal.dot(tip - X.translation()) - kCubeSize / 2 - kTipRadius;
      c.segment(4, 3) += normal * (gap + 5e-6);
      plant.SetPositions(&pc, cube, c.head(7));
      entered = true;
      entered_at = t;
      osc.SetMode(true);
      std::cout << "Entered C3 at " << t << std::endl;
    }
    if (entered && k % 10 == 0) {
      const VectorXd reduced = osc.model.ReducedState(q, v, c);
      // Exact live planner implementation; forced mode only avoids requiring
      // an online LLM to propose another sample during this regression.
      planner.Update(reduced, sample, subgoal, final, true, t, true);
      const auto& trajectory =
          planner.controller()
              .get_output_port_traj_execute_actor()
              .Eval<lcmt_timestamped_saved_traj>(planner.context());
      ASSERT_TRUE(osc.SetTrajectory(trajectory));
      ++plans;
    }
    const auto contact_force = sensed_force;
    for (int i = 0; i < 5; ++i)
      max_contact_force =
          std::max(max_contact_force, contact_force.segment(3 * i, 3).norm());
    osc.SetMeasuredForces(contact_force, t);
    const VectorXd tau = osc.Compute(q, v, c, t);
    ASSERT_TRUE(tau.allFinite());
    ASSERT_LE((tau.cwiseAbs() - osc.model.effort_limits).maxCoeff(), 1e-6);
    ASSERT_GE((q - osc.model.lower).minCoeff(), -.005);
    ASSERT_LE((q - osc.model.upper).maxCoeff(), .005);
    max_speed = std::max(max_speed, v.cwiseAbs().maxCoeff());
    if (v.cwiseAbs().maxCoeff() > settings.osc.joint_velocity + .1) {
      std::cout << "Spike at " << t << " entered=" << entered
                << " failures=" << osc.failures() << " force:";
      for (double force : osc.debug().qp_output.lambda_e_sol)
        std::cout << " " << force;
      std::cout << " torque=" << tau.transpose()
                << " velocity=" << v.transpose() << std::endl;
    }
    ASSERT_LT(v.cwiseAbs().maxCoeff(), settings.osc.joint_velocity + .1)
        << "t=" << t;
    const auto debug = osc.debug();
    ASSERT_EQ(debug.num_tracking_data, 6);
    ASSERT_EQ(debug.qp_output.u_dim, 20);
    for (int i = 0; i < 5; ++i) {
      ASSERT_EQ(debug.tracking_data[i].name, kFingerNames[i] + "_position");
      ASSERT_EQ(debug.tracking_data[i].y_dim, 3);
      ASSERT_TRUE(debug.tracking_data[i].is_active);
      ASSERT_EQ(debug.tracking_data[i].y_des.size(), 3);
      if (entered) {
        const auto& error = debug.tracking_data[i].error_y;
        max_error = std::max(max_error,
                             Eigen::Map<const Vector3d>(error.data()).norm());
      }
      for (double a : debug.tracking_data[i].yddot_command)
        ASSERT_LE(std::abs(a), settings.osc.end_effector_acceleration + 1e-6);
    }
    ASSERT_EQ(debug.tracking_data[5].name, "joint_posture");
    // Verify the actual LCM payload is decodable with all task data.
    std::vector<uint8_t> buffer(debug.getEncodedSize());
    debug.encode(buffer.data(), 0, buffer.size());
    lcmt_osc_output decoded;
    ASSERT_EQ(decoded.decode(buffer.data(), 0, buffer.size()),
              static_cast<int>(buffer.size()));
    ASSERT_EQ(decoded.tracking_data_names.size(), 6);
    plant.get_actuation_input_port(hand).FixValue(&pc, tau);
    sensed_force.setZero();
    for (int j = 1; j <= 5; ++j) {
      sim.AdvanceTo(t + j * settings.sim.dt);
      sensed_force +=
          FingertipContactForces(plant, pc, hand, settings.hand) / 5;
    }
    if (entered && t - entered_at > 2.0) break;
  }
  if (!entered) {
    const VectorXd measured_q = plant.GetPositions(pc, hand);
    std::cout << "Reference joint error: "
              << (osc.reference_q()-measured_q).transpose() << std::endl;
    osc.model.SetState(measured_q);
    const auto& query = osc.model.scene_graph->get_query_output_port()
                            .Eval<drake::geometry::QueryObject<double>>(
                                osc.model.scene_graph->GetMyContextFromRoot(
                                    *osc.model.context));
    for (const auto& pair : query.ComputePointPairPenetration())
      std::cout << query.inspector().GetName(pair.id_A) << " / "
                << query.inspector().GetName(pair.id_B) << " penetration="
                << pair.depth << std::endl;
  }
  ASSERT_TRUE(entered) << "Cube pose=" << plant.GetPositions(pc, cube).transpose()
                       << " Rejected=" << osc.rejected_plans()
                       << " flat reference error="
                       << (osc.reference_q()-settings.geometry.flat_q).cwiseAbs().maxCoeff()
                       << " measured sample error="
                       << (osc.model.Positions(plant.GetPositions(pc, hand))-targets).rowwise().norm().maxCoeff();
  ASSERT_GT(plans, 20);
  EXPECT_EQ(osc.failures(), 0);
  EXPECT_LT(max_error, .004);
  EXPECT_LT(osc.rejected_plans(), plans);
  EXPECT_GT(max_contact_force, 1e-5);
  std::cout << settings.hand << " force=" << std::get<1>(GetParam())
            << " actual C3 plans=" << plans << " max joint speed=" << max_speed
            << " max tip tracking error=" << max_error
            << " max contact force=" << max_contact_force
            << " rejected references=" << osc.rejected_plans() << std::endl;
  // Stale or penetrating plans must not move the reference or torque
  // discontinuously. Holding remains stable after planner feedback disappears.
  osc.SetMode(false);
  osc.SetMode(true);
  const double t = sim.get_context().get_time() + 2;
  VectorXd c(13);
  c << plant.GetPositions(pc, cube), plant.GetVelocities(pc, cube);
  const VectorXd q = plant.GetPositions(pc, hand),
                 v = plant.GetVelocities(pc, hand);
  osc.Compute(q, v, c, t);
  EXPECT_LT((osc.reference_q() - q).norm(), 1e-9);
  LcmTrajectory invalid;
  LcmTrajectory::Trajectory block;
  block.traj_name = "end_effector_position_target";
  block.time_vector = Eigen::Vector2d(t + .1, t + .2);
  block.datapoints.resize(15, 2);
  block.datatypes.resize(15, "double");
  for (int i = 0; i < 5; ++i)
    block.datapoints.middleRows(3 * i, 3) = c.segment(4, 3).replicate(1, 2);
  invalid.AddTrajectory(block.traj_name, block);
  lcmt_timestamped_saved_traj message{};
  message.saved_traj = invalid.GenerateLcmObject();
  ASSERT_TRUE(osc.SetTrajectory(message));
  const int rejected = osc.rejected_plans();
  osc.Compute(q, v, c, t + .1);
  EXPECT_GT(osc.rejected_plans(), rejected);
  EXPECT_LT((osc.reference_q() - q).norm(), 1e-9);
}
INSTANTIATE_TEST_SUITE_P(BothHands, ClosedLoop,
                         ::testing::Combine(::testing::Values("right", "left"),
                                            ::testing::Bool()));
}  // namespace
}  // namespace dairlib::wuji
