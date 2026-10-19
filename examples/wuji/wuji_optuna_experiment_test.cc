#include "examples/wuji/wuji_optuna_experiment.h"

#include <gtest/gtest.h>

#include "examples/wuji/wuji_control.h"

#include "drake/multibody/parsing/parser.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"

namespace dairlib::wuji {
TEST(OptunaExperiment, BothHandsStartCurledNearCenteredRestingCube) {
  const auto scenario =
      Load<OptunaScenario>("examples/wuji/optuna_scenario.yaml");
  for (const std::string side : {"right", "left"}) {
    const auto settings = OptunaSettings(side, scenario);
    HandModel model(settings);
    EXPECT_GT((settings.initial_q - model.lower).minCoeff(), .03);
    EXPECT_GT((model.upper - settings.initial_q).minCoeff(), .03);
    EXPECT_NEAR(settings.initial_cube[6],
                settings.geometry.palm_top + kCubeSize / 2, 1e-12);
    EXPECT_TRUE(model.Safe(settings.initial_q));
    for (int i = 0; i < 5; ++i) {
      // Every tip is opposite a cube face, within that face's two other axes.
      const Vector3d point = settings.geometry.initial_positions[i] -
                             settings.initial_cube.tail<3>();
      const Vector3d d = point.cwiseAbs() - Vector3d::Constant(kCubeSize / 2);
      const double clearance =
          d.cwiseMax(0).norm() + std::min(d.maxCoeff(), 0.0) - kTipRadius;
      EXPECT_GT(clearance, .001);
      EXPECT_LT(clearance, .004);
    }
    const Eigen::Vector4d goal =
        YawGoal(Eigen::Vector4d(1, 0, 0, 0), scenario.goal_yaw);
    EXPECT_NEAR(QuaternionError(goal, Eigen::Vector4d(1, 0, 0, 0)), M_PI / 2,
                1e-12);
    EXPECT_NEAR(QuaternionError(goal, -goal), 0, 1e-7);
    EXPECT_FALSE(
        CubeHasFallen(settings, scenario, settings.initial_cube.tail<3>()));
    EXPECT_TRUE(CubeHasFallen(settings, scenario, Vector3d(0, 0, -.1)));
    EXPECT_TRUE(CubeHasFallen(settings, scenario, Vector3d(1, 0, .05)));
    EXPECT_THROW(QuaternionError(Eigen::Vector4d::Zero(), goal),
                 std::exception);
  }
}
TEST(OptunaExperiment, NativeOscHoldsBothStartingPosesWithoutRepositioning) {
  const auto scenario =
      Load<OptunaScenario>("examples/wuji/optuna_scenario.yaml");
  for (const std::string side : {"right", "left"}) {
    const auto settings = OptunaSettings(side, scenario);
    WujiControl osc(settings, settings.osc.force_tracking);
    osc.SetMode(true);
    drake::systems::DiagramBuilder<double> builder;
    auto [plant, sg] = drake::multibody::AddMultibodyPlantSceneGraph(
        &builder, settings.sim.dt);
    const auto hand = AddHand(&plant, &sg, side);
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
    const double dt = 1 / settings.osc.controller_frequency;
    for (double t = 0; t < scenario.settling_duration - 1e-9; t += dt) {
      const VectorXd q = plant.GetPositions(pc, hand),
                     v = plant.GetVelocities(pc, hand);
      VectorXd object(13);
      object << plant.GetPositions(pc, cube), plant.GetVelocities(pc, cube);
      osc.SetMeasuredForces(FingertipContactForces(plant, pc, hand, side), t);
      const VectorXd tau = osc.Compute(q, v, object, t);
      plant.get_actuation_input_port(hand).FixValue(&pc, tau);
      sim.AdvanceTo(t + dt);
    }
    const VectorXd q = plant.GetPositions(pc, hand);
    const VectorXd object = plant.GetPositions(pc, cube);
    EXPECT_GT((q - osc.model.lower).minCoeff(), .02);
    EXPECT_GT((osc.model.upper - q).minCoeff(), .02);
    EXPECT_LT((q - settings.initial_q).cwiseAbs().maxCoeff(), .01);
    EXPECT_NEAR(object[6], settings.geometry.palm_top + kCubeSize / 2, .001);
    EXPECT_FALSE(CubeHasFallen(settings, scenario, object.tail<3>()));
    EXPECT_EQ(osc.failures(), 0);
    EXPECT_TRUE(osc.mode_c3());
  }
}
}  // namespace dairlib::wuji
