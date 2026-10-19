#include "examples/wuji/wuji_planner.h"

#include "dairlib/lcmt_radio_out.hpp"

#include "drake/multibody/parsing/parser.h"
#include "drake/multibody/tree/prismatic_joint.h"
#include "drake/systems/framework/diagram_builder.h"
namespace dairlib::wuji {
using drake::math::RigidTransformd;
using drake::multibody::SpatialInertia;
using drake::multibody::UnitInertia;
constexpr int kActors = 5;
WujiPlanner::WujiPlanner(const Settings& settings)
    : params_(settings.controller) {
  auto& params = params_;
  const auto& config = settings.geometry;
  auto& options = params.sampling_c3_options;
  // C3 coordinates and inputs are fingertip XYZ, never the URDF hand joints.
  // These per-finger boxes approximate joint-limited FK workspaces. The shared
  // controller inserts them as STATE constraints at every MPC horizon step;
  // both this LLM planner and the continuous Optuna MPC use this same path.
  DRAKE_THROW_UNLESS(config.workspace_lower.size() == kActors &&
                     config.workspace_upper.size() == kActors);
  options.end_effector_workspace_limits.assign(kActors, {});
  for (int ee = 0; ee < kActors; ++ee) {
    DRAKE_THROW_UNLESS((config.workspace_lower[ee].array() <
                       config.workspace_upper[ee].array()).all());
    for (int axis = 0; axis < 3; ++axis) {
      Eigen::VectorXd row = Eigen::VectorXd::Zero(5);
      row[axis] = 1;
      row[3] = config.workspace_lower[ee][axis];
      row[4] = config.workspace_upper[ee][axis];
      options.end_effector_workspace_limits[ee].push_back(row);
    }
  }

  drake::systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
  const drake::multibody::CoulombFriction<double> friction(0.8, 0.7);
  std::vector<drake::geometry::GeometryId> tips;
  for (int ee = 0; ee < kActors; ++ee) {
    auto instance = plant.AddModelInstance("fingertip_" + std::to_string(ee));
    const drake::multibody::RigidBody<double>* parent = &plant.world_body();
    for (int axis = 0; axis < 3; ++axis) {
      const auto inertia =
          axis == 2
              ? SpatialInertia<double>(0.03, Vector3d::Zero(),
                                       UnitInertia<double>::SolidSphere(0.008))
              : SpatialInertia<double>::Zero();
      const std::string name =
          "tip_" + std::to_string(ee) + "_" + std::to_string(axis);
      const auto& body = plant.AddRigidBody(name, instance, inertia);
      const auto& joint = plant.AddJoint<drake::multibody::PrismaticJoint>(
          name, *parent, std::nullopt, body, std::nullopt,
          Vector3d::Unit(axis));
      plant.AddJointActuator(name, joint);
      parent = &body;
      if (axis == 2) {
        tips.push_back(plant.RegisterCollisionGeometry(
            body, RigidTransformd(), drake::geometry::Sphere(0.008), name,
            friction));
      }
    }
  }
  const auto cube_instance = drake::multibody::Parser(&plant)
                                 .AddModels(params.object_models.at(0))
                                 .at(0);
  const auto& cube = plant.GetBodyByName("cube", cube_instance);
  const auto cube_box = plant.GetCollisionGeometriesForBody(cube).at(0);
  const auto palm_geometries = AddFixedUrdfPalm(&plant, settings);
  pairs_.resize(2);
  auto& pairs = pairs_;
  for (const auto& tip : tips)
    pairs[0].emplace_back(tip, cube_box);
  for (int x : {-1, 1})
    for (int y : {-1, 1})
      for (int z : {-1, 1}) {
        const auto corner = plant.RegisterCollisionGeometry(
            cube,
            RigidTransformd(
                Vector3d(x * 0.006, y * 0.006, z * (kCubeSize / 2 - 0.0005))),
            drake::geometry::Sphere(0.0005),
            "support_patch_" + std::to_string(pairs[1].size()), friction);
        for (auto palm_geometry : palm_geometries)
          pairs[1].emplace_back(corner, palm_geometry);
      }
  plant.Finalize();
  DRAKE_THROW_UNLESS(plant.num_positions() == 22 &&
                     plant.num_velocities() == 21 &&
                     plant.num_actuators() == 15);
  // Verify the actor-major state convention against actual mobilizer indices.
  for (int ee = 0; ee < kActors; ++ee)
    for (int axis = 0; axis < 3; ++axis) {
      const auto& joint = plant.GetJointByName("tip_" + std::to_string(ee) +
                                               "_" + std::to_string(axis));
      DRAKE_THROW_UNLESS(joint.position_start() == 3 * ee + axis);
      DRAKE_THROW_UNLESS(joint.velocity_start() == 3 * ee + axis);
    }
  plant_ad_ = drake::systems::System<double>::ToAutoDiffXd(plant);
  diagram_ = builder.Build();
  model_context_ = diagram_->CreateDefaultContext();
  auto& pc = plant.GetMyMutableContextFromRoot(model_context_.get());
  autodiff_context_ = plant_ad_->CreateDefaultContext();
  controller_ = std::make_unique<dairlib::systems::LLMC3Controller>(
      plant, &pc, *plant_ad_, autodiff_context_.get(), pairs, params, kActors);
  context_ = controller_->CreateDefaultContext();
}
void WujiPlanner::Update(const VectorXd& measured, const VectorXd& sample,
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
  controller.get_input_port_target().FixValue(context, subgoal);
  controller.get_input_port_final_target().FixValue(context, final);
  controller.get_input_port_sample().FixValue(context, sample);
  controller.get_input_port_reposition_ready().FixValue(
      context, VectorXd::Constant(1, ready));
  auto discrete = controller.AllocateDiscreteVariables();
  controller.CalcForcedDiscreteVariableUpdate(*context, discrete.get());
  context->get_mutable_discrete_state().SetFrom(*discrete);
}
}  // namespace dairlib::wuji
