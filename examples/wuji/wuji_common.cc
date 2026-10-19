#include "examples/wuji/wuji_common.h"

#include <fstream>
#include <Eigen/SVD>
#include <regex>

#include "drake/geometry/collision_filter_declaration.h"
#include "drake/math/roll_pitch_yaw.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/multibody/plant/contact_results.h"
#include "drake/systems/framework/diagram_builder.h"

namespace dairlib::wuji {
using drake::math::RigidTransformd;
using drake::multibody::JacobianWrtVariable;
Settings::Settings(const std::string& side) : hand(side) {
  DRAKE_THROW_UNLESS(hand == "left" || hand == "right");
  const std::string root = "examples/wuji/parameters/";
  controller = Load<SamplingC3ControllerParams>(
      root + "sampling_c3_controller_params.yaml");
  geometry = Load<Kinematics>(root + hand + "_kinematics.json");
  channels = Load<Channels>(controller.lcm_channels_simulation_file);
  sim = Load<SimParams>(controller.sim_params_file);
  osc = Load<OscParams>(controller.osc_params_file);
  initial_q = hand == "right" ? sim.q_init_wuji : sim.q_init_wuji_left;
  initial_cube = sim.q_init_objects.at(0);
  if (hand == "left") initial_cube[4] *= -1;
  DRAKE_THROW_UNLESS(initial_q.size() == 20 && initial_cube.size() == 7);
  DRAKE_THROW_UNLESS(osc.controller_frequency > 0 && sim.dt > 0 &&
                     sim.command_timeout > 0);
  DRAKE_THROW_UNLESS(osc.JointSpaceKp.size() == 20 &&
                     osc.JointSpaceKd.size() == 20);
  DRAKE_THROW_UNLESS(osc.W_posture.size() == 20 &&
                     osc.W_reposition.size() == 20);
  DRAKE_THROW_UNLESS(osc.max_plan_age > 0 && osc.transition_duration > 0);
  DRAKE_THROW_UNLESS(osc.collision_slack_weight > 0);
  DRAKE_THROW_UNLESS(!osc.cancel_gravity_compensation &&
                     !osc.track_end_effector_orientation);
  DRAKE_THROW_UNLESS(sim.wuji_publish_rate >= osc.controller_frequency &&
                     sim.object_publish_rate <= sim.wuji_publish_rate);
  DRAKE_THROW_UNLESS(sim.actuator_delay >= 0 &&
                     sim.command_timeout > sim.actuator_delay);
  DRAKE_THROW_UNLESS(osc.force_admittance > 0 && osc.max_force_offset > 0 &&
                     osc.max_force_offset < .0002);
  DRAKE_THROW_UNLESS(osc.contact_approach_speed > 0 &&
                     osc.contact_approach_speed <= osc.reposition_tip_speed);
  DRAKE_THROW_UNLESS(!osc.teleop_neutral_position &&
                     osc.neutral_position.size() == 0);
  DRAKE_THROW_UNLESS(osc.w_elbow == 0 && osc.elbow_kp == 0 &&
                     osc.elbow_kd == 0 && osc.x_scale == 0 &&
                     osc.y_scale == 0 && osc.z_scale == 0);
  DRAKE_THROW_UNLESS(osc.w_soft_constraint == 0 && osc.w_lambda == 0 &&
                     osc.impact_threshold == 0 && osc.impact_tau == 0);
  DRAKE_THROW_UNLESS(osc.W_lambda_c_reg.empty() && osc.W_lambda_h_reg.empty());
  DRAKE_THROW_UNLESS(
      osc.W_posture.allFinite() && (osc.W_posture.array() >= 0).all() &&
      osc.W_reposition.allFinite() && (osc.W_reposition.array() >= 0).all());
}
Index AddHand(Plant* plant, SceneGraph* sg, const std::string& hand,
              const std::string& model_path) {
  const std::string path =
      model_path.empty() ? "examples/wuji/urdf/wuji/urdf/" + hand + ".urdf"
                         : model_path;
  const auto index = drake::multibody::Parser(plant, sg).AddModels(path).at(0);
  const std::string prefix = hand.substr(0, 1) + "_";
  const auto geometry = Load<Kinematics>(
      "examples/wuji/parameters/" + hand + "_kinematics.json");
  const drake::math::RollPitchYawd rotation(geometry.mount_rpy);
  plant->WeldFrames(plant->world_frame(),
                    plant->GetFrameByName(prefix + "mount"),
                    RigidTransformd(rotation, Vector3d::Zero()));
  // Drake has no joint effort field without a transmission. Preserve the
  // upstream URDF effort limits when explicitly adding its twenty actuators.
  std::ifstream stream(path);
  const std::string xml((std::istreambuf_iterator<char>(stream)), {});
  const std::regex joint_re(
      R"re(<joint\b[^>]*name="([^"]+)"[^>]*>([\s\S]*?)</joint>)re");
  const std::regex effort_re(R"re(effort="([^"]+)")re");
  std::map<std::string, double> effort;
  for (auto it = std::sregex_iterator(xml.begin(), xml.end(), joint_re);
       it != std::sregex_iterator(); ++it) {
    std::smatch match;
    const std::string body = (*it)[2];
    if (std::regex_search(body, match, effort_re))
      effort[(*it)[1]] = std::stod(match[1]);
  }
  for (auto j : plant->GetJointIndices(index)) {
    const auto& joint = plant->get_joint(j);
    if (joint.num_positions())
      plant->AddJointActuator(joint.name(), joint, effort.at(joint.name()));
  }
  if (sg) {
    for (const auto& finger : kFingerNames) {
      const auto& frame = plant->GetFrameByName(prefix + finger + "_tip");
      plant->RegisterCollisionGeometry(
          frame.body(), frame.GetFixedPoseInBodyFrame(),
          drake::geometry::Sphere(kTipRadius), finger + "_tip_patch",
          drake::multibody::CoulombFriction<double>(.8, .7));
    }
    const auto wrist =
        drake::geometry::GeometrySet(plant->GetCollisionGeometriesForBody(
            plant->GetBodyByName(prefix + "wrist")));
    for (const auto& finger : kFingerNames) {
      const auto& body =
          plant->GetBodyByName(prefix + finger + "_proximal_abd");
      sg->collision_filter_manager().Apply(
          drake::geometry::CollisionFilterDeclaration().ExcludeBetween(
              wrist, drake::geometry::GeometrySet(
                         plant->GetCollisionGeometriesForBody(body))));
    }
  }
  return index;
}
std::vector<drake::geometry::GeometryId> AddFixedUrdfPalm(
    Plant* plant, const Settings& settings) {
  // Parse the same URDF as the simulator. Clone only the welded wrist's
  // collision shapes so the reduced model retains exactly 15 actor DOFs.
  HandModel source(settings, false);
  const auto& wrist = source.plant->GetBodyByName(
      settings.hand.substr(0, 1) + "_wrist", source.hand_index);
  const auto& palm = plant->AddRigidBody(
      "palm", plant->AddModelInstance("palm"), wrist.default_spatial_inertia());
  plant->WeldFrames(plant->world_frame(), palm.body_frame(),
                    source.plant->EvalBodyPoseInWorld(*source.pc, wrist));
  const auto& inspector = source.scene_graph->model_inspector();
  std::vector<drake::geometry::GeometryId> geometries;
  for (auto id : source.plant->GetCollisionGeometriesForBody(wrist)) {
    const auto& shape = inspector.GetShape(id);
    // Drake's rigid Mesh collision uses the convex hull. Make that explicit
    // here to avoid C3's non-convex sphere/mesh query on the raw CAD triangles.
    std::unique_ptr<drake::geometry::Shape> collision = shape.Clone();
    if (const auto* mesh = dynamic_cast<const drake::geometry::Mesh*>(&shape))
      collision = std::make_unique<drake::geometry::Convex>(mesh->source(),
                                                          mesh->scale3());
    geometries.push_back(plant->RegisterCollisionGeometry(
        palm, inspector.GetPoseInFrame(id), *collision,
        inspector.GetName(id), *inspector.GetProximityProperties(id)));
  }
  DRAKE_THROW_UNLESS(!geometries.empty());
  return geometries;
}
HandModel::HandModel(const Settings& s, bool cube, const std::string& hand_path,
                     const std::string& cube_path)
    : settings_(s), with_cube_(cube) {
  drake::systems::DiagramBuilder<double> builder;
  auto pair = drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.0);
  plant = &pair.plant;
  scene_graph = &pair.scene_graph;
  hand_index = AddHand(plant, scene_graph, s.hand, hand_path);
  if (cube)
    cube_index = drake::multibody::Parser(plant)
                     .AddModels(cube_path.empty() ? s.sim.object_models.at(0)
                                                  : cube_path)
                     .at(0);
  plant->Finalize();
  diagram = builder.Build();
  context = diagram->CreateDefaultContext();
  pc = &plant->GetMyMutableContextFromRoot(context.get());
  lower = plant->GetPositionLowerLimits().head(20);
  upper = plant->GetPositionUpperLimits().head(20);
  velocity_limits = plant->GetVelocityUpperLimits().head(20);
  effort_limits.resize(20);
  for (auto ai : plant->GetJointActuatorIndices(hand_index))
    effort_limits[plant->get_joint_actuator(ai).input_start()] =
        plant->get_joint_actuator(ai).effort_limit();
  for (int i = 0; i < 5; ++i)
    tips[i] = &plant->GetFrameByName(s.hand.substr(0, 1) + "_" +
                                     kFingerNames[i] + "_tip");
  palm_geometries_ = plant->GetCollisionGeometriesForBody(
      plant->GetBodyByName(s.hand.substr(0, 1) + "_wrist", hand_index));
  for (int i = 0; i < 5; ++i)
    for (auto id : plant->GetCollisionGeometriesForBody(tips[i]->body()))
      if (scene_graph->model_inspector().GetName(id).find("_tip_patch") !=
          std::string::npos)
        tip_geometries_[i] = id;
  for (auto bi : plant->GetBodyIndices(hand_index)) {
    const auto& body = plant->get_body(bi);
    if (body.name().find("wrist") != std::string::npos) continue;
    for (auto geom : plant->GetCollisionGeometriesForBody(body))
      if (scene_graph->model_inspector().GetName(geom).find("_tip_patch") ==
          std::string::npos)
        non_tip_.emplace_back(geom, &body);
  }
  if (cube) {
    cube_geometry_ = plant
                         ->GetCollisionGeometriesForBody(
                             plant->GetBodyByName("cube", cube_index))
                         .at(0);
    SetCube(s.initial_cube);
  }
  SetState(s.initial_q);
}
void HandModel::SetState(const VectorXd& q, const VectorXd& v) {
  plant->SetPositions(pc, hand_index, q);
  plant->SetVelocities(pc, hand_index, v);
}
void HandModel::SetCube(const VectorXd& cube) {
  plant->SetPositions(pc, cube_index, cube.head(7));
  plant->SetVelocities(
      pc, cube_index,
      cube.size() == 13 ? VectorXd(cube.tail(6)) : VectorXd::Zero(6));
}
MatrixXd HandModel::Positions(const VectorXd& q) {
  SetState(q);
  MatrixXd xyz(5, 3);
  for (int i = 0; i < 5; ++i)
    xyz.row(i) = tips[i]->CalcPoseInWorld(*pc).translation().transpose();
  return xyz;
}
MatrixXd HandModel::Jacobian(const VectorXd& q) {
  SetState(q);
  MatrixXd J(15, 20);
  for (int i = 0; i < 5; ++i) {
    MatrixXd full(3, plant->num_velocities());
    plant->CalcJacobianTranslationalVelocity(
        *pc, JacobianWrtVariable::kV, *tips[i], Vector3d::Zero(),
        plant->world_frame(), plant->world_frame(), &full);
    J.middleRows(3 * i, 3) = full.leftCols(20);
  }
  return J;
}
namespace {
double BoxDistance(const Vector3d& p, const Vector3d& half) {
  const Vector3d d = p.cwiseAbs() - half;
  return d.cwiseMax(0).norm() + std::min(d.maxCoeff(), 0.0);
}
}  // namespace
double HandModel::TipCubeClearance(const VectorXd& q) {
  if (!with_cube_) return 1e6;
  const auto X =
      plant->EvalBodyPoseInWorld(*pc, plant->GetBodyByName("cube", cube_index));
  const auto points = Positions(q);
  double distance = 1e6;
  for (int i = 0; i < 5; ++i)
    distance =
        std::min(distance, BoxDistance(X.inverse() * points.row(i).transpose(),
                                       Vector3d::Constant(kCubeSize / 2)) -
                               kTipRadius);
  return distance;
}
bool HandModel::Safe(const VectorXd& q, double clearance) {
  if (clearance < 0) clearance = settings_.osc.non_tip_clearance;
  if (!q.allFinite() || (q.array() < lower.array()).any() ||
      (q.array() > upper.array()).any())
    return false;
  const MatrixXd xyz = Positions(q);
  const auto& query = scene_graph->get_query_output_port()
                          .Eval<drake::geometry::QueryObject<double>>(
                              scene_graph->GetMyContextFromRoot(*context));
  for (int i = 0; i < 5; ++i) {
    for (auto palm : palm_geometries_)
      if (query.ComputeSignedDistancePairClosestPoints(tip_geometries_[i], palm)
              .distance < -.0002)
        return false;
    for (int j = 0; j < i; ++j)
      if ((xyz.row(i) - xyz.row(j)).norm() < 2 * kTipRadius - .0002)
        return false;
  }
  for (const auto& pair : query.ComputePointPairPenetration()) {
    const auto* a = plant->GetBodyFromFrameId(query.inspector().GetFrameId(pair.id_A));
    const auto* b = plant->GetBodyFromFrameId(query.inspector().GetFrameId(pair.id_B));
    if (a->model_instance() == hand_index && b->model_instance() == hand_index &&
        pair.depth > 1e-5)
      return false;
  }
  if (!with_cube_) return true;
  const auto X =
      plant->EvalBodyPoseInWorld(*pc, plant->GetBodyByName("cube", cube_index));
  for (int i = 0; i < 5; ++i)
    if (BoxDistance(X.inverse() * xyz.row(i).transpose(),
                    Vector3d::Constant(kCubeSize / 2)) < kTipRadius - .0002)
      return false;
  for (const auto& [geom, body] : non_tip_)
    if (query.ComputeSignedDistancePairClosestPoints(geom, cube_geometry_)
            .distance < clearance)
      return false;
  return true;
}
std::pair<MatrixXd, VectorXd> HandModel::CollisionBarriers(const VectorXd& q,
                                                           const VectorXd& v) {
  SetState(q, v);
  MatrixXd rows = MatrixXd::Zero(non_tip_.size(), 20);
  VectorXd rhs = VectorXd::Constant(non_tip_.size(), -1e6);
  if (!with_cube_) return {rows, rhs};
  const auto& query = scene_graph->get_query_output_port()
                          .Eval<drake::geometry::QueryObject<double>>(
                              scene_graph->GetMyContextFromRoot(*context));
  const auto& g = settings_.osc;
  for (int i = 0; i < static_cast<int>(non_tip_.size()); ++i) {
    const auto pair = query.ComputeSignedDistancePairClosestPoints(
        non_tip_[i].first, cube_geometry_);
    if (pair.distance > g.collision_influence_distance) continue;
    MatrixXd JA(3, plant->num_velocities());
    plant->CalcJacobianTranslationalVelocity(
        *pc, JacobianWrtVariable::kV, non_tip_[i].second->body_frame(),
        pair.p_ACa, plant->world_frame(), plant->world_frame(), &JA);
    // Brake hand-induced closing motion against the measured object pose.
    // The floating cube's point-contact velocity jitter is not a controllable
    // joint velocity; feeding it through Kd demands impossible accelerations
    // from almost stationary mounting housings.
    const Eigen::RowVectorXd gradient = pair.nhat_BA_W.transpose()*JA.leftCols(20);
    if (gradient.norm() < 1e-10) continue;
    rows.row(i) = gradient;
    rhs[i] = g.collision_kp * (g.non_tip_clearance - pair.distance) -
             g.collision_kd * (gradient*v)[0];
  }
  return {rows, rhs};
}
bool HandModel::SolveIk(const MatrixXd& target, const VectorXd& seed,
                        VectorXd* result, double clearance, double tolerance) {
  if (clearance < 0) clearance = settings_.osc.non_tip_clearance;
  if (target.rows() != 5 || target.cols() != 3 || !target.allFinite())
    return false;
  VectorXd q = seed;
  const MatrixXd seed_xyz = Positions(seed);
  for (int i = 0; i < 5; ++i) {
    if ((target.row(i)-seed_xyz.row(i)).norm() <= tolerance) continue;
    // Seed straight chains on their curled side of the IK singularity. Drake
    // permits distal hyperextension; starting on that branch can drive both
    // distal joints into their lower limits before reaching a nearby target.
    q[4*i+2] = std::max(q[4*i+2], .1);
    q[4*i+3] = std::max(q[4*i+3], .1);
  }
  for (int iter = 0; iter < 70; ++iter) {
    const MatrixXd xyz = Positions(q), J = Jacobian(q);
    VectorXd delta = VectorXd::Zero(20);
    for (int i = 0; i < 5; ++i) {
      const auto Ji = J.block(3 * i, 4 * i, 3, 4);
      const Vector3d error = (target.row(i) - xyz.row(i)).transpose();
      delta.segment(4 * i, 4) =
          Ji.transpose() *
          (Ji * Ji.transpose() + 1e-6 * Eigen::Matrix3d::Identity())
              .ldlt()
              .solve(error);
      // Prefer the calibrated curled branch when the nearly straight open
      // chain admits two bends. The opposite branch can fold through an
      // adjacent finger despite reaching the same fingertip position.
      if (error.norm() > tolerance) {
        const Eigen::JacobiSVD<MatrixXd> svd(Ji, Eigen::ComputeFullV);
        const Eigen::Vector4d null = svd.matrixV().col(3);
        delta.segment(4*i, 4) += .02 * null *
            null.dot(settings_.initial_q.segment(4*i, 4)-q.segment(4*i, 4));
      }
    }
    const double scale =
        std::min(1.0, .08 / std::max(delta.cwiseAbs().maxCoeff(), 1e-12));
    q = (q + scale * delta).cwiseMax(lower).cwiseMin(upper);
    if ((Positions(q) - target).rowwise().norm().maxCoeff() < tolerance) {
      if (Safe(q, clearance)) {
        *result = q;
        return true;
      }
      if (!with_cube_) return false;
      // Each fingertip leaves one redundant joint DOF. Use that freedom to
      // clear the real palm's closely spaced mounting housings while retaining
      // the Cartesian target, rather than rejecting a feasible IK branch.
      const MatrixXd target_J = Jacobian(q);
      const auto& query = scene_graph->get_query_output_port()
                              .Eval<drake::geometry::QueryObject<double>>(
                                  scene_graph->GetMyContextFromRoot(*context));
      MatrixXd projector = MatrixXd::Identity(20, 20);
      for (int i = 0; i < 5; ++i) {
        const auto Ji = target_J.block(3*i, 4*i, 3, 4);
        projector.block(4*i, 4*i, 4, 4) -=
            Ji.transpose() * (Ji*Ji.transpose() +
                              1e-9*Eigen::Matrix3d::Identity()).ldlt().solve(Ji);
      }
      VectorXd correction = VectorXd::Zero(20);
      for (const auto& [geom, body] : non_tip_) {
        const auto pair = query.ComputeSignedDistancePairClosestPoints(
            geom, cube_geometry_);
        if (pair.distance >= clearance) continue;
        MatrixXd point_J(3, plant->num_velocities());
        plant->CalcJacobianTranslationalVelocity(
            *pc, JacobianWrtVariable::kV, body->body_frame(), pair.p_ACa,
            plant->world_frame(), plant->world_frame(), &point_J);
        const VectorXd gradient = point_J.leftCols(20).transpose()*pair.nhat_BA_W;
        const VectorXd direction = projector*gradient;
        const double gain = gradient.dot(direction);
        if (gain > 1e-12)
          correction += direction * std::min(
              (clearance + 1e-5 - pair.distance)/gain,
              .04/std::max(direction.norm(), 1e-12));
      }
      for (const auto& pair : query.ComputePointPairPenetration()) {
        const auto* a = plant->GetBodyFromFrameId(query.inspector().GetFrameId(pair.id_A));
        const auto* b = plant->GetBodyFromFrameId(query.inspector().GetFrameId(pair.id_B));
        if (a->model_instance() != hand_index || b->model_instance() != hand_index ||
            pair.depth <= 1e-5)
          continue;
        MatrixXd JA(3, plant->num_velocities()), JB = JA;
        plant->CalcJacobianTranslationalVelocity(
            *pc, JacobianWrtVariable::kV, a->body_frame(),
            plant->EvalBodyPoseInWorld(*pc, *a).inverse()*pair.p_WCa,
            plant->world_frame(), plant->world_frame(), &JA);
        plant->CalcJacobianTranslationalVelocity(
            *pc, JacobianWrtVariable::kV, b->body_frame(),
            plant->EvalBodyPoseInWorld(*pc, *b).inverse()*pair.p_WCb,
            plant->world_frame(), plant->world_frame(), &JB);
        const VectorXd gradient = (JA-JB).leftCols(20).transpose()*pair.nhat_BA_W;
        const VectorXd direction = projector*gradient;
        const double gain = gradient.dot(direction);
        if (gain > 1e-12)
          correction += direction * std::min(
              (pair.depth + .0001)/gain,
              .04/std::max(direction.norm(), 1e-12));
      }
      if (correction.norm() < 1e-8)
        correction = .02*projector*(settings_.initial_q-q);
      if (correction.norm() < 1e-8) return false;
      q = (q + correction).cwiseMax(lower).cwiseMin(upper);
    }
  }
  return false;
}
VectorXd HandModel::ReducedState(const VectorXd& q, const VectorXd& v,
                                 const VectorXd& cube) {
  VectorXd result(43);
  const MatrixXd xyz = Positions(q);
  const VectorXd speed = Jacobian(q) * v;
  for (int i = 0; i < 5; ++i) result.segment(3 * i, 3) = xyz.row(i).transpose();
  result.segment(15, 7) = cube.head(7);
  result.segment(22, 15) = speed;
  result.tail(6) = cube.tail(6);
  return result;
}
VectorXd FingertipContactForces(const Plant& plant, const Context& context,
                                Index hand, const std::string& side) {
  VectorXd forces = VectorXd::Zero(15);
  const auto& results =
      plant.get_contact_results_output_port()
          .Eval<drake::multibody::ContactResults<double>>(context);
  for (int k = 0; k < results.num_point_pair_contacts(); ++k) {
    const auto& contact = results.point_pair_contact_info(k);
    for (int i = 0; i < 5; ++i) {
      const auto& body = plant
                             .GetFrameByName(side.substr(0, 1) + "_" +
                                             kFingerNames[i] + "_tip")
                             .body();
      const auto geometries = plant.GetCollisionGeometriesForBody(body);
      const bool is_a =
          std::find(geometries.begin(), geometries.end(),
                    contact.point_pair().id_A) != geometries.end();
      const bool is_b =
          std::find(geometries.begin(), geometries.end(),
                    contact.point_pair().id_B) != geometries.end();
      if (is_a &&
          plant.get_body(contact.bodyB_index()).model_instance() != hand)
        forces.segment(3 * i, 3) -= contact.contact_force();
      if (is_b &&
          plant.get_body(contact.bodyA_index()).model_instance() != hand)
        forces.segment(3 * i, 3) += contact.contact_force();
    }
  }
  return forces;
}
}  // namespace dairlib::wuji
