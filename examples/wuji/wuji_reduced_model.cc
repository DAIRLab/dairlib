#include "examples/wuji/wuji_reduced_model.h"

#include "c3/multibody/contact_evaluator.h"

#include "drake/geometry/collision_filter_declaration.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/solvers/osqp_solver.h"
#include "drake/solvers/moby_lcp_solver.h"
#include "drake/solvers/solve.h"
#include "drake/systems/framework/diagram_builder.h"

#include <set>
#include <limits>

namespace dairlib::wuji {
Settings YawGraspSettings(const std::string& side) {
  auto settings = OptunaSettings(
      side, Load<OptunaScenario>("examples/wuji/optuna_scenario.yaml"));
  settings.initial_q = Load<ReducedGrasp>("examples/wuji/calibration/" + side +
                                          "_contact_spheres.json")
                           .joint_positions;
  DRAKE_THROW_UNLESS(settings.initial_q.size() == 20 &&
                     settings.initial_q.allFinite());
  return settings;
}
void UseGrasp(const std::string& grasp, Settings* settings) {
  if (grasp == "designed") return;
  if (grasp.rfind("table", 0) == 0) {
    // "table<suffix>": the palm-down table scene,
    // calibration/<hand>_table_grasp<suffix>.json (e.g. table_yaw45, fitted
    // to the cube turned by 45 deg; the sim turns it with --cube_yaw_degrees).
    const auto table = Load<TableGrasp>("examples/wuji/calibration/" + settings->hand +
                                        "_table_grasp" + grasp.substr(5) + ".json");
    DRAKE_THROW_UNLESS(table.joint_positions.size() == 20 &&
                       table.joint_positions.allFinite() &&
                       table.cube_center.allFinite() && table.hand_xyz.allFinite() &&
                       table.hand_rpy.allFinite());
    settings->initial_q = table.joint_positions;
    settings->initial_cube << 1, 0, 0, 0, table.cube_center;
    settings->table = true;
    settings->lcs_palm = "table";
    settings->lcs_cube_palm = "spheres";
    settings->lcs_cube_edge_spheres = false;  // Table contacts: the 8 corner spheres.
    // The table example's own progress params (parameters/table_*).
    settings->controller.progress_params = Load<SamplingC3ProgressParams>(
        "examples/wuji/parameters/table_progress_params_c3plus.yaml");
    SetHandWorldPose(drake::math::RigidTransformd(
        drake::math::RollPitchYawd(table.hand_rpy), table.hand_xyz));
    return;
  }
  // "shelf<suffix>": calibration/<hand>_shelf_grasp<suffix>.json, e.g.
  // shelf_yaw<deg> (fitted to the cube turned by <deg>; the sim turns the
  // cube with --cube_yaw_degrees) or shelf_<tag>_yaw<deg> (fit_shelf_grasp.py
  // --tag, another finger layout).
  DRAKE_THROW_UNLESS(grasp.rfind("shelf", 0) == 0);
  const std::string suffix = grasp.substr(5);
  const auto shelf = Load<ShelfGrasp>("examples/wuji/calibration/" + settings->hand +
                                      "_shelf_grasp" + suffix + ".json");
  DRAKE_THROW_UNLESS(shelf.joint_positions.size() == 20 &&
                     shelf.joint_positions.allFinite() &&
                     shelf.cube_center.allFinite());
  settings->initial_q = shelf.joint_positions;
  settings->initial_cube.tail<3>() = shelf.cube_center;
}
Settings RollGraspSettings(const std::string& side) {
  auto settings = YawGraspSettings(side);
  const std::string cube_file = "examples/wuji/urdf/cube/cube_roll_5cm.sdf";
  settings.sim.object_models = {cube_file};
  settings.controller.object_models = {cube_file};
  settings.initial_cube[6] = settings.geometry.palm_top + kCubeSize / 2;
  const std::string grasp_file =
      "examples/wuji/calibration/" + side + "_roll_grasp.json";
  if (std::ifstream(grasp_file).good()) {
    const auto grasp = Load<ShelfGrasp>(grasp_file);
    settings.initial_q = grasp.joint_positions;
    settings.initial_cube.tail<3>() = grasp.cube_center;
  } else {
    settings.initial_q =
        Load<ReducedGrasp>("examples/wuji/calibration/right_roll_grasp.json")
            .joint_positions;
  }
  DRAKE_THROW_UNLESS(settings.initial_q.size() == 20 &&
                     settings.initial_q.allFinite());
  return settings;
}
Settings ReducedSettings(const std::string& side) {
  auto settings = YawGraspSettings(side);
  settings.sim.realtime_rate =
      Load<ReducedLlmParams>(settings.reduced_llm_params_file).realtime_rate;
  return settings;
}
void AddPlanningContactIllustrations(Plant* plant, Index hand,
                                     const std::string& side) {
  for (const auto& fit : FittedFingerContacts(side))
    plant->RegisterVisualGeometry(
        plant->GetBodyByName(fit.body, hand),
        drake::math::RigidTransformd(fit.center),
        drake::geometry::Sphere(fit.radius),
        fit.body + "_planner_sphere_" + std::to_string(fit.center.z()),
        Eigen::Vector4d(.15, .65, 1., .35));
}
ContactGroups RegisterReducedFingerContacts(Plant* plant, SceneGraph* sg,
                                            Index hand, Index cube,
                                            const std::string& side) {
  ContactGroups groups(5);
  const auto cube_geom = plant->GetCollisionGeometriesForBody(
      plant->GetBodyByName("cube", cube))[0];
  std::vector<drake::geometry::GeometryId> cad, spheres;
  for (auto bi : plant->GetBodyIndices(hand))
    for (auto id : plant->GetCollisionGeometriesForBody(plant->get_body(bi)))
      cad.push_back(id);
  for (const auto& fit : FittedFingerContacts(side)) {
    auto id = plant->RegisterCollisionGeometry(
        plant->GetBodyByName(fit.body, hand),
        drake::math::RigidTransformd(fit.center),
        drake::geometry::Sphere(fit.radius),
        fit.body + "_planner_sphere_" + std::to_string(spheres.size()),
        drake::multibody::CoulombFriction<double>(.8, .7));
    groups.at(fit.finger).emplace_back(id, cube_geom);
    spheres.push_back(id);
  }
  using drake::geometry::CollisionFilterDeclaration;
  using drake::geometry::GeometrySet;
  // Only the controller uses these contact pairs. Simulation retains every
  // original URDF finger/cube collision pair and registers no contact spheres.
  sg->collision_filter_manager().Apply(
      CollisionFilterDeclaration()
          .ExcludeBetween(GeometrySet(spheres), GeometrySet(cad))
          .ExcludeWithin(GeometrySet(spheres)));
  return groups;
}

lcmt_timestamped_saved_traj PositionCommandTrajectory(const VectorXd& command,
                                                      double stiffness,
                                                      double time,
                                                      double duration) {
  DRAKE_THROW_UNLESS(command.size() == 20 && command.allFinite() &&
                     stiffness > 0 && duration > 0);
  LcmTrajectory saved({}, {}, "", "", false);
  for (const std::string name :
       {"joint_position_target", "joint_velocity_target", "joint_torque_target",
        "joint_stiffness"}) {
    LcmTrajectory::Trajectory block;
    block.traj_name = name;
    block.datatypes = std::vector<std::string>(20, "double");
    block.time_vector = Eigen::Vector2d(time, time + duration);
    block.datapoints = MatrixXd::Zero(20, 2);
    if (name == "joint_position_target")
      block.datapoints = command.replicate(1, 2);
    if (name == "joint_stiffness") block.datapoints.setConstant(stiffness);
    saved.AddTrajectory(name, block);
  }
  lcmt_timestamped_saved_traj out{};
  out.utime = std::llround(time * 1e6);
  out.saved_traj = saved.GenerateLcmObject();
  return out;
}

JointPositionActuation::JointPositionActuation(const Settings& settings)
    : period_(settings.sim.dt) {
  AddHand(&plant_, nullptr, settings.hand);
  plant_.Finalize();
  pc_ = plant_.CreateDefaultContext();
  const auto options = Load<ReducedOptions>(settings.reduced_c3_options_file);
  speed_fraction_ = options.servo_speed_fraction;
  damping_ratio_ = options.servo_damping_ratio;
  timeout_ = options.dt * options.horizon;
  VectorXd initial = VectorXd::Zero(42);
  initial.head(20) = settings.initial_q;
  initial.segment(20, 20).setConstant(options.stiffness);
  initial[40] = -1;
  DeclareDiscreteState(initial);
  DeclareVectorInputPort("hand_state", drake::systems::BasicVector<double>(40));
  DeclareAbstractInputPort("joint_position_command",
                           drake::Value<lcmt_timestamped_saved_traj>{});
  DeclarePeriodicDiscreteUpdateEvent(period_, 0,
                                     &JointPositionActuation::Update);
  DeclareVectorOutputPort("torque", drake::systems::BasicVector<double>(20),
                          &JointPositionActuation::Torque);
}
drake::systems::EventStatus JointPositionActuation::Update(
    const Context& context,
    drake::systems::DiscreteValues<double>* state) const {
  VectorXd next = context.get_discrete_state_vector().get_value();
  const auto& message =
      get_input_port(1).Eval<lcmt_timestamped_saved_traj>(context);
  const double stamp = message.utime * 1e-6;
  if (stamp > next[40] && message.saved_traj.num_trajectories > 0) {
    const LcmTrajectory saved(message.saved_traj);
    if (saved.HasTrajectory("joint_position_target") &&
        saved.HasTrajectory("joint_stiffness")) {
      const auto& q = saved.GetTrajectory("joint_position_target").datapoints;
      const auto& stiffness = saved.GetTrajectory("joint_stiffness").datapoints;
      if (q.rows() == 20 && q.cols() >= 2 && stiffness.rows() == 20 &&
          stiffness.cols() == q.cols() && q.allFinite() &&
          stiffness.allFinite() && (stiffness.array() > 0).all() &&
          (stiffness.array() <= 100).all() &&
          q.isApprox(q.col(0).replicate(1, q.cols())) &&
          stiffness.isApprox(stiffness.col(0).replicate(1, stiffness.cols()))) {
        next.head(20) = q.col(0)
                            .cwiseMax(plant_.GetPositionLowerLimits())
                            .cwiseMin(plant_.GetPositionUpperLimits());
        next.segment(20, 20) = stiffness.col(0);
        next[40] = stamp;
        next[41] = 1;
      }
    }
  }
  if (context.get_time() - next[40] > timeout_ && next[41] > 0) {
    next.head(20) = get_input_port(0).Eval(context).head(20);
    next[41] = 0;
  }
  state->get_mutable_vector().SetFromVector(next);
  return drake::systems::EventStatus::Succeeded();
}
void JointPositionActuation::Torque(
    const Context& context, drake::systems::BasicVector<double>* out) const {
  const auto qv = get_input_port(0).Eval(context);
  const auto& state = context.get_discrete_state_vector().get_value();
  out->SetFromVector(ImplicitJointServo(
      plant_, pc_.get(), qv.head(20), qv.tail(20), state.head(20),
      state.segment(20, 20), period_, speed_fraction_, damping_ratio_));
}

WujiReducedModel::WujiReducedModel(const Settings& settings,
                                   ReducedOptions options)
    : settings_(settings), options_(options) {
  DRAKE_THROW_UNLESS(
      options_.dt > 0 && options_.stiffness > 0 && options_.mass_scale > 0 &&
      options_.horizon >= 2 && options_.iterations > 0 &&
      options_.command_step > 0 &&
      options_.command_step / options_.dt <=
          settings.osc.joint_velocity + 1e-9 &&
      options_.orientation_step > 0 && options_.friction >= 0 &&
      options_.palm_friction >= 0 && options_.orientation_weight > 0 &&
      options_.position_weight > 0 && options_.input_weight > 0 &&
      options_.contact_weight > 0 && options_.rho_scale >= 1 &&
      options_.eta_weight > 0 && options_.terminal_weight > 0 &&
      options_.contacts_per_finger >= 1 && options_.contacts_per_finger <= 2 &&
      options_.friction_directions >= 4 && options_.friction_directions % 2 == 0);
  drake::systems::DiagramBuilder<double> builder;
  auto [plant, sg] =
      drake::multibody::AddMultibodyPlantSceneGraph(&builder, 0.);
  plant_ = &plant;
  scene_graph_ = &sg;
  hand_ = AddHand(&plant, &sg, settings.hand, "", false);
  cube_ = drake::multibody::Parser(&plant).AddModels(
      settings.sim.object_models[0])[0];
  finger_pairs_ =
      RegisterReducedFingerContacts(&plant, &sg, hand_, cube_, settings.hand);
  pairs_ = AddLcsPalmContacts(&plant, &sg, cube_, settings);
  plant.Finalize();
  lower_ = plant.GetPositionLowerLimits().head(20);
  upper_ = plant.GetPositionUpperLimits().head(20);
  efforts_.resize(20);
  for (int i = 0; i < 20; ++i)
    efforts_[i] =
        plant.get_joint_actuator(drake::multibody::JointActuatorIndex(i))
            .effort_limit();
  scale_ = VectorXd::Ones(27);
  previous_command_ = settings.initial_q;
  scale_.tail(3).setConstant(100.);
  diagram_ = builder.Build();
  context_ = diagram_->CreateDefaultContext();
  pc_ = &plant.GetMyMutableContextFromRoot(context_.get());
}

c3::LCS WujiReducedModel::Linearize(const VectorXd& q) {
  DRAKE_THROW_UNLESS(q.size() == 27 && q.allFinite());
  plant_->SetPositions(pc_, q);
  plant_->SetVelocities(pc_, VectorXd::Zero(26));
  const MatrixXd N = plant_->MakeVelocityToQDotMap(*pc_);
  const MatrixXd Nplus = plant_->MakeQDotToVelocityMap(*pc_);
  MatrixXd mass(26, 26);
  plant_->CalcMassMatrix(*pc_, &mass);
  // Force-to-increment mobility: joint stiffness, object M/h^2. Robot
  // inertia is omitted, exactly as in the position-actuated reference model.
  MatrixXd mobility = MatrixXd::Zero(26, 26);
  mobility.topLeftCorner(20, 20).diagonal().setConstant(1 / options_.stiffness);
  mobility.bottomRightCorner(6, 6) = options_.dt * options_.dt /
                                     options_.mass_scale *
                                     mass.bottomRightCorner(6, 6).inverse();
  VectorXd external = plant_->CalcGravityGeneralizedForces(*pc_);
  external.head(20).setZero();  // Servo compensates hand gravity.
  const VectorXd drift_v = mobility * external;
  MatrixXd A = MatrixXd::Identity(27, 27);
  A.topLeftCorner(20, 20).setZero();
  MatrixXd B = MatrixXd::Zero(27, 20);
  B.topRows(20).setIdentity();
  std::vector<drake::SortedPair<drake::geometry::GeometryId>> contacts;
  const auto& query = scene_graph_->get_query_output_port()
                          .Eval<drake::geometry::QueryObject<double>>(
                              scene_graph_->GetMyContextFromRoot(*context_));
  const auto& inspector = query.inspector();
  const auto cube_geom = plant_->GetCollisionGeometriesForBody(
      plant_->GetBodyByName("cube", cube_))[0];
  const int per_finger = options_.contacts_per_finger;
  for (const auto& group : finger_pairs_) {
    if (!options_.urdf_surface_linearization) {
      auto closest = c3::multibody::LCSFactory::GetNClosestContactPairs(
          *plant_, *pc_, group, per_finger);
      contacts.insert(contacts.end(), closest.begin(), closest.end());
      continue;
    }
    std::vector<std::pair<double, drake::SortedPair<drake::geometry::GeometryId>>> candidates;
    std::set<std::string> bodies;
    for (const auto& pair : group) {
      const auto sphere = pair.first() == cube_geom ? pair.second() : pair.first();
      const auto* body = plant_->GetBodyFromFrameId(inspector.GetFrameId(sphere));
      // Two inscribed spheres on one link become the same CAD witness after
      // surface calibration. Keep distinct moving links instead of duplicating
      // a physical contact and changing its ADMM force penalty.
      if (!bodies.insert(body->name()).second) continue;
      for (auto cad : plant_->GetCollisionGeometriesForBody(*body))
        if (dynamic_cast<const drake::geometry::Mesh*>(&inspector.GetShape(cad)))
          candidates.emplace_back(
              query.ComputeSignedDistancePairClosestPoints(cad, cube_geom).distance,
              pair);
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    DRAKE_THROW_UNLESS(candidates.size() >= per_finger);
    for (int i = 0; i < per_finger; ++i) contacts.push_back(candidates[i].second);
  }
  contacts.insert(contacts.end(), pairs_.begin(), pairs_.end());
  const int m = 4 * contacts.size();
  MatrixXd W(m, 26), normal(m, 26), tangential(m, 26);
  VectorXd phi(m);
  gaps_.resize(contacts.size());
  audit_pairs_.clear();
  if (audit_enabled_) {
    audit_.contact_names.clear();
  }
  for (int i = 0; i < static_cast<int>(contacts.size()); ++i) {
    auto actual_pair = contacts[i];
    c3::multibody::PolytopeContactEvaluator<double> contact(*plant_,
                                                            contacts[i], 2);
    auto [gap, J] = contact.Eval(*pc_);
    if (i < 5 * per_finger && options_.urdf_surface_linearization) {
      // Inscribed spheres are conservative: a mesh can touch before its
      // approximation. Calibrate the local gap and witness Jacobian against
      // that link's actual URDF collision hull, without changing physics.
      const auto& inspector = query.inspector();
      const auto cube_geom = plant_->GetCollisionGeometriesForBody(
          plant_->GetBodyByName("cube", cube_))[0];
      const auto sphere = contacts[i].first() == cube_geom
                              ? contacts[i].second()
                              : contacts[i].first();
      const auto* body =
          plant_->GetBodyFromFrameId(inspector.GetFrameId(sphere));
      drake::geometry::GeometryId cad;
      for (auto id : plant_->GetCollisionGeometriesForBody(*body))
        if (dynamic_cast<const drake::geometry::Mesh*>(&inspector.GetShape(id)))
          cad = id;
      const auto pair =
          query.ComputeSignedDistancePairClosestPoints(cad, cube_geom);
      actual_pair = drake::SortedPair<drake::geometry::GeometryId>(cad, cube_geom);
      MatrixXd JA(3, 26), JB(3, 26);
      plant_->CalcJacobianTranslationalVelocity(
          *pc_, drake::multibody::JacobianWrtVariable::kV, body->body_frame(),
          inspector.GetPoseInFrame(cad) * pair.p_ACa, plant_->world_frame(),
          plant_->world_frame(), &JA);
      const auto& cube_body = plant_->GetBodyByName("cube", cube_);
      plant_->CalcJacobianTranslationalVelocity(
          *pc_, drake::multibody::JacobianWrtVariable::kV,
          cube_body.body_frame(),
          inspector.GetPoseInFrame(cube_geom) * pair.p_BCb,
          plant_->world_frame(), plant_->world_frame(), &JB);
      const Vector3d normal_W = pair.nhat_BA_W;
      const Vector3d t1 = normal_W.unitOrthogonal(), t2 = normal_W.cross(t1);
      const MatrixXd relative = JA - JB;
      J.row(0) = normal_W.transpose() * relative;
      J.row(1) = t1.transpose() * relative;
      J.row(2) = t2.transpose() * relative;
      J.row(3) = -J.row(1);
      J.row(4) = -J.row(2);
      gap = pair.distance;
    }
    gaps_[i] = gap;
    audit_pairs_.push_back(actual_pair);
    if (audit_enabled_) {
      const auto& inspector = query.inspector();
      audit_.contact_names.push_back(
          plant_->GetBodyFromFrameId(inspector.GetFrameId(actual_pair.first()))->name() +
          "/" + inspector.GetName(actual_pair.first()) + ":" +
          plant_->GetBodyFromFrameId(inspector.GetFrameId(actual_pair.second()))->name() +
          "/" + inspector.GetName(actual_pair.second()));
    }
    for (int r = 0; r < 4; ++r) {
      normal.row(4 * i + r) = J.row(0);
      const double friction =
          i < 5 * per_finger ? options_.friction : options_.palm_friction;
      W.row(4 * i + r) = J.row(0) + friction * J.row(1 + r);
      tangential.row(4 * i + r) = J.row(1 + r);
      phi[4 * i + r] = gap;
    }
  }
  // λ is expressed in 0.1 N, η in 1 cm. This balances the two sides of
  // complementarity without changing the mechanical system.
  const MatrixXd D = N * mobility * W.transpose() * .1;
  const VectorXd d = N * drift_v;
  const MatrixXd Wq = W * Nplus;
  const MatrixXd E =
      (normal * Nplus + Wq * (A - MatrixXd::Identity(27, 27))) * 100.;
  const MatrixXd F = W * mobility * W.transpose() * 10.;
  const MatrixXd H = Wq * B * 100.;
  const VectorXd c = (phi + W * drift_v) * 100.;
  const MatrixXd S = scale_.asDiagonal(),
                 Si = scale_.cwiseInverse().asDiagonal();
  normal_gap_jacobian_.resize(contacts.size(), 27);
  for (int i = 0; i < static_cast<int>(contacts.size()); ++i)
    normal_gap_jacobian_.row(i) = normal.row(4 * i) * Nplus * Si;
  if (audit_enabled_) audit_.normal_gap_jacobian = normal_gap_jacobian_;
  if (audit_enabled_) audit_.generalized_forces = .1 * W.transpose();
  if (options_.stewart_trinkle) {
    // Per contact: [normal force, four nonnegative friction rays, slip dual].
    // Forces use 0.1 N; the slip dual uses 1 cm. Their complementary slacks
    // use 1 cm and 0.1 N respectively, so every product is in 0.001 N m.
    // Unlike the cone-increment relaxation above, normal force is paired
    // with the actual normal gap, not normal gap plus tangential travel.
    const int count = contacts.size(), directions = options_.friction_directions,
              stride = directions + 2;
    struct JointStop { int joint; double sign, gap; };
    std::vector<JointStop> stops;
    // A mechanical stop supplies a reaction torque. Position bounds alone
    // cannot model that reaction, causing infeasible equilibria near a stop.
    // Retain nearby stops; distant ones remain protected by hard state bounds.
    for (int j = 0; j < 20; ++j) {
      if (q[j] - lower_[j] < .15 + options_.command_step)
        stops.push_back({j, 1., q[j] - lower_[j]});
      if (upper_[j] - q[j] < .15 + options_.command_step)
        stops.push_back({j, -1., upper_[j] - q[j]});
    }
    if (audit_enabled_) audit_.joint_stops = stops.size();
    const int size = stride * count + stops.size();
    MatrixXd force_map = MatrixXd::Zero(26, size);
    MatrixXd J = MatrixXd::Zero(size, 26);
    VectorXd offsets = VectorXd::Zero(size);
    for (int i = 0; i < count; ++i) {
      force_map.col(stride * i) = normal.row(4 * i).transpose();
      J.row(stride * i) = normal.row(4 * i);
      offsets[stride * i] = gaps_[i];
      for (int r = 0; r < directions; ++r) {
        const double angle = 2 * M_PI * r / directions;
        J.row(stride * i + 1 + r) =
            std::cos(angle) * tangential.row(4 * i) +
            std::sin(angle) * tangential.row(4 * i + 1);
        force_map.col(stride * i + 1 + r) = J.row(stride * i + 1 + r).transpose();
      }
    }
    for (int i = 0; i < static_cast<int>(stops.size()); ++i) {
      const auto& stop = stops[i];
      const int column = stride * count + i;
      // Stop multipliers use 0.01 Nm and angular slacks use 0.1 rad.
      force_map(stop.joint, column) = .1 * stop.sign;
      J(column, stop.joint) = .1 * stop.sign;
      offsets[column] = .1 * stop.gap;
    }
    const MatrixXd Dst = N * mobility * force_map * .1;
    MatrixXd Est = J * Nplus * (A - MatrixXd::Identity(27, 27)) * 100.;
    for (int i = 0; i < count; ++i)
      Est.row(stride * i) += normal.row(4 * i) * Nplus * 100.;
    for (int i = 0; i < static_cast<int>(stops.size()); ++i) {
      const int row = stride * count + i;
      Est.row(row) += J.row(row) * Nplus * 100.;
    }
    MatrixXd Fst = J * mobility * force_map * 10.;
    for (int i = 0; i < count; ++i) {
      Fst(stride * i + stride - 1, stride * i) =
          i < 5 * per_finger ? options_.friction : options_.palm_friction;
      for (int r = 0; r < directions; ++r) {
        Fst(stride * i + 1 + r, stride * i + stride - 1) = 1;
        Fst(stride * i + stride - 1, stride * i + 1 + r) = -1;
      }
    }
    if (audit_enabled_) audit_.generalized_forces = .1 * force_map;
    return c3::LCS(S * A * Si, S * B, S * Dst, S * d, Est * Si, Fst,
                   J * Nplus * B * 100., (offsets + J * drift_v) * 100.,
                   options_.horizon, options_.dt);
  }
  return c3::LCS(S * A * Si, S * B, S * D, S * d, E * Si, F, H, c,
                 options_.horizon, options_.dt);
}

VectorXd WujiReducedModel::SelectedContactGaps(const VectorXd& q) {
  const VectorXd previous = plant_->GetPositions(*pc_);
  VectorXd normalized = q;
  normalized.segment<4>(20).normalize();
  plant_->SetPositions(pc_, normalized);
  const auto& query = scene_graph_->get_query_output_port()
                          .Eval<drake::geometry::QueryObject<double>>(
                              scene_graph_->GetMyContextFromRoot(*context_));
  VectorXd result(audit_pairs_.size());
  for (int i = 0; i < result.size(); ++i) {
    const auto& pair = audit_pairs_[i];
    result[i] = query.ComputeSignedDistancePairClosestPoints(
                        pair.first(), pair.second()).distance;
  }
  plant_->SetPositions(pc_, previous);
  return result;
}

VectorXd WujiReducedModel::Plan(const VectorXd& measured,
                                const VectorXd& goal) {
  DRAKE_THROW_UNLESS(goal.size() == 27 && goal.allFinite());
  DRAKE_THROW_UNLESS(measured.size() == 27 && measured.allFinite());
  VectorXd q = measured;
  // Drake's compliant joint stops can report a tiny penetration. Project the
  // linearization point onto the hardware range; do not widen that range or
  // turn a stop penetration into an infeasible initial-state equality.
  q.head(20) = q.head(20).cwiseMax(lower_).cwiseMin(upper_);
  auto lcs = Linearize(q);
  const int n = 27, u = 20, m = lcs.num_lambdas(), z = n + u + 2 * m;
  VectorXd desired = goal - q;
  // The local quaternion chart must use the nearest sign.
  if (goal.segment<4>(20).dot(q.segment<4>(20)) < 0)
    desired.segment<4>(20) = -goal.segment<4>(20) - q.segment<4>(20);
  Eigen::Quaterniond current(q[20], q[21], q[22], q[23]);
  Eigen::Quaterniond target(goal[20], goal[21], goal[22], goal[23]);
  const double angle = current.angularDistance(target);
  if (angle > options_.orientation_step) {
    const auto local = current.slerp(options_.orientation_step / angle, target);
    desired.segment<4>(20) =
        Eigen::Vector4d(local.w(), local.x(), local.y(), local.z()) -
        q.segment<4>(20);
  }
  desired = scale_.asDiagonal() * desired;
  MatrixXd Q = MatrixXd::Identity(n, n) * .01;
  Q.block<4, 4>(20, 20) =
      options_.orientation_weight * MatrixXd::Identity(4, 4);
  Q.bottomRightCorner(3, 3) =
      options_.position_weight * MatrixXd::Identity(3, 3);
  MatrixXd R = MatrixXd::Identity(u, u) * options_.input_weight;
  MatrixXd G = MatrixXd::Zero(z, z);
  G.block(n, n, m, m).diagonal().setConstant(options_.contact_weight);
  G.bottomRightCorner(m, m).diagonal().setConstant(options_.contact_weight);
  G.bottomRightCorner(m, m) *= options_.eta_weight;
  if (options_.stewart_trinkle) {
    const int stride = options_.friction_directions + 2;
    for (int i = 0; i < gaps_.size(); ++i) {
      const int slip = stride * i + stride - 1;
      // Slip dual and friction-cone slack exchange the displacement/force
      // units of normal force and normal gap. Apply the metric by units,
      // rather than incorrectly penalizing force-cone slack as a distance.
      G(n + slip, n + slip) *= options_.slip_dual_weight;
      G(n + m + u + slip, n + m + u + slip) /= options_.eta_weight;
    }
  }
  auto Qs = std::vector<MatrixXd>(options_.horizon + 1, Q);
  Qs.back() *= options_.terminal_weight;
  const MatrixXd input_cost = options_.input_difference_cost
                                  ? MatrixXd::Zero(u, u).eval() : R;
  MatrixXd projection_metric = MatrixXd::Zero(z, z);
  if (options_.stewart_trinkle && options_.palm_slip_projection_weight != 1) {
    projection_metric = G;
    const int stride = options_.friction_directions + 2;
    for (int i = 5 * options_.contacts_per_finger; i < gaps_.size(); ++i) {
      const int slip = stride * i + stride - 1;
      projection_metric(n + slip, n + slip) *= options_.palm_slip_projection_weight;
    }
  }
  c3::C3::CostMatrices costs(
      Qs, std::vector<MatrixXd>(options_.horizon, input_cost),
      std::vector<MatrixXd>(options_.horizon, G),
      std::vector<MatrixXd>(options_.horizon, projection_metric));
  c3::C3Options opts;
  opts.warm_start = false;
  opts.penalize_input_change = false;
  opts.scale_lcs = true;
  opts.end_on_qp_step = true;
  opts.admm_iter = options_.iterations;
  opts.rho_scale = options_.rho_scale;
  opts.num_threads = 1;
  opts.final_augmented_cost_contact_scaling = 10.;
  opts.final_augmented_cost_contact_indices = std::vector<int>{};
  for (int i = 0; i < m; ++i)
    opts.final_augmented_cost_contact_indices->push_back(i);
  c3::C3Plus solver(lcs, costs,
                    std::vector<VectorXd>(options_.horizon + 1, desired), opts);
  const VectorXd input_anchor = previous_command_ - q.head(20);
  if (options_.input_difference_cost) solver.AddInputDifferenceCost(R, input_anchor);
  // Cold start every solve, including contact modes and primal trajectories.
  // The previous command is only the actuator's input-rate cost anchor.
  const double contact_scale = lcs.A()[0].norm() / lcs.D()[0].norm();
  drake::solvers::SolverOptions osqp;
  osqp.SetOption(drake::solvers::OsqpSolver::id(), "warm_starting", 0);
  osqp.SetOption(drake::solvers::OsqpSolver::id(), "max_iter", 10000);
  osqp.SetOption(drake::solvers::OsqpSolver::id(), "eps_abs", 1e-5);
  osqp.SetOption(drake::solvers::OsqpSolver::id(), "eps_rel", 1e-5);
  // The generic C3 default rho=1e-4 is slow for these force/slack scales.
  // Use fixed adaptation intervals so behavior does not depend on CPU timing.
  osqp.SetOption(drake::solvers::OsqpSolver::id(), "rho", .1);
  osqp.SetOption(drake::solvers::OsqpSolver::id(), "adaptive_rho_interval", 25);
  solver.SetSolverOptions(osqp);
  MatrixXd select = MatrixXd::Zero(20, 27);
  select.leftCols(20).setIdentity();
  solver.AddLinearConstraint(select, lower_ - q.head(20), upper_ - q.head(20),
                             c3::STATE);
  // This task is a level, palm-supported yaw rotation. Keep the local chart
  // near the support face instead of allowing a roll/pitch shortcut.
  MatrixXd level = MatrixXd::Zero(3, 27);
  level(0, 21) = 1;
  level(1, 22) = 1;
  level(2, 26) = 1;
  VectorXd lb(3), ub(3);
  // Include the measured pose if a contact impulse has tilted/lifted the
  // cube. Q still drives it level; its initial state must remain feasible.
  const double roll_limit = std::max(.02, std::abs(q[21]));
  const double pitch_limit = std::max(.02, std::abs(q[22]));
  lb << -roll_limit - q[21], -pitch_limit - q[22],
      100 * (std::min(settings_.geometry.palm_top + kCubeSize / 2 - .001, q[26]) - q[26]);
  ub << roll_limit - q[21], pitch_limit - q[22],
      100 * (std::max(settings_.geometry.palm_top + kCubeSize / 2 + .002, q[26]) - q[26]);
  solver.AddLinearConstraint(level, lb, ub, c3::STATE);
  const VectorXd step = VectorXd::Constant(20, options_.command_step);
  solver.AddLinearConstraint(MatrixXd::Identity(20, 20),
                             (lower_ - q.head(20)).cwiseMax(-step),
                             (upper_ - q.head(20)).cwiseMin(step), c3::INPUT);
  const int stride = options_.stewart_trinkle
                         ? (options_.friction_directions + 2)
                         : 4;
  const int finger_forces =
      std::min(m, 5 * options_.contacts_per_finger * stride);
  VectorXd force_ub = VectorXd::Constant(m, 20.);
  force_ub.head(finger_forces).setConstant(2.);
  solver.AddLinearConstraint(contact_scale * MatrixXd::Identity(m, m), VectorXd::Zero(m),
                             force_ub, c3::FORCE);
  // The split projection cannot guarantee nonnegative eta after a finite
  // number of ADMM iterations. Keep that necessary condition in every QP.
  MatrixXd slack = MatrixXd::Zero(m, z + n);
  slack.block(0, n + m + u, m, m) = contact_scale * MatrixXd::Identity(m, m);
  solver.AddStageLinearConstraint(slack, VectorXd::Zero(m),
                                  VectorXd::Constant(m, 1e4));
  // Include the terminal state, which C3's legacy STATE helper omits.
  MatrixXd next_joint = MatrixXd::Zero(20, z + n);
  next_joint.block(0, z, 20, 20).setIdentity();
  solver.AddStageLinearConstraint(next_joint, lower_ - q.head(20),
                                  upper_ - q.head(20));
  MatrixXd next_level = MatrixXd::Zero(3, z + n);
  next_level.rightCols(n) = level;
  solver.AddStageLinearConstraint(next_level, lb, ub);
  const auto& support_polygon = settings_.geometry.palm_support_polygon;
  MatrixXd support = MatrixXd::Zero(support_polygon.size(), z + n);
  VectorXd support_lb(support_polygon.size());
  for (int i = 0; i < static_cast<int>(support_polygon.size()); ++i) {
    const Eigen::Vector2d edge = support_polygon[(i + 1) % support_polygon.size()] - support_polygon[i];
    const Eigen::Vector2d inward(-edge.y(), edge.x());
    const auto normal = inward.normalized().eval();
    support.block<1, 2>(i, z + 24) = normal.transpose() / 100.;
    const double margin = normal.dot(q.segment<2>(24) - support_polygon[i]);
    support_lb[i] = std::min(.005, margin) - margin;
  }
  solver.AddStageLinearConstraint(support, support_lb,
                                  VectorXd::Constant(support_lb.size(), 1e4));
  MatrixXd nonpenetration = MatrixXd::Zero(gaps_.size(), z + n);
  nonpenetration.rightCols(n) = normal_gap_jacobian_;
  solver.AddStageLinearConstraint(
      nonpenetration, -gaps_ - VectorXd::Constant(gaps_.size(), options_.contact_tolerance),
      VectorXd::Constant(gaps_.size(), 1e4));
  solver.Solve(VectorXd::Zero(27));
  auto xs = solver.GetStateSolution(), us = solver.GetInputSolution(),
       lambdas = solver.GetForceSolution();
  if (audit_enabled_) {
    audit_.admm_x.resize(n, options_.horizon);
    audit_.admm_lambda.resize(m, options_.horizon);
    audit_.admm_eta.resize(m, options_.horizon);
    for (int k = 0; k < options_.horizon; ++k) {
      audit_.admm_x.col(k) = lcs.A()[k] * xs[k] + lcs.B()[k] * us[k] +
                            lcs.D()[k] * lambdas[k] + lcs.d()[k];
      audit_.admm_lambda.col(k) = lambdas[k];
      audit_.admm_eta.col(k) = lcs.E()[k] * xs[k] + lcs.H()[k] * us[k] +
                              lcs.F()[k] * lambdas[k] + lcs.c()[k];
    }
  }
  polished_ = false;
  if (options_.polish) {
    // C3 supplies contact modes. Enforce those modes in a final convex solve
    // so residual contact forces cannot rotate a separated object.
    const auto projected_modes = solver.GetDualDeltaSolution();
    // A finite ADMM projection need not describe a feasible contact sequence.
    // If its fixed-mode QP fails, repair the modes using an independently
    // feasible LCP rollout of the proposed commands (then a holding rollout).
    // The resulting QP still optimizes C3's inputs and tracking objective.
    for (int mode_source = 0; mode_source < 3 && !polished_; ++mode_source) {
    const int kind = mode_source == 0 ? 1 : (mode_source == 1 ? 0 : 2);
    auto modes = projected_modes;
    if (kind > 0) {
      VectorXd rollout = VectorXd::Zero(n);
      bool valid = true;
      drake::solvers::MobyLcpSolver contact_solver;
      for (int k = 0; k < options_.horizon; ++k) {
        const VectorXd input = kind == 1 ? us[k] : input_anchor;
        const VectorXd b = lcs.E()[k] * rollout + lcs.H()[k] * input + lcs.c()[k];
        VectorXd force;
        bool solved = contact_solver.SolveLcpLemke(lcs.F()[k], b, &force);
        if (!solved)
          solved = contact_solver.SolveLcpLemkeRegularized(lcs.F()[k], b, &force);
        if (!solved || !force.allFinite()) { valid = false; break; }
        const VectorXd eta = lcs.F()[k] * force + b;
        if (force.minCoeff() < -1e-7 || eta.minCoeff() < -1e-7 ||
            force.cwiseProduct(eta).cwiseAbs().maxCoeff() > 1e-5) {
          valid = false;
          break;
        }
        modes[k].segment(n, m) = force;
        for (int j = 0; j < m; ++j)
          if (force[j] < 1e-6) modes[k][n + j] = 0;
        rollout = lcs.A()[k] * rollout + lcs.B()[k] * input +
                   lcs.D()[k] * force + lcs.d()[k];
      }
      if (!valid) continue;
    }
    drake::solvers::MathematicalProgram prog;
    const auto x = prog.NewContinuousVariables(n, options_.horizon + 1, "x");
    const auto input = prog.NewContinuousVariables(u, options_.horizon, "u");
    const auto lambda =
        prog.NewContinuousVariables(m, options_.horizon, "lambda");
    const auto eta = prog.NewContinuousVariables(m, options_.horizon, "eta");
    prog.AddBoundingBoxConstraint(VectorXd::Zero(n), VectorXd::Zero(n),
                                  x.col(0));
    for (int k = 0; k < options_.horizon; ++k) {
      prog.AddLinearEqualityConstraint(
          x.col(k + 1) - lcs.A()[k] * x.col(k) - lcs.B()[k] * input.col(k) -
              lcs.D()[k] * lambda.col(k) - lcs.d()[k],
          VectorXd::Zero(n));
      prog.AddLinearEqualityConstraint(
          eta.col(k) - lcs.E()[k] * x.col(k) - lcs.H()[k] * input.col(k) -
              lcs.F()[k] * lambda.col(k) - lcs.c()[k],
          VectorXd::Zero(m));
      prog.AddBoundingBoxConstraint(VectorXd::Zero(m), force_ub,
                                    lambda.col(k));
      prog.AddBoundingBoxConstraint(VectorXd::Zero(m),
                                    VectorXd::Constant(m, 1e4), eta.col(k));
      for (int j = 0; j < m; ++j) {
        if (modes[k][n + j] > 0)
          prog.AddBoundingBoxConstraint(0., 0., eta(j, k));
        else
          prog.AddBoundingBoxConstraint(0., 0., lambda(j, k));
      }
      prog.AddBoundingBoxConstraint((lower_ - q.head(20)).cwiseMax(-step),
                                    (upper_ - q.head(20)).cwiseMin(step),
                                    input.col(k));
      prog.AddBoundingBoxConstraint(lower_ - q.head(20), upper_ - q.head(20),
                                    x.col(k + 1).head(20));
      prog.AddLinearConstraint(level, lb, ub, x.col(k + 1));
      prog.AddLinearConstraint(support.rightCols(n), support_lb,
                                VectorXd::Constant(support_lb.size(), 1e4), x.col(k + 1));
      prog.AddLinearConstraint(
          normal_gap_jacobian_, -gaps_ - VectorXd::Constant(gaps_.size(), options_.contact_tolerance),
          VectorXd::Constant(gaps_.size(), 1e4), x.col(k + 1));
      prog.AddQuadraticErrorCost(Qs[k + 1], desired, x.col(k + 1));
      if (options_.input_difference_cost && k > 0) {
        MatrixXd rate(2 * u, 2 * u);
        rate << R, -R, -R, R;
        prog.AddQuadraticCost(2 * rate, VectorXd::Zero(2 * u),
                              {input.col(k), input.col(k - 1)});
      } else if (options_.input_difference_cost) {
        prog.AddQuadraticErrorCost(R, input_anchor, input.col(k));
      } else {
        prog.AddQuadraticCost(2 * R, VectorXd::Zero(u), input.col(k));
      }
    }
    prog.SetSolverOptions(osqp);
    drake::solvers::OsqpSolver qp;
    auto result = qp.Solve(prog);
    if (result.is_success()) {
      polished_ = true;
      for (int k = 0; k < options_.horizon; ++k) {
        xs[k] = result.GetSolution(x.col(k));
        us[k] = result.GetSolution(input.col(k));
        lambdas[k] = result.GetSolution(lambda.col(k));
      }
    }
    }
  }
  held_ = options_.polish && !polished_;
  if (held_) {
    // Never execute the relaxed proposal after all feasible-mode solves fail.
    // Preserve the last spring preload, and expose the holding rollout and
    // rejection explicitly in diagnostics instead of calling it convergence.
    const VectorXd hold = previous_command_ - q.head(20);
    VectorXd rollout = VectorXd::Zero(n);
    drake::solvers::MobyLcpSolver contact_solver;
    for (int k = 0; k < options_.horizon; ++k) {
      xs[k] = rollout;
      us[k] = hold;
      const VectorXd b = lcs.E()[k] * rollout + lcs.H()[k] * hold + lcs.c()[k];
      bool solved = contact_solver.SolveLcpLemke(lcs.F()[k], b, &lambdas[k]);
      if (!solved)
        solved = contact_solver.SolveLcpLemkeRegularized(lcs.F()[k], b, &lambdas[k]);
      if (solved && lambdas[k].allFinite()) {
        const VectorXd eta = lcs.F()[k] * lambdas[k] + b;
        solved = lambdas[k].minCoeff() >= -1e-7 && eta.minCoeff() >= -1e-7 &&
                 lambdas[k].cwiseProduct(eta).cwiseAbs().maxCoeff() <= 1e-5;
      }
      if (!solved || !lambdas[k].allFinite())
        lambdas[k] = VectorXd::Constant(m, std::numeric_limits<double>::quiet_NaN());
      rollout = lcs.A()[k] * rollout + lcs.B()[k] * hold +
                 lcs.D()[k] * lambdas[k] + lcs.d()[k];
      if (!rollout.allFinite()) {
        for (int j = k + 1; j < options_.horizon; ++j) {
          xs[j] = rollout;
          us[j] = hold;
          lambdas[j] = lambdas[k];
        }
        break;
      }
    }
  }
  predictions_.resize(27, options_.horizon);
  commands_.resize(20, options_.horizon);
  residual_ = 0;
  forces_ = lambdas[0];
  for (int k = 0; k < options_.horizon; ++k) {
    predictions_.col(k) = q + scale_.cwiseInverse().asDiagonal() * xs[k];
    commands_.col(k) = q.head(20) + us[k];
    const VectorXd eta = lcs.E()[k] * xs[k] + lcs.F()[k] * lambdas[k] +
                         lcs.H()[k] * us[k] + lcs.c()[k];
    residual_ =
        std::max(residual_, lambdas[k].cwiseProduct(eta).cwiseAbs().maxCoeff());
    if (!lambdas[k].allFinite() || !eta.allFinite())
      residual_ = std::numeric_limits<double>::infinity();
  }
  DRAKE_THROW_UNLESS(commands_.allFinite());
  if (audit_enabled_) {
    audit_.nominal = q;
    audit_.contact_scale = contact_scale;
    audit_.held = held_;
    audit_.desired = desired;
    audit_.input_anchor = input_anchor;
    audit_.lcs = std::make_unique<c3::LCS>(lcs);
    audit_.x.resize(n, options_.horizon + 1);
    audit_.u.resize(u, options_.horizon);
    audit_.lambda.resize(m, options_.horizon);
    audit_.eta.resize(m, options_.horizon);
    const auto projection = solver.GetDualDeltaSolution();
    const auto dual = solver.GetDualWSolution();
    audit_.projection.resize(z, options_.horizon);
    audit_.dual.resize(z, options_.horizon);
    for (int k = 0; k < options_.horizon; ++k) {
      audit_.x.col(k) = xs[k];
      audit_.u.col(k) = us[k];
      audit_.lambda.col(k) = lambdas[k];
      audit_.eta.col(k) = lcs.E()[k] * xs[k] + lcs.F()[k] * lambdas[k] +
                          lcs.H()[k] * us[k] + lcs.c()[k];
      audit_.projection.col(k) = projection[k];
      audit_.dual.col(k) = dual[k];
      // C3 returns physical lambda, but its ADMM delta/w stay scaled.
      audit_.projection.col(k).segment(n, m) *= contact_scale;
      audit_.projection.col(k).tail(m) *= contact_scale;
      audit_.dual.col(k).segment(n, m) *= contact_scale;
      audit_.dual.col(k).tail(m) *= contact_scale;
    }
    const int last = options_.horizon - 1;
    audit_.x.col(last + 1) = lcs.A()[last] * xs[last] +
        lcs.B()[last] * us[last] + lcs.D()[last] * lambdas[last] + lcs.d()[last];
  }
  previous_command_ = commands_.col(0).cwiseMax(lower_).cwiseMin(upper_);
  return previous_command_;
}

VectorXd WujiReducedModel::Servo(const VectorXd& q, const VectorXd& v,
                                 const VectorXd& command, double servo_dt) {
  return ImplicitJointServo(
      *plant_, pc_, q, v, command, VectorXd::Constant(20, options_.stiffness),
      servo_dt, options_.servo_speed_fraction, options_.servo_damping_ratio);
}
}  // namespace dairlib::wuji
