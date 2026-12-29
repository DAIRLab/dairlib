#include "mpm_model_reducer.h"

#include <algorithm>
#include <cmath>
#include <iostream>

#include "common/eigen_utils.h"
#include "dairlib/lcmt_material_points.hpp"
#include "dairlib/lcmt_saved_traj.hpp"
#include "lcm/lcm_trajectory.h"
#include "systems/framework/output_vector.h"

namespace dairlib {
namespace systems {

using drake::systems::Context;
using Eigen::Matrix2Xi;
using Eigen::Matrix3Xd;
using Eigen::Matrix4d;
using Eigen::Matrix4Xi;
using Eigen::MatrixXd;
using Eigen::VectorXd;
using std::vector;

/// Converts MPM points to LCM type lcmt_tetrahedra.
MpmPointsToTetrahedra::MpmPointsToTetrahedra(
    ReducedModelParams reduction_params)
    : reduction_type_(reduction_params.reduction_type),
      n_support_directions_(reduction_params.support_directions.cols()),
      support_directions_(reduction_params.support_directions),
      support_softness_(reduction_params.support_softness.value_or(0.0)),
      support_min_gap_(reduction_params.support_min_gap.value_or(0.0)),
      n_fixed_tetrahedra_(reduction_params.tetrahedra.cols()),
      fixed_tetrahedra_(reduction_params.tetrahedra) {
  if (reduction_type_ != ReducedModelTypes::kSupportDirections) {
    throw std::runtime_error(
        "Only support direction reduction is currently implemented.");
  }

  this->set_name("MpmPointsToTetrahedra");

  lcmt_material_points_input_port_ =
      this->DeclareAbstractInputPort(
              "lcmt_material_points",
              drake::Value<dairlib::lcmt_material_points>{})
          .get_index();

  lcmt_tetrahedra_output_port_ =
      this->DeclareAbstractOutputPort(
              "lcmt_tetrahedra", dairlib::lcmt_tetrahedra(),
              &MpmPointsToTetrahedra::OutputTetrahedraLcm)
          .get_index();
}

void MpmPointsToTetrahedra::OutputTetrahedraLcm(
    const drake::systems::Context<double>& context,
    dairlib::lcmt_tetrahedra* output) const {
  // Evaluate input port to get the MPM contents.
  const auto& material_points_lcmt =
      this->EvalInputValue<dairlib::lcmt_material_points>(
          context, lcmt_material_points_input_port_);

  // Check if it's too early to output or if there are no points.
  Matrix3Xd reduced_points = Matrix3Xd::Zero(3, 0);
  Matrix4Xi tetrahedra = Matrix4Xi::Zero(4, 0);
  if ((material_points_lcmt->utime > 1e-3) &&
      (material_points_lcmt->num_points > 1)) {
    // Extract the MPM points.
    const Matrix3Xd points = MaterialPointsToMatrix(*material_points_lcmt);

    // From the MPM points and the reduction method, compute the reduced points.
    if (reduction_type_ == ReducedModelTypes::kSupportDirections) {
      std::pair<Matrix3Xd, Matrix4Xi> reduced_points_and_tetrahedra =
          ComputeTetrahedraFromSupportFunction(points);
      reduced_points = reduced_points_and_tetrahedra.first;
      tetrahedra = reduced_points_and_tetrahedra.second;
    }
  }

  // Prepare data for LCM publishing.
  int n_reduced_points = reduced_points.cols();
  int n_tetrahedra = tetrahedra.cols();
  vector<vector<float>> points_data(n_reduced_points, vector<float>(3, 0));
  for (int i = 0; i < n_reduced_points; i++) {
    for (int j = 0; j < 3; j++) {
      points_data[i][j] = reduced_points.col(i)(j);
    }
  }
  vector<vector<int>> tetrahedra_data(n_tetrahedra, vector<int>(4, 0));
  for (int i = 0; i < n_tetrahedra; i++) {
    for (int j = 0; j < 4; j++) {
      tetrahedra_data[i][j] = tetrahedra.col(i)(j);
    }
  }

  // Set the fields of the LCM message.
  output->utime = context.get_time() * 1e6;
  output->num_points = n_reduced_points;
  output->num_tetrahedra = n_tetrahedra;
  output->points = points_data;
  output->tetrahedra = tetrahedra_data;
}

Eigen::Vector3d MpmPointsToTetrahedra::SupportPoint(
    const Matrix3Xd& mpm_points, const Eigen::Vector3d& direction) const {
  VectorXd projections = direction.normalized().transpose() * mpm_points;
  Eigen::Index max_index;
  const double max_projection = projections.maxCoeff(&max_index);
  if (support_softness_ <= 0) return mpm_points.col(max_index);
  // Soft support point (T-028): continuous through ties.
  Eigen::Vector3d weighted_sum = Eigen::Vector3d::Zero();
  double weight_sum = 0;
  for (int j = 0; j < mpm_points.cols(); j++) {
    const double w =
        1.0 - (max_projection - projections(j)) / support_softness_;
    if (w > 0) {
      weighted_sum += w * mpm_points.col(j);
      weight_sum += w;
    }
  }
  return weighted_sum / weight_sum;
}

std::pair<Matrix3Xd, Matrix4Xi>
MpmPointsToTetrahedra::ComputeTetrahedraFromSupportFunction(
    const Matrix3Xd& mpm_points) const {
  // Compute the support point along each support direction.
  Matrix3Xd reduced_points = Matrix3Xd::Zero(3, n_support_directions_);
  for (int i = 0; i < n_support_directions_; i++) {
    reduced_points.col(i) = SupportPoint(mpm_points, support_directions_.col(i));
  }
  if (support_min_gap_ <= 0) return {reduced_points, fixed_tetrahedra_};

  // T-093: separate an upper and a lower node that nearly coincide.
  constexpr double kGrowth = 1.25, kMaxWeight = 8;
  for (int i = 0; i < n_support_directions_; i++) {
    for (int j = i + 1; j < n_support_directions_; j++) {
      Eigen::Vector3d up = support_directions_.col(i);
      Eigen::Vector3d down = support_directions_.col(j);
      if (up.head<2>() != down.head<2>() || up.z() != -down.z()) continue;
      for (double weight = kGrowth;
           weight < kMaxWeight &&
           (reduced_points.col(i) - reduced_points.col(j)).norm() <
               support_min_gap_;
           weight *= kGrowth) {
        const Eigen::Vector3d scale(1, 1, weight);
        reduced_points.col(i) = SupportPoint(mpm_points, up.cwiseProduct(scale));
        reduced_points.col(j) =
            SupportPoint(mpm_points, down.cwiseProduct(scale));
      }
    }
  }
  return {reduced_points, fixed_tetrahedra_};
}

/// Converts tetrahedra representing an approximately volumetrically homogeneous
/// solid to LCM type lcmt_elastoplastic_network.
TetrahedraToElastoPlasticNetwork::TetrahedraToElastoPlasticNetwork(
    double youngs_modulus, double yield_stress, double mass,
    SpringConstantMethods spring_constant_method)
    : youngs_modulus_(youngs_modulus),
      yield_stress_(yield_stress),
      mass_(mass),
      spring_constant_method_(spring_constant_method) {
  this->set_name("TetrahedraToElastoPlasticNetwork");

  lcmt_tetrahedra_input_port_ =
      this->DeclareAbstractInputPort("lcmt_tetrahedra",
                                     drake::Value<dairlib::lcmt_tetrahedra>{})
          .get_index();

  lcmt_elastoplastic_network_output_port_ =
      this->DeclareAbstractOutputPort(
              "lcmt_elastoplastic_network",
              dairlib::lcmt_elastoplastic_network(),
              &TetrahedraToElastoPlasticNetwork::OutputElastoPlasticNetworkLcm)
          .get_index();
}

void TetrahedraToElastoPlasticNetwork::OutputElastoPlasticNetworkLcm(
    const drake::systems::Context<double>& context,
    dairlib::lcmt_elastoplastic_network* output) const {
  // Evaluate input port to get the tetrahedra.
  const auto& tetrahedra_lcmt = this->EvalInputValue<dairlib::lcmt_tetrahedra>(
      context, lcmt_tetrahedra_input_port_);

  // Check if it's too early to output or if there are no points.
  int n_points = 0;
  int n_connections = 0;
  Matrix3Xd points = Matrix3Xd::Zero(3, n_points);
  std::map<std::pair<int, int>, std::pair<double, double>> ks_and_ls_map;
  VectorXd tributary_volume = VectorXd::Zero(0);
  if ((tetrahedra_lcmt->utime > 1e-3) && (tetrahedra_lcmt->num_points > 1)) {
    // Extract the vertices.
    n_points = tetrahedra_lcmt->num_points;
    points = Matrix3Xd::Zero(3, n_points);
    for (int point_i = 0; point_i < n_points; point_i++) {
      vector<float> point = tetrahedra_lcmt->points[point_i];
      for (int dim_i = 0; dim_i < 3; dim_i++) {
        points(dim_i, point_i) = point[dim_i];
      }
    }
    tributary_volume = VectorXd::Zero(n_points);

    // Compute volumes, edge lengths, and spring constant contributions for each
    // tetrahedron.
    int n_tetrahedra = tetrahedra_lcmt->num_tetrahedra;
    for (int tet_i = 0; tet_i < n_tetrahedra; tet_i++) {
      vector<int> tet = tetrahedra_lcmt->tetrahedra[tet_i];

      // Compute the volume of the tetrahedron.
      Matrix4d vertices_ones = Matrix4d::Ones();
      for (int i = 0; i < 4; i++) {
        vertices_ones.block<3, 1>(0, i) = points.col(tet[i]);
      }
      // With the [a, b, c, d] ordering of reduced_model_params.yaml, this
      // determinant is -6 times the signed volume (b-a).((c-a)x(d-a))/6, which
      // is positive unless the tetrahedron has inverted.
      const double signed_volume = -vertices_ones.determinant() / 6.0;
      if (signed_volume < 0) {
        static int n_inverted_warnings = 0;
        if (n_inverted_warnings++ < 20) {
          std::cerr << "Warning: reduced-model tetrahedron " << tet_i
                    << " is inverted (signed volume " << signed_volume
                    << " m^3) at t = " << context.get_time() << " s."
                    << std::endl;
        }
      }
      double volume = std::abs(signed_volume);

      // Lump this tetrahedron's mass contribution evenly across its 4 vertices,
      // using its current (state-dependent) volume, so each node's mass
      // reflects its tributary share of the live network.
      for (int i = 0; i < 4; i++) {
        tributary_volume(tet[i]) += volume / 4.0;
      }

      // For each edge in the tetrahedron, add a contribution to each
      // connection's spring constant.
      // A tetrahedron's contribution to an edge's spring constant is:
      // k_spring += (E * V) / L_spring^2            <-- van Gelder's approach
      // k_spring += 2*sqrt(2)/25 * E * l_equiv      <-- Lloyd et al.'s approach
      // ...where l_equiv = (12/sqrt(2) * V)^(1/3)
      for (int i = 0; i < 4; i++) {
        for (int j = i + 1; j < 4; j++) {
          double length = (points.col(tet[i]) - points.col(tet[j])).norm();
          double spring_coeff = 0;
          if (spring_constant_method_ == SpringConstantMethods::kVanGelder) {
            spring_coeff = youngs_modulus_ * volume / std::pow(length, 2);
          } else if (spring_constant_method_ ==
                     SpringConstantMethods::kLloydEtAl) {
            double l_equiv =
                std::pow(12.0 / std::sqrt(2.0) * volume, 1.0 / 3.0);
            spring_coeff =
                (2.0 * std::sqrt(2.0) / 25.0) * youngs_modulus_ * l_equiv;
          } else {
            throw std::runtime_error(
                "Unknown spring constant computation method.");
          }
          auto key = std::make_pair(std::min(tet[i], tet[j]),
                                    std::max(tet[i], tet[j]));
          if (ks_and_ls_map.find(key) == ks_and_ls_map.end()) {
            ks_and_ls_map[key] = std::make_pair(spring_coeff, length);
          } else {
            ks_and_ls_map[key].first += spring_coeff;
          }
        }
      }
    }
  }

  // Convert the connection graph to a list of connections, spring constants,
  // and yield forces.
  n_connections = ks_and_ls_map.size();
  vector<vector<int>> connections_data(n_connections, vector<int>(2, 0));
  vector<double> spring_constants = vector<double>(n_connections, 0.0);
  vector<double> yield_forces = vector<double>(n_connections, 0.0);
  int conn_i = 0;
  for (const auto& connections_ks_ls : ks_and_ls_map) {
    connections_data[conn_i][0] = connections_ks_ls.first.first;
    connections_data[conn_i][1] = connections_ks_ls.first.second;
    spring_constants[conn_i] = connections_ks_ls.second.first;
    // Yield stress and Young's modulus are related by:
    // yield_stress = youngs_modulus * yield_strain
    // ... where yield_strain is given by:
    // yield_strain = dl_yield / l
    // ... and in the spring network, we have:
    // f_yield = k_spring * dl_yield
    // Therefore:
    // f_yield = k_spring * l * yield_stress / youngs_modulus
    yield_forces[conn_i] = connections_ks_ls.second.first *
                           connections_ks_ls.second.second * yield_stress_ /
                           youngs_modulus_;
    conn_i++;
  }

  // Convert the Eigen matrices to vectors.
  vector<vector<float>> points_data(n_points, vector<float>(3, 0));
  for (int i = 0; i < n_points; i++) {
    for (int j = 0; j < 3; j++) {
      points_data[i][j] = points.col(i)(j);
    }
  }

  // Distribute the total mass across nodes in proportion to each node's
  // tributary volume in the live network.
  vector<double> node_masses(n_points, 0.0);
  if (n_points > 0) {
    VectorXd node_masses_vec =
        mass_ * tributary_volume / tributary_volume.sum();
    for (int i = 0; i < n_points; i++) {
      node_masses[i] = node_masses_vec(i);
    }
  }

  // Set the fields of the LCM message.
  output->utime = context.get_time() * 1e6;
  output->num_points = n_points;
  output->num_connections = n_connections;
  output->points = points_data;
  output->connections = connections_data;
  output->spring_constants = spring_constants;
  output->yield_forces = yield_forces;
  output->total_mass = mass_;
  output->node_masses = node_masses;
}

Matrix3Xd MaterialPointsToMatrix(
    const dairlib::lcmt_material_points& material_points) {
  const int n_points = material_points.num_points;
  Matrix3Xd points = Matrix3Xd::Zero(3, n_points);
  for (int point_i = 0; point_i < n_points; point_i++) {
    const vector<float>& point = material_points.points[point_i];
    for (int dim_i = 0; dim_i < 3; dim_i++) {
      points(dim_i, point_i) = point[dim_i];
    }
  }
  return points;
}

NinthVertexAugmenter::NinthVertexAugmenter(
    const ReducedModelParams& reduction_params,
    const drake::multibody::MultibodyPlant<double>& franka_plant,
    const std::string& end_effector_name)
    : params_(reduction_params),
      topology_(NinthVertexTopology::FromTetrahedra(
          reduction_params.support_directions, reduction_params.tetrahedra)),
      franka_plant_(franka_plant),
      franka_context_(franka_plant.CreateDefaultContext()),
      end_effector_body_(franka_plant.GetBodyByName(end_effector_name)) {
  this->set_name("NinthVertexAugmenter");
  network_input_port_ =
      this->DeclareAbstractInputPort(
              "lcmt_elastoplastic_network",
              drake::Value<dairlib::lcmt_elastoplastic_network>{})
          .get_index();
  material_points_input_port_ =
      this->DeclareAbstractInputPort(
              "lcmt_material_points",
              drake::Value<dairlib::lcmt_material_points>{})
          .get_index();
  franka_state_input_port_ =
      this->DeclareVectorInputPort(
              "x_franka",
              OutputVector<double>(franka_plant.num_positions(),
                                   franka_plant.num_velocities(),
                                   franka_plant.num_actuators()))
          .get_index();
  network_output_port_ =
      this->DeclareAbstractOutputPort(
              "lcmt_elastoplastic_network",
              dairlib::lcmt_elastoplastic_network(),
              &NinthVertexAugmenter::OutputNetwork)
          .get_index();
}

void NinthVertexAugmenter::OutputNetwork(
    const Context<double>& context,
    dairlib::lcmt_elastoplastic_network* output) const {
  const auto& network = this->EvalInputValue<dairlib::lcmt_elastoplastic_network>(
      context, network_input_port_);
  *output = *network;
  const int n_hex = params_.support_directions.cols();
  if (network->num_points != n_hex) return;  // not valid yet

  const auto& material_points =
      this->EvalInputValue<dairlib::lcmt_material_points>(
          context, material_points_input_port_);
  if (material_points->num_points < 1) return;
  const Matrix3Xd particles = MaterialPointsToMatrix(*material_points);

  // End-effector position, as FrankaKinematics computes it.
  const OutputVector<double>* franka_output =
      (OutputVector<double>*)this->EvalVectorInput(context,
                                                   franka_state_input_port_);
  franka_plant_.SetPositions(franka_context_.get(),
                             franka_output->GetPositions());
  const Eigen::Vector3d ee_position =
      franka_plant_.EvalBodyPoseInWorld(*franka_context_, end_effector_body_)
          .translation();

  Matrix3Xd nodes(3, n_hex);
  for (int i = 0; i < n_hex; i++) {
    for (int j = 0; j < 3; j++) nodes(j, i) = network->points[i][j];
  }
  const NinthVertexAttachment attachment =
      AttachNinthVertex(topology_, nodes, particles, ee_position,
                        params_.ninth_vertex_softness.value_or(0),
                        params_.tool());
  NinthVertexConnections connections = NinthVertexDynamics(
      attachment, nodes, params_.youngs_modulus, params_.yield_stress,
      params_.density, params_.ninth_vertex_min_volume,
      params_.ninth_vertex_min_mass, params_.spring_constant_method);
  if (params_.ninth_vertex_dent_yield.value_or(0) > 0) {
    ApplyNinthVertexDentJoints(
        attachment, nodes, params_.ninth_vertex_dent_yield.value(),
        params_.youngs_modulus, params_.yield_stress,
        std::cbrt(params_.ninth_vertex_min_volume), &connections);
  }

  output->num_points = n_hex + 1;
  output->points.push_back({static_cast<float>(attachment.p(0)),
                            static_cast<float>(attachment.p(1)),
                            static_cast<float>(attachment.p(2))});
  for (int k = 0; k < 4; k++) {
    output->connections.push_back({connections.nodes[k], n_hex});
    output->spring_constants.push_back(connections.spring_constants[k]);
    output->yield_forces.push_back(connections.yield_forces[k]);
  }
  output->num_connections = output->connections.size();
  output->node_masses.push_back(connections.mass);
  output->total_mass += connections.mass;
}

DepthCamera::DepthCamera(
    const ReducedModelParams& params,
    const drake::multibody::MultibodyPlant<double>& franka_plant,
    const std::string& end_effector_name)
    : franka_plant_(franka_plant),
      franka_context_(franka_plant.CreateDefaultContext()),
      end_effector_body_(franka_plant.GetBodyByName(end_effector_name)),
      observation_([&params]() {
        DepthObservationParams p;
        p.noise = params.depth_camera_noise.value();
        DRAKE_THROW_UNLESS(params.tool().is_sphere());
        p.tool_radius = params.tip_radius();
        return p;
      }()) {
  this->set_name("DepthCamera");
  last_.utime = -1;
  last_.num_points = 0;
  material_points_input_port_ =
      this->DeclareAbstractInputPort(
              "lcmt_material_points",
              drake::Value<dairlib::lcmt_material_points>{})
          .get_index();
  franka_state_input_port_ =
      this->DeclareVectorInputPort(
              "x_franka",
              OutputVector<double>(franka_plant.num_positions(),
                                   franka_plant.num_velocities(),
                                   franka_plant.num_actuators()))
          .get_index();
  this->DeclareAbstractOutputPort("lcmt_material_points",
                                  dairlib::lcmt_material_points(),
                                  &DepthCamera::OutputPoints);
}

void DepthCamera::OutputPoints(const Context<double>& context,
                               dairlib::lcmt_material_points* output) const {
  const auto& points = this->EvalInputValue<dairlib::lcmt_material_points>(
      context, material_points_input_port_);
  if (points->num_points < 1) {  // nothing received yet
    *output = *points;
    return;
  }
  if (points->utime != last_.utime) {
    const OutputVector<double>* franka_output =
        (OutputVector<double>*)this->EvalVectorInput(context,
                                                     franka_state_input_port_);
    franka_plant_.SetPositions(franka_context_.get(),
                               franka_output->GetPositions());
    const Eigen::Vector3d tool =
        franka_plant_.EvalBodyPoseInWorld(*franka_context_, end_effector_body_)
            .translation();
    const Matrix3Xd cloud =
        observation_.Update(MaterialPointsToMatrix(*points), tool);
    last_.utime = points->utime;
    last_.num_points = cloud.cols();
    last_.points.assign(cloud.cols(), std::vector<float>(3));
    for (int i = 0; i < cloud.cols(); i++) {
      for (int j = 0; j < 3; j++) last_.points[i][j] = cloud(j, i);
    }
  }
  *output = last_;
}

}  // namespace systems
}  // namespace dairlib
