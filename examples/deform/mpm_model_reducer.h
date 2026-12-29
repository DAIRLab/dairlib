#pragma once

#include <string>
#include <vector>

#include "dairlib/lcmt_elastoplastic_network.hpp"
#include "dairlib/lcmt_material_points.hpp"
#include "dairlib/lcmt_tetrahedra.hpp"
#include "examples/deform/depth_observation.h"
#include "examples/deform/ninth_vertex.h"
#include "examples/deform/parameter_headers/reduced_model_params.h"

#include "drake/multibody/plant/multibody_plant.h"

#include "drake/systems/framework/leaf_system.h"
#include "drake/systems/lcm/lcm_interface_system.h"

namespace dairlib {
namespace systems {

/// Converts MPM points to LCM type lcmt_tetrahedra.
class MpmPointsToTetrahedra : public drake::systems::LeafSystem<double> {
 public:
  MpmPointsToTetrahedra(ReducedModelParams reduction_params);

  const drake::systems::InputPort<double>& get_input_port_lcmt_material_points()
      const {
    return this->get_input_port(lcmt_material_points_input_port_);
  }
  const drake::systems::OutputPort<double>& get_output_port_lcmt_tetrahedra()
      const {
    return this->get_output_port(lcmt_tetrahedra_output_port_);
  }

 private:
  void OutputTetrahedraLcm(const drake::systems::Context<double>& context,
                           dairlib::lcmt_tetrahedra* output) const;
  std::pair<Eigen::Matrix3Xd, Eigen::Matrix4Xi>
  ComputeTetrahedraFromSupportFunction(
      const Eigen::Matrix3Xd& mpm_points) const;
  /// The (soft) support point of the particles in this direction.
  Eigen::Vector3d SupportPoint(const Eigen::Matrix3Xd& mpm_points,
                               const Eigen::Vector3d& direction) const;

  const ReducedModelTypes reduction_type_;
  const int n_support_directions_;
  const Eigen::Matrix3Xd support_directions_;
  const double support_softness_;  // [m]; <= 0: plain argmax
  const double support_min_gap_;   // [m]; <= 0: nodes may coincide (T-093)
  const int n_fixed_tetrahedra_;
  const Eigen::Matrix4Xi fixed_tetrahedra_;

  drake::systems::InputPortIndex lcmt_material_points_input_port_;
  drake::systems::OutputPortIndex lcmt_tetrahedra_output_port_;
};

/// Converts tetrahedra representing an approximately volumetrically homogeneous
/// solid to LCM type lcmt_elastoplastic_network.
class TetrahedraToElastoPlasticNetwork
    : public drake::systems::LeafSystem<double> {
 public:
  TetrahedraToElastoPlasticNetwork(
      double youngs_modulus, double yield_stress, double mass,
      SpringConstantMethods spring_constant_method);

  const drake::systems::InputPort<double>& get_input_port_lcmt_tetrahedra()
      const {
    return this->get_input_port(lcmt_tetrahedra_input_port_);
  }
  const drake::systems::OutputPort<double>&
  get_output_port_lcmt_elastoplastic_network() const {
    return this->get_output_port(lcmt_elastoplastic_network_output_port_);
  }

 private:
  void OutputElastoPlasticNetworkLcm(
      const drake::systems::Context<double>& context,
      dairlib::lcmt_elastoplastic_network* output) const;

  const double youngs_modulus_;
  const double yield_stress_;
  const double mass_;
  const SpringConstantMethods spring_constant_method_;

  drake::systems::InputPortIndex lcmt_tetrahedra_input_port_;
  drake::systems::OutputPortIndex lcmt_elastoplastic_network_output_port_;
};

/// The MPM particle positions of an lcmt_material_points message, 3 x N.
Eigen::Matrix3Xd MaterialPointsToMatrix(
    const dairlib::lcmt_material_points& material_points);

/// T-006: adds the 9th node p (the dough point closest to the end effector) to
/// an 8-node elastoplastic network.  Output: the same network with p appended
/// as point 8, its 4 connections p - face corner appended after the existing
/// connections (so they are always the last 4), and p's mass appended to the
/// node masses.  Before the network is valid (no points yet) it passes the
/// input through unchanged.
class NinthVertexAugmenter : public drake::systems::LeafSystem<double> {
 public:
  NinthVertexAugmenter(const ReducedModelParams& reduction_params,
                       const drake::multibody::MultibodyPlant<double>&
                           franka_plant,
                       const std::string& end_effector_name);

  const drake::systems::InputPort<double>&
  get_input_port_lcmt_elastoplastic_network() const {
    return this->get_input_port(network_input_port_);
  }
  const drake::systems::InputPort<double>& get_input_port_lcmt_material_points()
      const {
    return this->get_input_port(material_points_input_port_);
  }
  /// The robot state (an OutputVector, as from RobotOutputReceiver).
  const drake::systems::InputPort<double>& get_input_port_franka_state() const {
    return this->get_input_port(franka_state_input_port_);
  }
  const drake::systems::OutputPort<double>&
  get_output_port_lcmt_elastoplastic_network() const {
    return this->get_output_port(network_output_port_);
  }

 private:
  void OutputNetwork(const drake::systems::Context<double>& context,
                     dairlib::lcmt_elastoplastic_network* output) const;

  const ReducedModelParams params_;
  const NinthVertexTopology topology_;
  const drake::multibody::MultibodyPlant<double>& franka_plant_;
  std::unique_ptr<drake::systems::Context<double>> franka_context_;
  const drake::multibody::Body<double>& end_effector_body_;

  drake::systems::InputPortIndex network_input_port_;
  drake::systems::InputPortIndex material_points_input_port_;
  drake::systems::InputPortIndex franka_state_input_port_;
  drake::systems::OutputPortIndex network_output_port_;
};

/// T-086: replaces the particles by what a depth camera would show
/// (DepthObservation), once per new particle message.
class DepthCamera : public drake::systems::LeafSystem<double> {
 public:
  DepthCamera(const ReducedModelParams& params,
              const drake::multibody::MultibodyPlant<double>& franka_plant,
              const std::string& end_effector_name);

  const drake::systems::InputPort<double>& get_input_port_lcmt_material_points()
      const {
    return this->get_input_port(material_points_input_port_);
  }
  const drake::systems::InputPort<double>& get_input_port_franka_state() const {
    return this->get_input_port(franka_state_input_port_);
  }

 private:
  void OutputPoints(const drake::systems::Context<double>& context,
                    dairlib::lcmt_material_points* output) const;

  const drake::multibody::MultibodyPlant<double>& franka_plant_;
  std::unique_ptr<drake::systems::Context<double>> franka_context_;
  const drake::multibody::Body<double>& end_effector_body_;
  // The last image and its message, kept here (not in the context), as the
  // controller keeps its plans: the diagram runs in one LCM-driven loop.
  mutable DepthObservation observation_;
  mutable dairlib::lcmt_material_points last_;

  drake::systems::InputPortIndex material_points_input_port_;
  drake::systems::InputPortIndex franka_state_input_port_;
};

}  // namespace systems
}  // namespace dairlib
