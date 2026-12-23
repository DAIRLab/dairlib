#pragma once

#include <string>
#include <vector>

#include <Eigen/Dense>

namespace dairlib {

/// T-071: inference of the learned particle model of analysis/learned_model.py
/// (a graph network over the dough's particles).  It predicts how one stroke of
/// the EE moves every particle within one plan, relative to holding still.
/// The weights are written by `learned_model.py export`.
class ParticleNet {
 public:
  explicit ParticleNet(const std::string& path);

  /// The k nearest neighbors of every particle (k x N, itself excluded).
  Eigen::MatrixXi Neighbors(const Eigen::Matrix3Xd& particles) const;

  /// Displacements [m] of the particles (3 x N) for the reference path of the EE
  /// (3 x 6 knots, the first is its start) and the mean feedforward force [N].
  Eigen::Matrix3Xd Predict(const Eigen::Matrix3Xd& particles,
                           const Eigen::MatrixXi& neighbors,
                           const Eigen::Matrix3Xd& ee_path,
                           const Eigen::Vector3d& force) const;

 private:
  struct Linear {
    Eigen::MatrixXf W;
    Eigen::VectorXf b;
  };
  using Mlp = std::vector<Linear>;  // SiLU between the layers
  static Eigen::MatrixXf Apply(const Mlp& mlp, Eigen::MatrixXf x);

  int k_{0};
  Mlp enc_, dec_;
  std::vector<Mlp> edge_, node_;
};

}  // namespace dairlib
