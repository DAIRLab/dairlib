#include "examples/deform/particle_net.h"

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <numeric>
#include <stdexcept>

namespace dairlib {

using Eigen::Matrix3Xd;
using Eigen::MatrixXf;
using Eigen::MatrixXi;
using Eigen::Vector3d;

namespace {
constexpr double kEERadius = 0.0195;  // R_EE of learned_model.py
constexpr int kNumKnots = 6;

int32_t ReadInt(std::ifstream* f) {
  int32_t v;
  if (!f->read(reinterpret_cast<char*>(&v), 4)) {
    throw std::runtime_error("ParticleNet: file too short");
  }
  return v;
}
}  // namespace

// File: int32 k, layers; then the MLPs enc, edge 0.., node 0.., dec.  An MLP:
// int32 number of linear layers; each int32 rows, cols, then rows x cols float32
// weights (row by row) and rows float32 biases.
ParticleNet::ParticleNet(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  if (!f) throw std::runtime_error("ParticleNet: cannot open " + path);
  k_ = ReadInt(&f);
  const int layers = ReadInt(&f);
  const auto read_mlp = [&]() {
    Mlp mlp(ReadInt(&f));
    for (Linear& l : mlp) {
      const int rows = ReadInt(&f);
      const int cols = ReadInt(&f);
      Eigen::Matrix<float, -1, -1, Eigen::RowMajor> W(rows, cols);
      l.b.resize(rows);
      if (!f.read(reinterpret_cast<char*>(W.data()), 4L * rows * cols) ||
          !f.read(reinterpret_cast<char*>(l.b.data()), 4L * rows)) {
        throw std::runtime_error("ParticleNet: file too short");
      }
      l.W = W;
    }
    return mlp;
  };
  enc_ = read_mlp();
  for (int i = 0; i < layers; i++) edge_.push_back(read_mlp());
  for (int i = 0; i < layers; i++) node_.push_back(read_mlp());
  dec_ = read_mlp();
}

MatrixXf ParticleNet::Apply(const Mlp& mlp, MatrixXf x) {
  for (size_t i = 0; i < mlp.size(); i++) {
    MatrixXf y = (mlp[i].W * x).colwise() + mlp[i].b;
    if (i + 1 < mlp.size()) {
      y.array() /= 1.0f + (-y.array()).exp();
    }
    x = std::move(y);
  }
  return x;
}

MatrixXi ParticleNet::Neighbors(const Matrix3Xd& particles) const {
  const int n = particles.cols();
  if (n <= k_) throw std::runtime_error("ParticleNet: too few particles");
  MatrixXi out(k_, n);
  std::vector<int> order(n);
  for (int i = 0; i < n; i++) {
    Eigen::VectorXd d =
        (particles.colwise() - particles.col(i)).colwise().squaredNorm();
    d(i) = -1;  // first, then dropped
    std::iota(order.begin(), order.end(), 0);
    std::partial_sort(order.begin(), order.begin() + k_ + 1, order.end(),
                      [&](int a, int b) { return d(a) < d(b); });
    for (int j = 0; j < k_; j++) out(j, i) = order[j + 1];
  }
  return out;
}

Matrix3Xd ParticleNet::Predict(const Matrix3Xd& particles,
                               const MatrixXi& neighbors,
                               const Matrix3Xd& ee_path,
                               const Vector3d& force) const {
  if (ee_path.cols() != kNumKnots) {
    throw std::runtime_error("ParticleNet: trained for plans of 5 steps");
  }
  const int n = particles.cols();
  const int k = neighbors.rows();
  // Particle features: height, and offset from and distance to every knot.
  MatrixXf x(1 + 4 * kNumKnots + 6, n);
  x.row(0) = ((particles.row(2).array() - particles.row(2).minCoeff()) /
              kEERadius).cast<float>();
  Eigen::RowVectorXf reach = Eigen::RowVectorXf::Constant(n, 1e9f);
  for (int t = 0; t < kNumKnots; t++) {
    const MatrixXf d =
        ((particles.colwise() - ee_path.col(t)) / kEERadius).cast<float>();
    const Eigen::RowVectorXf r = d.colwise().norm();
    x.middleRows(1 + 4 * t, 3) = d;
    x.row(4 + 4 * t) = r.array() - 1.0f;
    reach = reach.cwiseMin(r);
  }
  Eigen::VectorXf stroke(6);
  stroke << ((ee_path.col(kNumKnots - 1) - ee_path.col(0)) / 0.01).cast<float>(),
      force.cast<float>();
  x.bottomRows(6) = stroke.replicate(1, n);
  // Weights of the particles near the tool.
  Eigen::VectorXf touch =
      (-4.0f * (reach.array() - reach.minCoeff())).exp().transpose();
  touch /= touch.sum();
  // Edge features: offset to the neighbor.
  MatrixXf e(4, n * k);
  for (int i = 0; i < n; i++) {
    for (int j = 0; j < k; j++) {
      const Eigen::Vector3f d =
          ((particles.col(neighbors(j, i)) - particles.col(i)) / 0.01)
              .cast<float>();
      e.col(i * k + j) << d, d.norm();
    }
  }
  MatrixXf h = Apply(enc_, x);
  const int m = h.rows();
  MatrixXf edge_in(2 * m + 4, n * k), node_in(4 * m, n);
  edge_in.bottomRows(4) = e;
  for (size_t l = 0; l < edge_.size(); l++) {
    for (int i = 0; i < n; i++) {
      for (int j = 0; j < k; j++) {
        edge_in.col(i * k + j).head(m) = h.col(i);
        edge_in.col(i * k + j).segment(m, m) = h.col(neighbors(j, i));
      }
    }
    const MatrixXf message = Apply(edge_[l], edge_in);
    node_in.topRows(m) = h;
    for (int i = 0; i < n; i++) {
      node_in.col(i).segment(m, m) =
          message.middleCols(i * k, k).rowwise().mean();
    }
    node_in.middleRows(2 * m, m) = h.rowwise().mean().replicate(1, n);
    node_in.bottomRows(m) = (h * touch).replicate(1, n);
    h += Apply(node_[l], node_in);
  }
  return 1e-3 * Apply(dec_, h).cast<double>();  // the network predicts mm
}

}  // namespace dairlib
