// T-071: runs ParticleNet on the cases written by `learned_model.py check` and
// writes its predictions, to compare with PyTorch.
// Usage: particle_net_check <weights> <cases> <out>
// Cases: int32 N, B; float64 particles (3 N); then per case the path (18) and
// force (3).  Output: float64 displacements (3 N) per case.
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iostream>

#include "examples/deform/particle_net.h"

int main(int argc, char** argv) {
  if (argc != 4) return 1;
  const dairlib::ParticleNet net(argv[1]);
  std::ifstream in(argv[2], std::ios::binary);
  std::ofstream out(argv[3], std::ios::binary);
  int32_t n, b;
  in.read(reinterpret_cast<char*>(&n), 4);
  in.read(reinterpret_cast<char*>(&b), 4);
  Eigen::Matrix3Xd P(3, n), X(3, 6);
  Eigen::Vector3d F;
  in.read(reinterpret_cast<char*>(P.data()), 24L * n);
  const Eigen::MatrixXi neighbors = net.Neighbors(P);
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < b; i++) {
    in.read(reinterpret_cast<char*>(X.data()), 8 * 18);
    in.read(reinterpret_cast<char*>(F.data()), 8 * 3);
    if (!in) return 2;
    const Eigen::Matrix3Xd u = net.Predict(P, neighbors, X, F);
    out.write(reinterpret_cast<const char*>(u.data()), 24L * n);
  }
  std::cout << std::chrono::duration<double, std::milli>(
                   std::chrono::steady_clock::now() - start).count() / b
            << " ms per stroke" << std::endl;
}
