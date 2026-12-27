#include "examples/deform/depth_observation.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace dairlib {
namespace systems {

using Eigen::Matrix3Xd;
using Eigen::MatrixXd;
using Eigen::Vector3d;

DepthObservation::DepthObservation(const DepthObservationParams& params)
    : params_(params),
      heights_(MatrixXd::Zero(3 * params.columns_x, 3 * params.columns_y)),
      generator_(params.seed) {}

Matrix3Xd DepthObservation::Update(const Matrix3Xd& particles,
                                   const Vector3d& tool) {
  const auto& c = params_;
  const int nx = heights_.rows(), ny = heights_.cols();
  // Center of pixel i along one axis.
  const auto at = [&](double lo, int i) { return lo + (i + 0.5) * c.pixel; };
  // Calls f(i, j, squared distance) for the pixels within r of (x, y).
  const auto for_disc = [&](double x, double y, double r, const auto& f) {
    const auto range = [&](double v, double lo, int n) {
      return std::pair<int, int>(
          std::max(0, static_cast<int>(std::floor((v - r - lo) / c.pixel))),
          std::min(n - 1, static_cast<int>(std::floor((v + r - lo) / c.pixel))));
    };
    const auto [i0, i1] = range(x, c.x_min, nx);
    const auto [j0, j1] = range(y, c.y_min, ny);
    for (int i = i0; i <= i1; i++) {
      for (int j = j0; j <= j1; j++) {
        const double dx = at(c.x_min, i) - x, dy = at(c.y_min, j) - y;
        const double d2 = dx * dx + dy * dy;
        if (d2 <= r * r) f(i, j, d2);
      }
    }
  };

  MatrixXd image = MatrixXd::Zero(nx, ny);
  for (int k = 0; k < particles.cols(); k++) {
    const double z = particles(2, k) - c.table_height;
    for_disc(particles(0, k), particles(1, k), c.ball,
             [&](int i, int j, double d2) {
               image(i, j) = std::max(
                   image(i, j), z + std::sqrt(c.ball * c.ball - d2));
             });
  }
  std::normal_distribution<double> noise(0, 1);
  for (int j = 0; j < ny; j++) {
    for (int i = 0; i < nx; i++) {
      if (image(i, j) > 0) {
        image(i, j) =
            std::max(image(i, j) + c.noise * noise(generator_), 1e-4);
      }
    }
  }
  const double r = c.tool_radius;
  for_disc(tool(0), tool(1), r, [&](int i, int j, double d2) {
    const double under =
        std::max(tool(2) - c.table_height - std::sqrt(r * r - d2), 0.0);
    image(i, j) = std::min(heights_(i, j), under);
  });
  heights_ = image;

  // The columns can start at 3 x 3 places on the pixel grid.  Take the one whose
  // cloud best has the centroid and the volume of the image: columns at the edge
  // count as full or as empty, which can otherwise shift the cloud by 1-2 mm or
  // change its volume by 10-15%.
  double volume = 0;
  Eigen::Vector2d center(0, 0);
  for (int j = 0; j < ny; j++) {
    for (int i = 0; i < nx; i++) {
      volume += image(i, j);
      center += image(i, j) * Eigen::Vector2d(at(c.x_min, i), at(c.y_min, j));
    }
  }
  if (volume <= 0) return Matrix3Xd(3, 0);
  center /= volume;
  const double pixel_area = c.pixel * c.pixel;
  volume *= pixel_area;
  // An error of the volume, as a displacement of all edges of a square.
  const double edge = std::sqrt((image.array() > 0).count() * pixel_area) / 4;
  Matrix3Xd best(3, 0);
  double best_error = std::numeric_limits<double>::infinity();
  for (int i0 = 0; i0 < 3; i0++) {
    for (int j0 = 0; j0 < 3; j0++) {
      double filled = 0;
      const Matrix3Xd cloud = Fill(image, i0, j0, &filled);
      if (cloud.cols() == 0) continue;
      const double error =
          std::hypot((cloud.topRows<2>().rowwise().mean() - center).norm(),
                     edge * (filled / volume - 1));
      if (error < best_error) {
        best_error = error;
        best = cloud;
      }
    }
  }
  return best;
}

Matrix3Xd DepthObservation::Fill(const MatrixXd& image, int i0, int j0,
                                 double* volume) const {
  const auto& c = params_;
  const double width = 3 * c.pixel;
  std::vector<Vector3d> points;
  for (int i = i0; i + 3 <= image.rows(); i += 3) {
    for (int j = j0; j + 3 <= image.cols(); j += 3) {
      const auto block = image.block<3, 3>(i, j);
      const int full = (block.array() > 0).count();
      if (full < 5) continue;
      const double top = block.sum() / full;
      *volume += top * width * width;
      // Points stand at the middle of the pixels with material, not of the
      // column.
      double x = 0, y = 0;
      for (int a = 0; a < 3; a++) {
        for (int b = 0; b < 3; b++) {
          if (block(a, b) <= 0) continue;
          x += (c.x_min + (i + a + 0.5) * c.pixel) / full;
          y += (c.y_min + (j + b + 0.5) * c.pixel) / full;
        }
      }
      const int n = std::max(1, static_cast<int>(std::round(top / width)));
      for (int k = 0; k < n; k++) {
        points.emplace_back(x, y, c.table_height + top * (k + 0.5) / n);
      }
    }
  }
  Matrix3Xd cloud(3, points.size());
  for (size_t k = 0; k < points.size(); k++) cloud.col(k) = points[k];
  return cloud;
}

}  // namespace systems
}  // namespace dairlib
