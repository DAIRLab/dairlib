#pragma once

#include <random>

#include <Eigen/Dense>

namespace dairlib {
namespace systems {

/// T-086: what cameras above the table would see of the dough, as a filled
/// cloud that the planner can use in place of the simulator's particles.
///
/// Camera: the height of the surface on a grid of `pixel`, taken as the top of
/// balls of radius `ball` around the particles, plus Gaussian `noise` per pixel.
/// Pixels under the spherical tool are hidden: they keep the height seen last,
/// cut off at the sphere.
/// Reconstruction: columns of 3 x 3 pixels, at least 5 of them with material,
/// are filled from the table to their mean height, with points about one
/// column width apart (the spacing of the simulator's particles).  The columns
/// are placed so that the cloud has the centroid and volume of the image.  Undercuts
/// and the volume of the dough are not known to it.
struct DepthObservationParams {
  double noise{0};         // [m]
  double tool_radius{0.0195};  // [m]
  double table_height{0.10};   // [m], world frame
  double ball{0.0045};     // [m]: the columns then hold 220-230 cm^3 (216 true)
  double pixel{0.00245};   // [m]
  double x_min{0.25}, y_min{-0.2};  // [m], corner of the seen area
  int columns_x{85}, columns_y{130};
  int seed{0};             // of the noise
};

class DepthObservation {
 public:
  explicit DepthObservation(const DepthObservationParams& params);

  /// The filled cloud after a new image.  Not const: it remembers the image.
  Eigen::Matrix3Xd Update(const Eigen::Matrix3Xd& particles,
                          const Eigen::Vector3d& tool);

  /// Heights above the table seen last, one entry per pixel (x by y).
  const Eigen::MatrixXd& heights() const { return heights_; }

 private:
  /// The columns that start at pixel (i0, j0), filled with points; adds their
  /// volume to `volume`.
  Eigen::Matrix3Xd Fill(const Eigen::MatrixXd& image, int i0, int j0,
                        double* volume) const;

  const DepthObservationParams params_;
  Eigen::MatrixXd heights_;
  std::mt19937 generator_;
};

}  // namespace systems
}  // namespace dairlib
