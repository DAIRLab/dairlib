#pragma once

#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "examples/deform/ninth_vertex.h"
#include "examples/deform/tool.h"

namespace dairlib {
namespace systems {

/// T-007/T-008: a full-shape error that stays comparable across SC3 samples.
/// The reduced shape S is the closed surface of the support-point nodes (the
/// boundary triangles of the fixed tetrahedra), optionally with the 9th node
/// p: the hex face that the ray centroid -> p crosses is replaced by the
/// 4-triangle tent through p (the signed-volume shape of T-005).  The error is
/// the two-sided L2 surface distance
///   E(S, T) = mean_{y on dT} d(y, dS)^2 + mean_{z on dS} d(z, dT)^2  [m^2]
/// with deterministic area-weighted quadrature on both surfaces, so it depends
/// on the shape only, not on node labels or on which face p is on.
/// Python twin: examples/deform/analysis/shape_distance.py.

/// The target shape T with quadrature points on its surface: an axis-aligned
/// box, or (T-009, non-convex targets) a closed triangle mesh.
class ShapeTarget {
 public:
  /// The box spanned by `points` (3 x N), e.g. the fixed node targets.
  explicit ShapeTarget(const Eigen::Matrix3Xd& points);

  /// A closed triangle mesh (corners as columns).  Orientation is not used:
  /// both terms of the distance use unsigned distances.
  static ShapeTarget FromTriangles(std::vector<Eigen::Matrix3d> triangles);

  /// A triangle mesh from a Wavefront OBJ file ("v x y z" and "f a b c"
  /// lines; polygons are fanned, "a/b/c" indices accepted), in meters,
  /// translated by `offset`.  Throws if the file has no triangles.
  static ShapeTarget FromObjFile(const std::string& path,
                                 const Eigen::Vector3d& offset =
                                     Eigen::Vector3d::Zero());

  /// Two-sided L2 surface distance of a closed triangulated shape [m^2].
  double ShapeDistance(const std::vector<Eigen::Matrix3d>& triangles) const;

  /// The point of the target surface closest to q: the C3 target of the 9th
  /// node p attached at query point q (T-007 (1)).
  Eigen::Vector3d ClosestSurfacePoint(const Eigen::Vector3d& q) const;

  /// Unsigned distance from x to the target surface.
  double SurfaceDistance(const Eigen::Vector3d& x) const;

  /// T-056: two-sided error of a particle cloud [m^2]: the mean squared
  /// distance from the target surface to the nearest particle, plus the mean
  /// squared depth of the particles outside the target.  This is the T^2 the
  /// experiments report.  Needs PrepareParticleDistance first.
  double ParticleDistance(const Eigen::Matrix3Xd& particles) const;

  /// Tabulates the depth outside the target on a grid (a few seconds of CPU).
  void PrepareParticleDistance(double spacing = 0.0025, double margin = 0.05);

  /// Distance of x from the target solid (0 inside), from the grid.
  double DepthOutside(const Eigen::Vector3d& x) const;

  /// T-075: centroid of the target's volume (the triangles must be closed and
  /// consistently oriented; throws if they enclose no volume).
  Eigen::Vector3d VolumeCentroid() const;

  bool is_box() const { return is_box_; }
  /// The bounding box.
  const Eigen::Vector3d& lo() const { return lo_; }
  const Eigen::Vector3d& hi() const { return hi_; }
  const std::vector<Eigen::Matrix3d>& triangles() const { return triangles_; }

 private:
  ShapeTarget() = default;
  void Init(std::vector<Eigen::Matrix3d> triangles);
  /// The point of triangles_ closest to x.  Skips triangles whose bounding
  /// sphere is farther than the best point so far.
  Eigen::Vector3d ClosestMeshPoint(const Eigen::Vector3d& x) const;

  bool is_box_{true};
  Eigen::Vector3d lo_, hi_;
  std::vector<Eigen::Matrix3d> triangles_;
  Eigen::Matrix3Xd centers_;  // bounding spheres of triangles_
  Eigen::RowVectorXd radii_;
  Eigen::Matrix3Xd surface_points_;
  Eigen::VectorXd surface_weights_;

  // Grid of depths outside the target (PrepareParticleDistance).
  Eigen::Vector3d grid_lo_, grid_hi_;
  Eigen::Vector3i grid_n_{0, 0, 0};
  double grid_h_{0};
  std::vector<float> grid_depth_;
};

/// T-079: moves the particles that ended up inside a fixed box back out through
/// the face they started in front of (`before`: their positions at the start).
void StopAtWalls(const std::vector<Eigen::AlignedBox3d>& walls,
                 const Eigen::Matrix3Xd& before, Eigen::Matrix3Xd* particles);

/// T-056: the full dough shape after a planned motion, from the observed
/// particles and a rollout of the reduced model:
///  1. skin:  the particles move with the affine map that best fits the
///     support nodes' displacements;
///  2. imprint:  the EE sphere, moving along ee_path (3 x K), pushes the
///     particles it overlaps to its front;
///  3. flow:  if the EE went down, the volume it displaced leaves radially
///     through the layer below it (incompressible).
/// With push_slide = (a, d0), a mostly sideways motion replaces step 1 by a
/// measured rule (T-057): the dough shifts rigidly by max(a D, D - d0), where
/// D is how deep the sphere's final position lies inside the current dough.
/// Only for spheres; the overload with a FlowField takes any Tool (T-090).
/// It dents first, and slides once the push beats the table's friction.
/// With slide_adds (T-060), that shift is applied after step 1 instead, with D
/// measured on the moved particles.
/// With no motion the particles are returned unchanged, so holding costs the
/// true shape error for every sample.
/// Python twin: examples/deform/analysis/skin_cost_study.py.
Eigen::Matrix3Xd PredictParticles(const Eigen::Matrix3Xd& particles,
                                  const Eigen::Matrix3Xd& nodes_start,
                                  const Eigen::Matrix3Xd& nodes_end,
                                  const Eigen::Matrix3Xd& ee_path,
                                  const Tool& tool, double table_z,
                                  const std::optional<Eigen::Vector2d>&
                                      push_slide = std::nullopt,
                                  bool slide_adds = false);

/// T-076: how the dough around a dent moves, for any stroke direction e:
///   u(q) = D (R/rho)^power [ along e + radial (q.e) q / rho^2 ],
/// q from the closest point of the tool's axis at its last position (a sphere's
/// center), rho^2 = |q|^2 + (softening R)^2, D the
/// largest distance the tool pushes a particle ahead of it (the form of a
/// regularized point force in an incompressible medium).  Close to the table
/// the horizontal part fades over table_slip R and the vertical one over
/// table_normal R.  Fitted by analysis/flow_field_study.py.
struct FlowField {
  double along, radial, power, softening, table_slip, table_normal;
};

/// As above, with one flow field for presses and pushes instead of the radial
/// flow and the slide rule: node motion, then the field, then the imprint.
/// `depth` returns D [m].
Eigen::Matrix3Xd PredictParticles(const Eigen::Matrix3Xd& particles,
                                  const Eigen::Matrix3Xd& nodes_start,
                                  const Eigen::Matrix3Xd& nodes_end,
                                  const Eigen::Matrix3Xd& ee_path,
                                  const Tool& tool, double table_z,
                                  const FlowField& field, double* depth);

/// The name used before mesh targets existed.
using BoxShapeTarget = ShapeTarget;

/// Triangles of the reduced surface (columns of each matrix are the corners,
/// outward oriented): the 12 hex boundary triangles, or 14 with p's tent.
std::vector<Eigen::Matrix3d> ReducedSurfaceTriangles(
    const NinthVertexTopology& topology, const Eigen::Matrix3Xd& hex_nodes,
    const Eigen::Vector3d* p = nullptr);

/// Area-weighted quadrature on triangles: 21 points per triangle, or, with
/// max_spacing > 0 [m], as few rows of points per triangle (1 to 6) as keep
/// them that close together (T-050: fine meshes do not need 21 per triangle).
void TriangleQuadrature(const std::vector<Eigen::Matrix3d>& triangles,
                        Eigen::Matrix3Xd* points, Eigen::VectorXd* weights,
                        double max_spacing = 0);

/// Distance from a point to a triangle (corners as columns).
double PointTriangleDistance(const Eigen::Vector3d& x,
                             const Eigen::Matrix3d& triangle);

/// The point of a triangle (corners as columns) closest to x.
Eigen::Vector3d ClosestPointOnTriangle(const Eigen::Vector3d& x,
                                       const Eigen::Matrix3d& triangle);

/// Signed distance to an axis-aligned box (negative inside).
double BoxSignedDistance(const Eigen::Vector3d& x, const Eigen::Vector3d& lo,
                         const Eigen::Vector3d& hi);

}  // namespace systems
}  // namespace dairlib
