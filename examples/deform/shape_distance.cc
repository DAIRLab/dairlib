#include "examples/deform/shape_distance.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>

#include "drake/common/drake_throw.h"

namespace dairlib {
namespace systems {

using Eigen::Matrix3d;
using Eigen::Matrix3Xd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using std::vector;

namespace {

constexpr int kQuadratureLevel = 6;  // 21 points per triangle
constexpr double kMeshQuadratureSpacing = 0.0065;  // [m]

vector<Matrix3d> BoxTriangles(const Vector3d& lo, const Vector3d& hi) {
  Vector3d c[8];
  for (int i = 0; i < 8; i++) {
    c[i] = Vector3d((i & 1) ? hi(0) : lo(0), (i & 2) ? hi(1) : lo(1),
                    (i & 4) ? hi(2) : lo(2));
  }
  const int quads[6][4] = {{0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4},
                           {2, 6, 7, 3}, {0, 4, 6, 2}, {1, 3, 7, 5}};
  vector<Matrix3d> tris;
  for (const auto& q : quads) {
    Matrix3d t1, t2;
    t1 << c[q[0]], c[q[1]], c[q[2]];
    t2 << c[q[0]], c[q[2]], c[q[3]];
    tris.push_back(t1);
    tris.push_back(t2);
  }
  return tris;
}

}  // namespace

void TriangleQuadrature(const vector<Matrix3d>& triangles, Matrix3Xd* points,
                        VectorXd* weights, double max_spacing) {
  vector<int> levels(triangles.size(), kQuadratureLevel);
  int total = 0;
  for (size_t i = 0; i < triangles.size(); i++) {
    if (max_spacing > 0) {
      const Matrix3d& t = triangles[i];
      const double edge = std::max({(t.col(1) - t.col(0)).norm(),
                                    (t.col(2) - t.col(1)).norm(),
                                    (t.col(0) - t.col(2)).norm()});
      levels[i] = std::clamp(static_cast<int>(std::ceil(edge / max_spacing)),
                             1, kQuadratureLevel);
    }
    total += levels[i] * (levels[i] + 1) / 2;
  }
  points->resize(3, total);
  weights->resize(total);
  int k = 0;
  for (size_t n = 0; n < triangles.size(); n++) {
    const Matrix3d& t = triangles[n];
    const int level = levels[n];
    const int per = level * (level + 1) / 2;
    const Vector3d a = t.col(0), ab = t.col(1) - a, ac = t.col(2) - a;
    const double area = 0.5 * ab.cross(ac).norm();
    for (int i = 0; i < level; i++) {
      for (int j = 0; j < level - i; j++) {
        const double u = (i + 1.0 / 3.0) / level;
        const double v = (j + 1.0 / 3.0) / level;
        points->col(k) = a + u * ab + v * ac;
        (*weights)(k) = area / per;
        k++;
      }
    }
  }
}

Vector3d ClosestPointOnTriangle(const Vector3d& x, const Matrix3d& triangle) {
  // Ericson, Real-Time Collision Detection, 5.1.5.
  const Vector3d a = triangle.col(0), b = triangle.col(1), c = triangle.col(2);
  const Vector3d ab = b - a, ac = c - a, ap = x - a;
  const double d1 = ab.dot(ap), d2 = ac.dot(ap);
  if (d1 <= 0 && d2 <= 0) return a;
  const Vector3d bp = x - b;
  const double d3 = ab.dot(bp), d4 = ac.dot(bp);
  if (d3 >= 0 && d4 <= d3) return b;
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + d1 / (d1 - d3) * ab;
  const Vector3d cp = x - c;
  const double d5 = ab.dot(cp), d6 = ac.dot(cp);
  if (d6 >= 0 && d5 <= d6) return c;
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + d2 / (d2 - d6) * ac;
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
    const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    return b + w * (c - b);
  }
  const double denom = 1.0 / (va + vb + vc);
  const double v = vb * denom, w = vc * denom;
  return a + ab * v + ac * w;
}

double PointTriangleDistance(const Vector3d& x, const Matrix3d& triangle) {
  return (x - ClosestPointOnTriangle(x, triangle)).norm();
}

double BoxSignedDistance(const Vector3d& x, const Vector3d& lo,
                         const Vector3d& hi) {
  const Vector3d q = (x - 0.5 * (lo + hi)).cwiseAbs() - 0.5 * (hi - lo);
  return q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
}

ShapeTarget::ShapeTarget(const Matrix3Xd& points) {
  const Vector3d lo = points.rowwise().minCoeff();
  const Vector3d hi = points.rowwise().maxCoeff();
  Init(BoxTriangles(lo, hi));
  is_box_ = true;
  TriangleQuadrature(triangles_, &surface_points_, &surface_weights_);
}

ShapeTarget ShapeTarget::FromTriangles(vector<Matrix3d> triangles) {
  DRAKE_THROW_UNLESS(!triangles.empty());
  ShapeTarget target;
  target.Init(std::move(triangles));
  target.is_box_ = false;
  TriangleQuadrature(target.triangles_, &target.surface_points_,
                     &target.surface_weights_, kMeshQuadratureSpacing);
  return target;
}

ShapeTarget ShapeTarget::FromObjFile(const std::string& path,
                                     const Vector3d& offset) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("ShapeTarget: cannot open " + path);
  vector<Vector3d> vertices;
  vector<Matrix3d> triangles;
  std::string line;
  while (std::getline(file, line)) {
    std::istringstream in(line);
    std::string tag;
    in >> tag;
    if (tag == "v") {
      Vector3d v;
      in >> v(0) >> v(1) >> v(2);
      vertices.push_back(v + offset);
    } else if (tag == "f") {
      vector<int> face;
      std::string token;
      while (in >> token) {
        int index = std::stoi(token.substr(0, token.find('/')));
        // OBJ indices are 1-based; negative ones count from the end.
        index = index > 0 ? index - 1 : static_cast<int>(vertices.size()) + index;
        if (index < 0 || index >= static_cast<int>(vertices.size())) {
          throw std::runtime_error("ShapeTarget: bad face in " + path);
        }
        face.push_back(index);
      }
      for (size_t k = 2; k < face.size(); k++) {
        Matrix3d t;
        t << vertices[face[0]], vertices[face[k - 1]], vertices[face[k]];
        triangles.push_back(t);
      }
    }
  }
  if (triangles.empty()) {
    throw std::runtime_error("ShapeTarget: no triangles in " + path);
  }
  return FromTriangles(std::move(triangles));
}

void ShapeTarget::Init(vector<Matrix3d> triangles) {
  triangles_ = std::move(triangles);
  lo_ = triangles_[0].col(0);
  hi_ = lo_;
  for (const Matrix3d& t : triangles_) {
    lo_ = lo_.cwiseMin(t.rowwise().minCoeff());
    hi_ = hi_.cwiseMax(t.rowwise().maxCoeff());
  }
  centers_.resize(3, triangles_.size());
  radii_.resize(triangles_.size());
  for (size_t i = 0; i < triangles_.size(); i++) {
    centers_.col(i) = triangles_[i].rowwise().mean();
    radii_(i) =
        (triangles_[i].colwise() - centers_.col(i)).colwise().norm().maxCoeff();
  }
}

Vector3d ShapeTarget::ClosestMeshPoint(const Vector3d& x) const {
  const Eigen::RowVectorXd bounds =
      (centers_.colwise() - x).colwise().norm() - radii_;
  int first;
  bounds.minCoeff(&first);
  Vector3d best = ClosestPointOnTriangle(x, triangles_[first]);
  double best_d = (x - best).norm();
  for (int i = 0; i < bounds.size(); i++) {
    if (bounds(i) >= best_d || i == first) continue;
    const Vector3d c = ClosestPointOnTriangle(x, triangles_[i]);
    const double d = (x - c).norm();
    if (d < best_d) {
      best_d = d;
      best = c;
    }
  }
  return best;
}

double ShapeTarget::SurfaceDistance(const Vector3d& x) const {
  if (is_box_) return std::abs(BoxSignedDistance(x, lo_, hi_));
  return (x - ClosestMeshPoint(x)).norm();
}

Vector3d ShapeTarget::ClosestSurfacePoint(const Vector3d& q) const {
  if (is_box_) return ClosestPointOnBoxSurface(lo_, hi_, q);
  return ClosestMeshPoint(q);
}

double ShapeTarget::ShapeDistance(const vector<Matrix3d>& triangles) const {
  // Target surface -> shape surface.
  double target_term = 0;
  for (int k = 0; k < surface_points_.cols(); k++) {
    double d = std::numeric_limits<double>::infinity();
    for (const Matrix3d& t : triangles) {
      d = std::min(d, PointTriangleDistance(surface_points_.col(k), t));
    }
    target_term += surface_weights_(k) * d * d;
  }
  target_term /= surface_weights_.sum();
  // Shape surface -> target surface.
  Matrix3Xd points;
  VectorXd weights;
  TriangleQuadrature(triangles, &points, &weights);
  double shape_term = 0;
  for (int k = 0; k < points.cols(); k++) {
    const double d = SurfaceDistance(points.col(k));
    shape_term += weights(k) * d * d;
  }
  const double total_weight = weights.sum();
  if (total_weight > 0) shape_term /= total_weight;
  return target_term + shape_term;
}

void ShapeTarget::PrepareParticleDistance(double spacing, double margin) {
  grid_h_ = spacing;
  grid_lo_ = lo_ - Vector3d::Constant(margin);
  for (int i = 0; i < 3; i++) {
    grid_n_(i) = static_cast<int>(
                     std::ceil((hi_(i) - lo_(i) + 2 * margin) / spacing)) + 1;
  }
  grid_hi_ = grid_lo_ + spacing * (grid_n_.cast<double>() - Vector3d::Ones());
  // Orientation for the winding number (outward: positive volume).
  double volume = 0;
  for (const Matrix3d& t : triangles_) volume += t.determinant();
  const double sign = volume < 0 ? -1 : 1;
  grid_depth_.assign(static_cast<size_t>(grid_n_.prod()), 0);
  for (int i = 0; i < grid_n_(0); i++) {
    for (int j = 0; j < grid_n_(1); j++) {
      for (int k = 0; k < grid_n_(2); k++) {
        const Vector3d x = grid_lo_ + spacing * Vector3d(i, j, k);
        double w = 0;  // van Oosterom-Strackee
        for (const Matrix3d& t : triangles_) {
          const Vector3d a = t.col(0) - x, b = t.col(1) - x, c = t.col(2) - x;
          const double la = a.norm(), lb = b.norm(), lc = c.norm();
          w += 2 * std::atan2(a.dot(b.cross(c)),
                              la * lb * lc + a.dot(b) * lc + b.dot(c) * la +
                                  c.dot(a) * lb);
        }
        if (sign * w / (4 * M_PI) < 0.5) {
          grid_depth_[(i * grid_n_(1) + j) * grid_n_(2) + k] =
              SurfaceDistance(x);
        }
      }
    }
  }
}

double ShapeTarget::DepthOutside(const Vector3d& x) const {
  const Vector3d c = x.cwiseMax(grid_lo_).cwiseMin(grid_hi_);
  const Vector3d s = (c - grid_lo_) / grid_h_;
  int n[3];
  double f[3];
  for (int i = 0; i < 3; i++) {
    n[i] = std::min(static_cast<int>(s(i)), grid_n_(i) - 2);
    f[i] = s(i) - n[i];
  }
  double depth = 0;
  for (int b = 0; b < 8; b++) {
    const int i = b & 1, j = (b >> 1) & 1, k = b >> 2;
    depth += (i ? f[0] : 1 - f[0]) * (j ? f[1] : 1 - f[1]) *
             (k ? f[2] : 1 - f[2]) *
             grid_depth_[((n[0] + i) * grid_n_(1) + n[1] + j) * grid_n_(2) +
                         n[2] + k];
  }
  return depth + (x - c).norm();
}

Vector3d ShapeTarget::VolumeCentroid() const {
  // Signed tetrahedra from a point near the shape, for precision.
  const Vector3d origin = 0.5 * (lo_ + hi_);
  double volume = 0;
  Vector3d moment = Vector3d::Zero();
  for (const auto& t : triangles_) {
    const Eigen::Matrix3d c = t.colwise() - origin;
    const double v = c.determinant() / 6;
    volume += v;
    moment += v * c.rowwise().sum() / 4;
  }
  if (std::abs(volume) < 1e-9) {
    throw std::runtime_error("VolumeCentroid: the triangles enclose no volume");
  }
  return origin + moment / volume;
}

double ShapeTarget::ParticleDistance(const Matrix3Xd& particles) const {
  DRAKE_THROW_UNLESS(!grid_depth_.empty() && particles.cols() > 0);
  // One array per coordinate, which the compiler can vectorize.
  const Eigen::ArrayXd x = particles.row(0);
  const Eigen::ArrayXd y = particles.row(1);
  const Eigen::ArrayXd z = particles.row(2);
  double target_term = 0;
  for (int k = 0; k < surface_points_.cols(); k++) {
    const Vector3d s = surface_points_.col(k);
    target_term += surface_weights_(k) *
                   ((x - s(0)).square() + (y - s(1)).square() +
                    (z - s(2)).square())
                       .minCoeff();
  }
  target_term /= surface_weights_.sum();
  double depth_term = 0;
  for (int j = 0; j < particles.cols(); j++) {
    const double d = DepthOutside(particles.col(j));
    depth_term += d * d;
  }
  return target_term + depth_term / particles.cols();
}

namespace {

/// Moves the particles by the affine map that best fits the nodes' motion.
void ApplyNodeMotion(const Matrix3Xd& nodes_start, const Matrix3Xd& nodes_end,
                     double table_z, Matrix3Xd* out) {
  constexpr double kRidge = 1e-5;  // [m^2], 8 nodes ~3 cm from the center
  const Matrix3Xd motion = nodes_end - nodes_start;
  if (motion.cwiseAbs().maxCoeff() <= 1e-6) return;
  const Vector3d center = nodes_start.rowwise().mean();
  const Matrix3Xd arm = nodes_start.colwise() - center;
  const Vector3d shift = motion.rowwise().mean();
  const Matrix3d gram = arm * arm.transpose() + kRidge * Matrix3d::Identity();
  const Matrix3d linear =
      gram.ldlt().solve(arm * motion.transpose()).transpose();
  *out += (linear * (out->colwise() - center)).eval();
  out->colwise() += shift;
  out->row(2) = out->row(2).cwiseMax(table_z);
}

/// Particles that the tool sweeps over end up on its front.  Returns if any.
bool Imprint(const Matrix3Xd& ee_path, const Tool& tool, double table_z,
             Matrix3Xd* out) {
  const double r2 = tool.radius() * tool.radius();
  const Matrix3Xd& centers = tool.centers();
  bool touched = false;
  for (int i = 1; i < ee_path.cols(); i++) {
    const Vector3d step = ee_path.col(i) - ee_path.col(i - 1);
    const double length = step.norm();
    if (length < 1e-6) continue;
    const Vector3d d = step / length;
    for (int j = 0; j < out->cols(); j++) {
      const Vector3d q = out->col(j) - ee_path.col(i);
      // The farthest that one of the tool's spheres pushes this particle.
      double push = 0;
      for (int c = 0; c < centers.cols(); c++) {
        const Vector3d r = q - centers.col(c);
        const double s = r.dot(d);
        const double front2 = r2 - (r.squaredNorm() - s * s);
        if (front2 <= 0) continue;
        const double front = std::sqrt(front2);
        // Only what was ahead of the sphere's center when the step began.
        if (s >= front || s + length <= 0) continue;
        push = std::max(push, front - s);
      }
      if (push <= 0) continue;
      out->col(j) += push * d;
      (*out)(2, j) = std::max((*out)(2, j), table_z);
      touched = true;
    }
  }
  return touched;
}

}  // namespace

void StopAtWalls(const vector<Eigen::AlignedBox3d>& walls,
                 const Matrix3Xd& before, Matrix3Xd* particles) {
  DRAKE_THROW_UNLESS(before.cols() == particles->cols());
  for (const Eigen::AlignedBox3d& wall : walls) {
    for (int j = 0; j < particles->cols(); j++) {
      if (!wall.contains(particles->col(j))) continue;
      // The face that was the farthest behind the particle's start.
      const Vector3d below = wall.min() - before.col(j);
      const Vector3d above = before.col(j) - wall.max();
      int lower, upper;
      if (below.maxCoeff(&lower) >= above.maxCoeff(&upper)) {
        (*particles)(lower, j) = wall.min()(lower);
      } else {
        (*particles)(upper, j) = wall.max()(upper);
      }
    }
  }
}

Matrix3Xd PredictParticles(const Matrix3Xd& particles,
                           const Matrix3Xd& nodes_start,
                           const Matrix3Xd& nodes_end, const Matrix3Xd& ee_path,
                           const Tool& tool, double table_z,
                           const std::optional<Eigen::Vector2d>& push_slide,
                           bool slide_adds) {
  constexpr double kMinLayer = 0.01;    // [m]
  constexpr double kCell = 0.004;       // [m]
  constexpr double kColumn = 0.006;     // [m]
  constexpr double kMinStep = 1e-6;     // [m]
  DRAKE_THROW_UNLESS(tool.is_sphere());
  const double ee_radius = tool.radius();
  Matrix3Xd out = particles;

  const Vector3d total_travel =
      ee_path.col(ee_path.cols() - 1) - ee_path.col(0);
  const bool downward = -total_travel(2) >= 0.7 * total_travel.norm();
  const bool slide = push_slide.has_value() && !downward &&
                     total_travel.head(2).norm() > kMinStep;

  // 1. Skin and, for pushes, the slide rule (instead or on top).
  if (!slide || slide_adds) {
    ApplyNodeMotion(nodes_start, nodes_end, table_z, &out);
  }
  if (slide) {
    Vector3d dir(total_travel(0), total_travel(1), 0);
    dir.normalize();
    const Vector3d end = ee_path.col(ee_path.cols() - 1);
    double depth = 0;
    for (int j = 0; j < out.cols(); j++) {
      const Vector3d q = out.col(j) - end;
      const double s = q.dot(dir);
      const double front2 =
          ee_radius * ee_radius - (q.squaredNorm() - s * s);
      if (front2 > 0 && s > -total_travel.norm()) {
        depth = std::max(depth, std::sqrt(front2) - s);
      }
    }
    out.colwise() +=
        std::max((*push_slide)(0) * depth, depth - (*push_slide)(1)) * dir;
  }

  // 2. Imprint.
  const double r2 = ee_radius * ee_radius;
  const Matrix3Xd skinned = out;
  const bool touched = Imprint(ee_path, tool, table_z, &out);

  // 3. Flow, for (mostly) downward motion.
  const int last = ee_path.cols() - 1;
  if (!touched || last < 1 || !downward) return out;
  const Vector3d ee = ee_path.col(last);
  double volume = 0;
  const int n = static_cast<int>(ee_radius / kCell);
  for (int a = -n; a <= n; a++) {
    for (int b = -n; b <= n; b++) {
      const Eigen::Vector2d xy = ee.head(2) + kCell * Eigen::Vector2d(a, b);
      const double l2 = (xy - ee.head(2)).squaredNorm();
      if (l2 >= r2) continue;
      const double bottom = ee(2) - std::sqrt(r2 - l2);
      double top = bottom;
      for (int j = 0; j < skinned.cols(); j++) {
        if (skinned(2, j) > top &&
            (skinned.col(j).head(2) - xy).squaredNorm() < kColumn * kColumn) {
          top = skinned(2, j);
        }
      }
      volume += kCell * kCell * (top - bottom);
    }
  }
  const double layer = std::max(ee(2) - ee_radius - table_z, kMinLayer);
  const double rate = volume / (2 * M_PI * layer);
  for (int j = 0; j < out.cols(); j++) {
    const Eigen::Vector2d r = out.col(j).head(2) - ee.head(2);
    out.col(j).head(2) += rate / std::max(r.squaredNorm(), r2) * r;
  }
  return out;
}

Matrix3Xd PredictParticles(const Matrix3Xd& particles,
                           const Matrix3Xd& nodes_start,
                           const Matrix3Xd& nodes_end, const Matrix3Xd& ee_path,
                           const Tool& tool, double table_z,
                           const FlowField& field, double* depth) {
  Matrix3Xd out = particles;
  ApplyNodeMotion(nodes_start, nodes_end, table_z, &out);
  *depth = 0;
  const Vector3d end = ee_path.col(ee_path.cols() - 1);
  const Vector3d travel = end - ee_path.col(0);
  if (travel.norm() < 1e-6) return out;
  const Vector3d e = travel.normalized();
  Matrix3Xd dented = out;
  if (!Imprint(ee_path, tool, table_z, &dented)) return out;
  *depth = std::max(0.0, (e.transpose() * (dented - out)).maxCoeff());

  const double ee_radius = tool.radius();
  const double soft2 = std::pow(field.softening * ee_radius, 2);
  for (int j = 0; j < out.cols(); j++) {
    Vector3d q = out.col(j) - end;
    q -= tool.AxisPoint(q);
    const double rho2 = q.squaredNorm() + soft2;
    const double decay =
        std::pow(ee_radius * ee_radius / rho2, 0.5 * field.power);
    Vector3d u = *depth * decay *
                 (field.along * e + field.radial * q.dot(e) / rho2 * q);
    const double z = std::max(out(2, j) - table_z, 0.0);
    u.head(2) *= z / (z + field.table_slip * ee_radius + 1e-9);
    u(2) *= z / (z + field.table_normal * ee_radius + 1e-9);
    out.col(j) += u;
  }
  Imprint(ee_path, tool, table_z, &out);
  return out;
}

vector<Matrix3d> ReducedSurfaceTriangles(const NinthVertexTopology& topology,
                                         const Matrix3Xd& hex_nodes,
                                         const Vector3d* p) {
  const auto& tris = topology.boundary_triangles;
  auto corners = [&](int a, int b, int c) {
    Matrix3d m;
    m << hex_nodes.col(a), hex_nodes.col(b), hex_nodes.col(c);
    return m;
  };
  vector<Matrix3d> out;
  int hit = -1, partner = -1;
  NinthVertexAttachment att;
  if (p != nullptr) {
    att = AttachNinthVertex(topology, hex_nodes, Matrix3Xd(*p), *p);
    hit = att.triangle;
    partner = topology.partner.at(hit);
  }
  for (int i = 0; i < static_cast<int>(tris.size()); i++) {
    if (i == hit || i == partner) continue;
    out.push_back(corners(tris[i][0], tris[i][1], tris[i][2]));
  }
  if (p == nullptr) return out;
  // The tent: each face triangle's two boundary edges, fanned to p (the
  // shared diagonal disappears).  Edge order keeps the outward orientation.
  std::set<int> t1(tris[hit].begin(), tris[hit].end());
  std::set<int> diagonal;
  for (int v : tris[partner]) {
    if (t1.count(v)) diagonal.insert(v);
  }
  for (int i : {hit, partner}) {
    for (int k = 0; k < 3; k++) {
      const int u = tris[i][k], v = tris[i][(k + 1) % 3];
      if (diagonal.count(u) && diagonal.count(v)) continue;
      Matrix3d m;
      m << hex_nodes.col(u), hex_nodes.col(v), *p;
      out.push_back(m);
    }
  }
  return out;
}

}  // namespace systems
}  // namespace dairlib
