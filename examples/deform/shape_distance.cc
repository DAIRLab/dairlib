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
