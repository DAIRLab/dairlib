#include "examples/deform/shape_distance.h"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace dairlib {
namespace systems {
namespace {

using Eigen::Matrix3Xd;
using Eigen::Matrix4Xi;
using Eigen::Vector3d;

Matrix3Xd Directions() {
  Matrix3Xd d(3, 8);
  d << 1, -1, -1, 1, 1, -1, -1, 1,  //
      1, 1, -1, -1, 1, 1, -1, -1,   //
      1, 1, 1, 1, -1, -1, -1, -1;
  return d;
}
Matrix4Xi Tets() {
  Matrix4Xi t(4, 5);
  t << 2, 0, 0, 0, 0,  //
      5, 2, 2, 1, 4,   //
      7, 7, 5, 5, 7,   //
      6, 3, 7, 2, 5;
  return t;
}

class ShapeDistanceTest : public ::testing::Test {
 protected:
  ShapeDistanceTest()
      : topo_(NinthVertexTopology::FromTetrahedra(Directions(), Tets())),
        center_(0.38, 0.25, 0.13),
        nodes_((0.03 * Directions()).colwise() + center_),
        target_(nodes_) {}
  double RmsMm(const Matrix3Xd& nodes, const Vector3d* p = nullptr) const {
    return 1e3 * std::sqrt(
                     target_.ShapeDistance(ReducedSurfaceTriangles(topo_, nodes, p)));
  }
  NinthVertexTopology topo_;
  Vector3d center_;
  Matrix3Xd nodes_;
  BoxShapeTarget target_;
};

TEST_F(ShapeDistanceTest, ZeroAtTheTarget) {
  EXPECT_NEAR(RmsMm(nodes_), 0, 1e-9);
  // p on the face leaves the shape unchanged.
  const Vector3d p = center_ + Vector3d(0.005, -0.004, 0.03);
  EXPECT_NEAR(RmsMm(nodes_, &p), 0, 1e-6);
}

TEST_F(ShapeDistanceTest, TentHasTheSignedVolumeShape) {
  const Vector3d p = center_ + Vector3d(0, 0, 0.04);  // 1 cm bulge
  const auto tris = ReducedSurfaceTriangles(topo_, nodes_, &p);
  ASSERT_EQ(tris.size(), 14);
  double volume = 0;  // divergence theorem
  for (const auto& t : tris) {
    volume += t.col(0).dot(t.col(1).cross(t.col(2))) / 6.0;
  }
  EXPECT_NEAR(volume * 1e6, 228.0, 1e-6);  // 216 + 36 * 1 / 3
}

TEST_F(ShapeDistanceTest, MatchesThePythonPrototype) {
  // Values from analysis/shape_distance.py (same quadrature; the box faces
  // are split differently there, so allow 2%).
  const Vector3d bulge = center_ + Vector3d(0, 0, 0.04);
  const Vector3d dent = center_ + Vector3d(0, 0, 0.02);
  EXPECT_NEAR(RmsMm(nodes_, &bulge), 2.3217, 0.05);
  EXPECT_NEAR(RmsMm(nodes_, &dent), 2.3217, 0.05);
  Matrix3Xd shifted = nodes_.colwise() + Vector3d(0.005, 0, 0);
  EXPECT_NEAR(RmsMm(shifted), 3.8433, 0.08);
}

// T-009: mesh targets.  The dented target is the hex with p's tent pushed
// 1 cm into its top face: an inverted pyramid, so non-convex, and exactly
// representable with the 9th node.
class MeshTargetTest : public ShapeDistanceTest {
 protected:
  MeshTargetTest()
      : dent_p_(center_ + Vector3d(0.002, -0.001, 0.02)),
        dented_(ShapeTarget::FromTriangles(
            ReducedSurfaceTriangles(topo_, nodes_, &dent_p_))) {}
  double RmsMm(const ShapeTarget& target, const Matrix3Xd& nodes,
               const Vector3d* p = nullptr) const {
    return 1e3 * std::sqrt(
                     target.ShapeDistance(ReducedSurfaceTriangles(topo_, nodes, p)));
  }
  Vector3d dent_p_;
  ShapeTarget dented_;
};

TEST_F(MeshTargetTest, BoxMeshMatchesTheBox) {
  const ShapeTarget mesh = ShapeTarget::FromTriangles(
      ReducedSurfaceTriangles(topo_, nodes_));
  EXPECT_FALSE(mesh.is_box());
  EXPECT_TRUE(target_.is_box());
  Matrix3Xd shifted = nodes_.colwise() + Vector3d(0.005, -0.002, 0.001);
  const Vector3d bulge = center_ + Vector3d(0, 0.01, 0.04);
  // Same surface, different triangulation and quadrature points.
  EXPECT_NEAR(RmsMm(mesh, shifted), RmsMm(target_, shifted), 0.05);
  EXPECT_NEAR(RmsMm(mesh, nodes_, &bulge), RmsMm(target_, nodes_, &bulge),
              0.05);
  for (const Vector3d& q : {Vector3d(0.40, 0.26, 0.20), Vector3d(0.39, 0.25, 0.14),
                            Vector3d(0.30, 0.20, 0.10)}) {
    EXPECT_TRUE(mesh.ClosestSurfacePoint(q).isApprox(
        target_.ClosestSurfacePoint(q), 1e-9));
  }
  EXPECT_TRUE(mesh.lo().isApprox(target_.lo()));
  EXPECT_TRUE(mesh.hi().isApprox(target_.hi()));
}

TEST_F(MeshTargetTest, DentNeedsTheNinthNode) {
  // With p at the dent's apex the reduced shape is the target.
  EXPECT_NEAR(RmsMm(dented_, nodes_, &dent_p_), 0, 1e-6);
  // Without p (or with p on the face) the 8-node shape misses the dent.
  const double without = RmsMm(dented_, nodes_);
  EXPECT_GT(without, 1.0);
  const Vector3d on_face = center_ + Vector3d(0.002, -0.001, 0.03);
  // (equal up to quadrature: the face is triangulated differently)
  EXPECT_NEAR(RmsMm(dented_, nodes_, &on_face), without, 0.1);
  // Pushing the hex's top down does not make up for it.
  for (double dz : {0.002, 0.004, 0.006}) {
    Matrix3Xd lowered = nodes_;
    for (int i = 0; i < 4; i++) lowered(2, i) -= dz;
    EXPECT_GT(RmsMm(dented_, lowered), 0.5 * without);
  }
  // p partway to the apex is in between.
  const Vector3d half = center_ + Vector3d(0.002, -0.001, 0.025);
  const double partway = RmsMm(dented_, nodes_, &half);
  EXPECT_GT(partway, 0.1);
  EXPECT_LT(partway, without);
  // p's C3 target from an EE just above the apex is on the dent's sloped
  // faces (closer than the apex itself), well below the top face.
  const Vector3d q = dent_p_ + Vector3d(0, 0, 0.002);
  const Vector3d c = dented_.ClosestSurfacePoint(q);
  EXPECT_LT((c - q).norm(), 0.002);
  EXPECT_NEAR((c - q).norm(), dented_.SurfaceDistance(q), 1e-12);
  EXPECT_LT(c(2), center_(2) + 0.03 - 0.008);
}

// Splits every triangle into 4, `levels` times.
std::vector<Eigen::Matrix3d> Subdivide(std::vector<Eigen::Matrix3d> triangles,
                                       int levels) {
  for (int level = 0; level < levels; level++) {
    std::vector<Eigen::Matrix3d> next;
    for (const auto& t : triangles) {
      const Vector3d a = t.col(0), b = t.col(1), c = t.col(2);
      const Vector3d ab = (a + b) / 2, bc = (b + c) / 2, ca = (c + a) / 2;
      const Vector3d corners[4][3] = {
          {a, ab, ca}, {ab, b, bc}, {ca, bc, c}, {ab, bc, ca}};
      for (const auto& v : corners) {
        Eigen::Matrix3d m;
        m << v[0], v[1], v[2];
        next.push_back(m);
      }
    }
    triangles = next;
  }
  return triangles;
}

// T-050: a fine mesh uses fewer quadrature points per triangle and skips far
// triangles.  The first must not cost accuracy, the second must be exact.
TEST_F(MeshTargetTest, FineMesh) {
  const auto fine = Subdivide(dented_.triangles(), 3);
  const ShapeTarget mesh = ShapeTarget::FromTriangles(fine);
  std::srand(3);
  for (int k = 0; k < 200; k++) {
    const Vector3d q = center_ + 0.06 * Vector3d::Random();
    double brute = 1;
    for (const auto& t : fine) {
      brute = std::min(brute, PointTriangleDistance(q, t));
    }
    EXPECT_NEAR(mesh.SurfaceDistance(q), brute, 1e-12);
    EXPECT_NEAR(mesh.SurfaceDistance(q), dented_.SurfaceDistance(q), 1e-9);
  }
  const ShapeTarget reference =
      ShapeTarget::FromTriangles(Subdivide(dented_.triangles(), 5));
  const Matrix3Xd shifted = nodes_.colwise() + Vector3d(0.005, -0.002, 0.001);
  EXPECT_NEAR(RmsMm(mesh, nodes_), RmsMm(reference, nodes_), 0.02);
  EXPECT_NEAR(RmsMm(mesh, shifted), RmsMm(reference, shifted), 0.02);
  EXPECT_NEAR(RmsMm(mesh, shifted, &dent_p_),
              RmsMm(reference, shifted, &dent_p_), 0.02);
  // The 21 points on each of the 14 large triangles do worse.
  EXPECT_NEAR(RmsMm(dented_, shifted, &dent_p_),
              RmsMm(reference, shifted, &dent_p_), 0.1);
}

TEST_F(MeshTargetTest, ObjRoundTrip) {
  const char* tmp = std::getenv("TEST_TMPDIR");
  const std::string path =
      std::string(tmp != nullptr ? tmp : "/tmp") + "/dented_target.obj";
  {
    std::ofstream obj(path);
    obj << "# dented hex\n";
    const auto& tris = dented_.triangles();
    for (const auto& t : tris) {
      for (int c = 0; c < 3; c++) {
        obj << "v " << t(0, c) - 0.1 << " " << t(1, c) << " " << t(2, c) << "\n";
      }
    }
    for (size_t k = 0; k < tris.size(); k++) {
      obj << "f " << 3 * k + 1 << "/1 " << 3 * k + 2 << " " << 3 * k + 3 << "\n";
    }
  }
  const ShapeTarget loaded =
      ShapeTarget::FromObjFile(path, Vector3d(0.1, 0, 0));
  ASSERT_EQ(loaded.triangles().size(), dented_.triangles().size());
  EXPECT_NEAR(RmsMm(loaded, nodes_, &dent_p_), 0, 1e-6);
  EXPECT_NEAR(RmsMm(loaded, nodes_), RmsMm(dented_, nodes_), 1e-6);
  EXPECT_THROW(ShapeTarget::FromObjFile(path + ".missing"), std::runtime_error);
}

// T-056.  Reference values from the Python twin (skin_cost_study.py).
class PredictParticlesTest : public ::testing::Test {
 protected:
  PredictParticlesTest() : particles_(3, 8 * 8 * 7), start_(3, 8), path_(3, 4) {
    int n = 0;
    for (int i = 0; i < 8; i++) {
      for (int j = 0; j < 8; j++) {
        for (int k = 0; k < 7; k++) {
          particles_.col(n++) = Vector3d(0.38, 0.22, 0.1) +
                                0.0075 * Vector3d(i + 0.5, j + 0.5, k + 0.5);
        }
      }
    }
    start_ = (Vector3d(0.03, 0.03, 0.02625).asDiagonal() * Directions())
                 .colwise() + center_;
    path_ << 0.41, 0.412, 0.413, 0.414,  //
        0.25, 0.25, 0.25, 0.251,         //
        0.175, 0.165, 0.155, 0.145;
  }
  const Vector3d center_{0.41, 0.25, 0.12625};
  Matrix3Xd particles_, start_, path_;
};

TEST_F(PredictParticlesTest, NoMotionAndShift) {
  const Matrix3Xd still = path_.col(0).replicate(1, 3);
  EXPECT_EQ(PredictParticles(particles_, start_, start_, still, 0.0195, 0.1),
            particles_);
  const Vector3d shift(0.01, -0.02, 0);
  const Matrix3Xd moved = PredictParticles(
      particles_, start_, start_.colwise() + shift, still, 0.0195, 0.1);
  EXPECT_LT((moved - (particles_.colwise() + shift)).cwiseAbs().maxCoeff(),
            1e-12);
}

TEST_F(PredictParticlesTest, PressMatchesPython) {
  Matrix3Xd end = start_.colwise() + Vector3d(0.003, 0.001, 0);
  end += Vector3d(0.02, -0.01, 0).asDiagonal() * (start_.colwise() - center_);
  const Matrix3Xd out =
      PredictParticles(particles_, start_, end, path_, 0.0195, 0.1);
  EXPECT_LT((out.rowwise().sum() -
             Vector3d(185.05991106392483, 112.50415909718129,
                      55.956477399134926)).norm(), 1e-9);
  EXPECT_LT((out.col(227) - Vector3d(0.41732690986536575, 0.22039381766302973,
                                     0.12625)).norm(), 1e-12);
  ShapeTarget target = ShapeTarget::FromObjFile(
      "examples/deform/targets/groove_d20_x3.obj");
  target.PrepareParticleDistance();
  EXPECT_LT((target.VolumeCentroid() - Vector3d(0.4100000, 0.2500000, 0.1150808)).norm(), 1e-6);
  EXPECT_LT((ShapeTarget(start_).VolumeCentroid() -
             0.5 * (start_.rowwise().minCoeff() + start_.rowwise().maxCoeff()))
                .norm(), 1e-9);
  // The target quadrature and the depth grid differ slightly from Python's.
  EXPECT_NEAR(1e6 * target.ParticleDistance(particles_), 249.676, 2.5);
  EXPECT_NEAR(1e6 * target.ParticleDistance(out), 166.342, 2.5);
}

TEST_F(PredictParticlesTest, PushSlideMatchesPython) {
  // Node motion must not matter for a push once the slide rule is on.
  const Matrix3Xd end = start_.colwise() + Vector3d(0.02, 0, 0);
  const Eigen::Vector2d rule(0.1, 0.016);
  Matrix3Xd path(3, 4);
  for (int i = 0; i < 4; i++) {
    path.col(i) = Vector3d(0.352 + 0.006 * i, 0.25 + 0.002 * i / 3, 0.125);
  }
  Matrix3Xd out =
      PredictParticles(particles_, start_, end, path, 0.0195, 0.1, rule);
  EXPECT_LT((out.rowwise().sum() - Vector3d(183.95598915465376,
                                            112.03066546162825, 56.56))
                .norm(), 1e-9);
  for (int i = 0; i < 4; i++) path(0, i) = 0.352 + 0.038 * i / 3;
  out = PredictParticles(particles_, start_, end, path, 0.0195, 0.1, rule);
  EXPECT_LT((out.rowwise().sum() - Vector3d(188.21055582193884,
                                            112.23845030641782, 56.56))
                .norm(), 1e-9);
  EXPECT_LT((out.col(24) - Vector3d(0.4089504278910241, 0.2475763383100539,
                                    0.12625)).norm(), 1e-12);
  // Presses ignore the rule.
  EXPECT_EQ(PredictParticles(particles_, start_, end, path_, 0.0195, 0.1, rule),
            PredictParticles(particles_, start_, end, path_, 0.0195, 0.1));
}

// T-076.  Reference values from field_predict (flow_field_study.py).
TEST_F(PredictParticlesTest, FlowFieldMatchesPython) {
  const FlowField field{2.28, 3.53, 2.97, 1.01, 1.54, 3.18};
  Matrix3Xd end = start_.colwise() + Vector3d(0.003, 0.001, 0);
  end += Vector3d(0.02, -0.01, 0).asDiagonal() * (start_.colwise() - center_);
  double depth = -1;
  Matrix3Xd out = PredictParticles(particles_, start_, end, path_, 0.0195, 0.1,
                                   field, &depth);
  EXPECT_LT((out.rowwise().sum() - Vector3d(185.4161305375828,
                                            112.55625915024198,
                                            54.629680667022875))
                .norm(), 1e-8);
  EXPECT_NEAR(depth, 0.023091261426819148, 1e-11);
  EXPECT_LT((out.col(227) - Vector3d(0.41747443480554969, 0.22335609264257938,
                                     0.12324945249506467)).norm(), 1e-10);
  Matrix3Xd path(3, 4);
  for (int i = 0; i < 4; i++) {
    path.col(i) = Vector3d(0.352 + 0.006 * i, 0.25 + 0.002 * i / 3, 0.125);
  }
  out = PredictParticles(particles_, start_, end, path, 0.0195, 0.1, field,
                         &depth);
  EXPECT_LT((out.rowwise().sum() - Vector3d(185.20912503464984,
                                            112.46107272745492,
                                            56.570086570637073))
                .norm(), 1e-8);
  EXPECT_NEAR(depth, 0.0030128413002446859, 1e-11);
  EXPECT_LT((out.col(227) - Vector3d(0.41707586283083409, 0.22495552541110267,
                                     0.12625209221059633)).norm(), 1e-10);
  // No contact, no field.
  const Matrix3Xd still = path_.col(0).replicate(1, 3);
  EXPECT_EQ(PredictParticles(particles_, start_, start_, still, 0.0195, 0.1,
                             field, &depth), particles_);
  EXPECT_EQ(depth, 0);
}

// T-090.
TEST_F(PredictParticlesTest, RollerLeavesNoParticleInside) {
  const FlowField field{2.28, 3.53, 2.97, 1.01, 1.54, 3.18};
  const Tool roller(0.0195, 0.02, M_PI / 2);  // axis along y
  double depth = -1, sphere_depth = -1;
  Matrix3Xd down(3, 4);
  for (int i = 0; i < 4; i++) down.col(i) << 0.41, 0.25, 0.175 - 0.008 * i;
  const Matrix3Xd out = PredictParticles(particles_, start_, start_, down,
                                         roller, 0.1, field, &depth);
  const Matrix3Xd sphere = PredictParticles(particles_, start_, start_, down,
                                            0.0195, 0.1, field, &sphere_depth);
  EXPECT_NEAR(depth, sphere_depth, 1e-3);
  int dented = 0, sphere_dented = 0;
  for (int j = 0; j < out.cols(); j++) {
    const Vector3d q = out.col(j) - down.col(3);
    EXPECT_GT((q - roller.AxisPoint(q)).norm(), 0.0195 - 3e-4);
    dented += out(2, j) < particles_(2, j) - 5e-3;
    sphere_dented += sphere(2, j) < particles_(2, j) - 5e-3;
  }
  EXPECT_GT(dented, 1.5 * sphere_dented);
  // A roller of no length is the sphere.
  double same_depth;
  EXPECT_EQ(PredictParticles(particles_, start_, start_, down,
                             Tool(0.0195, 0, 1.0), 0.1, field, &same_depth),
            sphere);
}

// T-079.
TEST(StopAtWallsTest, ParticlesLeaveThroughTheFaceTheyCameFrom) {
  const std::vector<Eigen::AlignedBox3d> walls{
      {Vector3d(0, 1, 0), Vector3d(2, 1.1, 1)}};
  Matrix3Xd before(3, 4), after(3, 4);
  before.col(0) << 1, 0.9, 0.5;  // in front of the wall, pushed far into it
  after.col(0) << 1, 1.08, 0.5;
  before.col(1) << 1, 1.05, 1.2;  // above it
  after.col(1) << 1, 1.05, 0.9;
  before.col(2) << 1, 0.9, 0.5;  // stays in front
  after.col(2) << 1, 0.99, 0.5;
  before.col(3) << 2.1, 1.05, 0.5;  // beside it
  after.col(3) << 1.8, 1.05, 0.5;
  Matrix3Xd expected = after;
  expected(1, 0) = 1;
  expected(2, 1) = 1;
  expected(0, 3) = 2;
  StopAtWalls(walls, before, &after);
  EXPECT_EQ(after, expected);
}

TEST(PointTriangleDistanceTest, RegionsAndBox) {
  Eigen::Matrix3d t;
  t << 0, 1, 0,  //
      0, 0, 1,   //
      0, 0, 0;
  EXPECT_NEAR(PointTriangleDistance(Vector3d(0.2, 0.2, 2), t), 2, 1e-12);
  EXPECT_NEAR(PointTriangleDistance(Vector3d(-1, 0, 0), t), 1, 1e-12);
  EXPECT_NEAR(PointTriangleDistance(Vector3d(1, 1, 0), t), std::sqrt(0.5),
              1e-12);
  const Vector3d lo(0, 0, 0), hi(1, 1, 1);
  EXPECT_NEAR(BoxSignedDistance(Vector3d(0.5, 0.5, 0.9), lo, hi), -0.1, 1e-12);
  EXPECT_NEAR(BoxSignedDistance(Vector3d(2, 0.5, 0.5), lo, hi), 1, 1e-12);
}

}  // namespace
}  // namespace systems
}  // namespace dairlib
