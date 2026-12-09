#include "examples/wuji/fingertips/wuji_fingertip_regrasp.h"

#include "drake/common/text_logging.h"

#include <algorithm>
#include <cmath>

namespace dairlib::wuji {

VectorXd LookaheadTarget(const VectorXd& goal, const VectorXd& x, double angle,
                         double step) {
  VectorXd target = goal;
  const Eigen::Quaterniond current(x[15], x[16], x[17], x[18]);
  const Eigen::Quaterniond final_quat(goal[15], goal[16], goal[17], goal[18]);
  const Eigen::AngleAxisd diff(final_quat * current.inverse());
  const Eigen::Quaterniond sub =
      Eigen::Quaterniond(
          Eigen::AngleAxisd(std::min(diff.angle(), angle), diff.axis())) *
      current;
  target.segment<4>(15) << sub.w(), sub.x(), sub.y(), sub.z();
  const Vector3d to_goal = goal.segment<3>(19) - x.segment<3>(19);
  target.segment<3>(19) =
      x.segment<3>(19) +
      (to_goal.norm() > 1e-12
           ? Vector3d(std::min(step, to_goal.norm()) * to_goal.normalized())
           : Vector3d::Zero());
  return target;
}

double CubeErrorDegrees(const VectorXd& goal, const VectorXd& x) {
  return QuaternionError(goal.segment<4>(15), x.segment<4>(15)) * 180 / M_PI;
}

VectorXd ClipTipVelocities(VectorXd x, double lower, double upper) {
  // State: [15 tips, cube quat, cube pos, 15 tip velocities, ...].
  x.segment<15>(22) = x.segment<15>(22).cwiseMax(lower).cwiseMin(upper);
  return x;
}

FingertipLimits ContainTips(FingertipLimits limits, const VectorXd& x,
                            double margin) {
  for (int f = 0; f < kFingers; ++f)
    for (int axis = 0; axis < 3; ++axis) {
      VectorXd& row = limits.at(f).at(axis);
      row[3] = std::min(row[3], x[3 * f + axis] - margin);
      row[4] = std::max(row[4], x[3 * f + axis] + margin);
    }
  return limits;
}

FingertipLimits TipBoxes(const VectorXd& x, double halfwidth) {
  FingertipLimits limits(kFingers);
  for (int f = 0; f < kFingers; ++f)
    for (int axis = 0; axis < 3; ++axis) {
      VectorXd row = VectorXd::Zero(5);
      row[axis] = 1;
      row[3] = x[3 * f + axis] - halfwidth;
      row[4] = x[3 * f + axis] + halfwidth;
      limits[f].push_back(row);
    }
  return limits;
}

bool StallDetector::Update(double t, double error) {
  history_.emplace_back(t, error);
  double past = NAN, best = error;
  for (const auto& [th, eh] : history_) {
    if (th >= start_ && th <= t - window_) past = eh;
    if (th >= start_) best = std::min(best, eh);
  }
  if (regress_ > 0 && error > best + regress_) return true;
  return !std::isnan(past) && past - error < progress_;
}

// IK-checked contact placement for one finger. Candidates are sphere-center
// placements tangent to a cube face (not the face on the palm), on a 2 mm
// grid inset from the edges. nearest: the reachable candidate closest to
// `home`. ratchet: the reachable candidate maximizing (torque arm, about
// `pivot` and the signed rotation `axis`, of a push into the face) x
// (rotation about that axis it can follow while staying reachable, <= 30
// deg), divided by the height above the palm when `pivot` is the cube center
// (yaw: low pushes do not tip the cube).
// Reachable = per-finger IK within joint limits to 0.5 mm. On success, *q
// holds that finger's joint solution.
bool IkContact(FingertipKinematics* kin, int f, const VectorXd& seed,
               const Vector3d& home, const VectorXd& cube_pose, double radius,
               bool ratchet, const Vector3d& rotation_axis,
               const Vector3d& pivot, Vector3d* best, VectorXd* q,
               FingerCubeClearance* clearance, const ObjectShape& shape,
               double gap, Vector3d* normal,
               const std::vector<Vector3d>& avoid, double separation,
               const Vector3d& face) {
  constexpr double kTol = 5e-4;
  const Eigen::Quaterniond rot(cube_pose[0], cube_pose[1], cube_pose[2],
                               cube_pose[3]);
  const Vector3d center = cube_pose.segment<3>(4);
  const double h = shape.half, inset = .003;
  const bool about_center = (pivot - center).norm() < 1e-9;
  struct Candidate { double key; Vector3d p, surface, n; };
  std::vector<Candidate> candidates;
  for (int axis = 0; axis < 3; ++axis)
    for (int sign : {-1, 1}) {
      const Vector3d n_body = sign * Vector3d::Unit(axis);
      const Vector3d n = rot * n_body;
      if (n.z() < -.7) continue;
      if (!face.isZero() && n.dot(face) < std::cos(M_PI / 4)) continue;
      const int u = (axis + 1) % 3, v = (axis + 2) % 3;
      for (double a = -h + inset; a <= h - inset + 1e-9; a += .002)
        for (double b = -h + inset; b <= h - inset + 1e-9; b += .002) {
          Vector3d c = h * n_body;
          c[u] = a;
          c[v] = b;
          const Vector3d surface = center + rot * c;
          const Vector3d p = surface + (radius + gap) * n;
          if ((p - home).norm() > .05) continue;
          if (ratchet) {
            const double arm = (surface - pivot).cross(-n).dot(rotation_axis);
            if (arm <= 0) continue;
            const double height =
                about_center ? (surface - center).z() + h + .005 : 1.;
            candidates.push_back({-arm / height, p, surface, n});
          } else {
            candidates.push_back({(p - home).norm(), p, surface, n});
          }
        }
    }
  if (shape.sphere) {
    // A push along the normal has no torque about the center: a sphere turns
    // only through friction, whose lever is the distance from the rotation
    // axis. Candidates on a ~2 mm grid over the sphere, not underneath.
    candidates.clear();
    const double step = .002 / h;
    for (double polar = step; polar < M_PI; polar += step)
      for (double azimuth = 0; azimuth < 2 * M_PI;
           azimuth += step / std::max(std::sin(polar), .05)) {
        const Vector3d n(std::sin(polar) * std::cos(azimuth),
                         std::sin(polar) * std::sin(azimuth), std::cos(polar));
        if (n.z() < -.7) continue;
        if (!face.isZero() && n.dot(face) < std::cos(M_PI / 4)) continue;
        const Vector3d surface = center + h * n;
        const Vector3d p = surface + (radius + gap) * n;
        if ((p - home).norm() > .05) continue;
        if (ratchet) {
          const double lever = (surface - pivot).cross(rotation_axis).norm();
          const double height = (pivot - center).norm() < 1e-9
                                    ? (surface - center).z() + h + .005
                                    : 1.;
          candidates.push_back({-lever / height, p, surface, n});
        } else {
          candidates.push_back({(p - home).norm(), p, surface, n});
        }
      }
  }
  std::sort(candidates.begin(), candidates.end(),
            [](const Candidate& x, const Candidate& y) { return x.key < y.key; });
  double best_score = 0;
  int checked = 0;
  // Tuning diagnostic only: why candidates were rejected.
  int rejected_avoid = 0, rejected_ik = 0, rejected_links = 0;
  const bool debug = std::getenv("REGRASP_DEBUG") != nullptr;
  if (debug)
    std::printf("REGRASPDBG finger %d: %zu candidates\n", f, candidates.size());
  for (const auto& c : candidates) {
    // Other fingers' chosen spots: keep the tip spheres apart.
    if (std::any_of(avoid.begin(), avoid.end(), [&](const Vector3d& a) {
          return (a - c.p).norm() < separation;
        })) {
      ++rejected_avoid;
      continue;
    }
    VectorXd qc = seed;
    if (kin->FingerIk(f, c.p, &qc) > kTol) {
      ++rejected_ik;
      continue;
    }
    if (clearance && !clearance->Ok(f, qc, cube_pose)) {
      ++rejected_links;
      continue;
    }
    if (!ratchet) {
      *best = c.p;
      if (normal) *normal = c.n;
      *q = qc;
      return true;
    }
    if (++checked > 40) break;
    double travel = 0;
    VectorXd qa = qc;
    for (double alpha = 2 * M_PI / 180; alpha <= 30 * M_PI / 180 + 1e-9;
         alpha += 2 * M_PI / 180) {
      const Vector3d moved =
          pivot + Eigen::AngleAxisd(alpha, rotation_axis) * (c.p - pivot);
      if (kin->FingerIk(f, moved, &qa) > kTol) break;
      travel = alpha;
    }
    if (travel < 6 * M_PI / 180) continue;
    const double score = -c.key * travel;
    if (score > best_score) {
      best_score = score;
      *best = c.p;
      if (normal) *normal = c.n;
      *q = qc;
    }
  }
  if (debug)
    std::printf("REGRASPDBG finger %d: rejected separation %d, IK %d, links %d\n",
                f, rejected_avoid, rejected_ik, rejected_links);
  return best_score > 0;
}

namespace {
// One finger's waypoints from p0 to pt: back off radially by `clearance`,
// arc about the object's vertical axis at a radius that clears its corners
// (a straight move between faces would cut through the object), back-off
// point of the target, target.
std::vector<Vector3d> FingerWaypoints(const Vector3d& center, const Vector3d& p0,
                                      const Vector3d& pt, double clearance,
                                      double clear_radius) {
  const Vector3d b1 = p0 + clearance * (p0 - center).normalized();
  const Vector3d b2 = pt + clearance * (pt - center).normalized();
  std::vector<Vector3d> points{b1};
  const double a1 = std::atan2(b1.y() - center.y(), b1.x() - center.x());
  const double a2 = std::atan2(b2.y() - center.y(), b2.x() - center.x());
  const double da = std::remainder(a2 - a1, 2 * M_PI);
  const double r1 = (b1 - center).head<2>().norm();
  const double r2 = (b2 - center).head<2>().norm();
  for (double s : {.25, .5, .75}) {
    const double angle = a1 + s * da;
    const double radius = std::max(clear_radius, (1 - s) * r1 + s * r2);
    points.push_back(Vector3d(center.x() + radius * std::cos(angle),
                              center.y() + radius * std::sin(angle),
                              (1 - s) * b1.z() + s * b2.z()));
  }
  points.push_back(b2);
  points.push_back(pt);
  return points;
}
double ClearRadius(const ObjectShape& shape) {
  return (shape.sphere ? shape.half : std::sqrt(2.) * shape.half) +
         kTipRadius + .003;
}
// 15 x 7: every finger moves at once along its FingerWaypoints.
MatrixXd RepositionPath(const VectorXd& x, const VectorXd& targets,
                        double clearance, const ObjectShape& shape) {
  const Vector3d center = x.segment<3>(19);
  MatrixXd path(15, 7);
  for (int f = 0; f < kFingers; ++f) {
    const auto points =
        FingerWaypoints(center, x.segment<3>(3 * f), targets.segment<3>(3 * f),
                        clearance, ClearRadius(shape));
    path.block<3, 1>(3 * f, 0) = x.segment<3>(3 * f);
    for (int k = 0; k < 6; ++k) path.block<3, 1>(3 * f, k + 1) = points[k];
  }
  return path;
}
}  // namespace

MatrixXd SequentialPath(const VectorXd& x, const VectorXd& targets,
                        double clearance, const ObjectShape& shape) {
  const Vector3d center = x.segment<3>(19);
  VectorXd current = x.head(15);
  std::vector<VectorXd> knots{current};
  for (int f = 0; f < kFingers; ++f) {
    const Vector3d p0 = current.segment<3>(3 * f), pt = targets.segment<3>(3 * f);
    if ((pt - p0).norm() < 1e-3) continue;
    for (const Vector3d& p :
         FingerWaypoints(center, p0, pt, clearance, ClearRadius(shape))) {
      current.segment<3>(3 * f) = p;
      knots.push_back(current);
    }
  }
  MatrixXd path(15, knots.size());
  for (size_t k = 0; k < knots.size(); ++k) path.col(k) = knots[k];
  return path;
}

MatrixXd FlattenCurlPath(FingertipKinematics* kin, const VectorXd& q_now,
                         const VectorXd& q_target, const VectorXd& targets,
                         const VectorXd& x, double clearance, int knots,
                         FingerCubeClearance* collision, MatrixXd* joint_path) {
  // Joints per finger: flexion, abduction, then two more flexion joints.
  VectorXd flat = q_now;
  for (int f = 0; f < kFingers; ++f)
    for (int j : {0, 2, 3}) flat[4 * f + j] = 0;
  VectorXd pre = q_target;
  for (int f = 0; f < kFingers; ++f) {
    const Vector3d t = targets.segment<3>(3 * f);
    const Vector3d out = (t - x.segment<3>(19)).normalized();
    for (double d = clearance; d <= clearance + .015 + 1e-9; d += .005) {
      VectorXd trial = pre;
      kin->FingerIk(f, t + d * out, &trial);
      bool clear = true;
      for (int k = 0; collision && clear && k <= 10; ++k) {
        const double s = k / 10.;
        clear = collision->Distance(f, (1 - s) * flat + s * trial,
                                    x.segment<7>(15)) > 1e-3;
      }
      pre.segment<4>(4 * f) = trial.segment<4>(4 * f);
      if (clear) break;
    }
  }
  MatrixXd joints(20, 2 + 2 * knots);
  joints.col(0) = q_now;
  for (int k = 1; k <= knots; ++k) {
    const double s = double(k) / knots;
    joints.col(k) = (1 - s) * q_now + s * flat;
    joints.col(knots + k) = (1 - s) * flat + s * pre;
  }
  joints.col(2 * knots + 1) = q_target;
  MatrixXd path(15, joints.cols());
  for (int k = 0; k < joints.cols(); ++k) path.col(k) = kin->Positions(joints.col(k));
  path.col(2 * knots + 1) = targets;
  if (joint_path) *joint_path = joints;
  return path;
}

RegraspPlan PlanRegrasp(FingertipKinematics* kin, const VectorXd& seed,
                        const VectorXd& homes, const VectorXd& x,
                        const VectorXd& goal, const std::string& mode,
                        double clearance, double max_reach,
                        FingerCubeClearance* collision,
                        const ObjectShape& shape, double gap,
                        double separation, const Vector3d& thumb_face,
                        double contact_gap) {
  const VectorXd cube_pose = x.segment<7>(15);
  const Vector3d center = cube_pose.tail<3>();
  const Eigen::Quaterniond cq(x[15], x[16], x[17], x[18]);
  const Eigen::Quaterniond gq(goal[15], goal[16], goal[17], goal[18]);
  const Eigen::AngleAxisd d(gq * cq.inverse());
  // Signed rotation axis toward the goal; the pivot is the cube center for a
  // rotation about the vertical (yaw), else the bottom edge the cube tips
  // over (the cube's top moves along axis x z).
  const Vector3d axis = (d.angle() >= 0 ? 1. : -1.) * d.axis();
  Vector3d pivot = center;
  const Vector3d tip = axis.cross(Vector3d::UnitZ());
  if (tip.norm() > .5)
    pivot = center + shape.half * (tip.normalized() - Vector3d::UnitZ());
  RegraspPlan plan;
  plan.targets.resize(15);
  plan.placed.resize(kFingers);
  VectorXd q_new = seed;
  std::array<Vector3d, 5> normals;
  std::vector<Vector3d> chosen;  // Spots already given to earlier fingers.
  for (int f = 0; f < kFingers; ++f) {
    Vector3d target;
    VectorXd qf;
    // A face-restricted thumb braces that face: its reachable patch there is
    // too small to follow a ratchet's rotation, so it takes the reachable
    // spot nearest its home.
    const bool ratchet = mode == "ratchet" && !(f == 0 && !thumb_face.isZero());
    plan.placed[f] =
        IkContact(kin, f, seed, homes.segment<3>(3 * f), cube_pose, kTipRadius,
                  ratchet, axis, pivot, &target, &qf, collision,
                  shape, gap, &normals[f], chosen, separation,
                  f == 0 ? thumb_face : Vector3d::Zero());
    // No reachable spot on that face (e.g. a corner faces it): the reachable
    // spot nearest the thumb's home on any face.
    if (!plan.placed[f] && f == 0 && !thumb_face.isZero())
      plan.placed[f] =
          IkContact(kin, f, seed, homes.segment<3>(3 * f), cube_pose, kTipRadius,
                    false, axis, pivot, &target, &qf, collision, shape, gap,
                    &normals[f], chosen, separation);
    // The sphere model only approximates the link: slide the target along
    // its normal until the finger's real geometry is `contact_gap` off.
    if (plan.placed[f] && contact_gap > 0 && collision) {
      double best_error = 1e9;
      Vector3d best_target = target;
      VectorXd best_q = qf;
      for (double s = -.008; s <= .012 + 1e-9; s += .001) {
        VectorXd qs = qf;
        if (kin->FingerIk(f, target + s * normals[f], &qs) > 5e-4) continue;
        const double error =
            std::abs(collision->Distance(f, qs, cube_pose) - contact_gap);
        if (error < best_error) {
          best_error = error;
          best_target = target + s * normals[f];
          best_q = qs;
        }
      }
      target = best_target;
      qf = best_q;
    }
    if (plan.placed[f]) chosen.push_back(target);
    if (!plan.placed[f]) {  // Retract, if reachable; otherwise stay.
      const Vector3d p0 = x.segment<3>(3 * f);
      target = p0 + clearance * (p0 - center).normalized();
      qf = seed;
      if (kin->FingerIk(f, target, &qf) > 5e-4) {
        target = p0;
        qf = seed;
        kin->FingerIk(f, target, &qf);
      }
    }
    plan.targets.segment<3>(3 * f) = target;
    q_new.segment<4>(4 * f) = qf.segment<4>(4 * f);
  }
  plan.limits = FingertipWorkspace(kin, q_new, max_reach);
  plan.path = RepositionPath(x, plan.targets, clearance, shape);
  plan.q = q_new;
  plan.contacts = plan.targets;
  plan.normals.resize(15);
  for (int f = 0; f < kFingers; ++f) {
    if (plan.placed[f])
      plan.contacts.segment<3>(3 * f) -=
          (contact_gap > 0 ? contact_gap : gap) * normals[f];
    plan.normals.segment<3>(3 * f) =
        plan.placed[f] ? normals[f]
                       : Vector3d((plan.targets.segment<3>(3 * f) - center).normalized());
  }
  return plan;
}

RegraspPlan PlanFlatCurl(FingertipKinematics* kin, FingerCubeClearance* collision,
                         const VectorXd& q_now, const VectorXd& x,
                         const VectorXd& seed, const VectorXd& grasp_spots,
                         const VectorXd& grasp_cube, double contact_gap,
                         double margin, double speed, MatrixXd* joints,
                         VectorXd* durations, const Vector3d& thumb_face,
                         const Vector3d& pinky_face, const RegraspPlan* spots,
                         double torque_offset, const FingertipLimits* boxes,
                         double joint_margin) {
  // With `boxes`, spots lie in each finger's box (C3's workspace).
  const auto inside = [&](int g, const Vector3d& p) {
    if (!boxes) return true;
    for (int axis = 0; axis < 3; ++axis) {
      const VectorXd& row = boxes->at(g).at(axis);
      if (p[axis] < row[3] - 1e-9 || p[axis] > row[4] + 1e-9) return false;
    }
    return true;
  };
  // Only curled-in postures in each finger's lane: in this plan's IK
  // (restored on return) every finger's last two joints stay >= 0 and
  // (without boxes) its abduction within 0.3 rad of the grasp's, so no
  // finger is placed bent back or swept into a neighbor.
  struct LaneLimits {
    FingertipKinematics* kin;
    VectorXd lower, upper;
    LaneLimits(FingertipKinematics* k, const VectorXd& grasp, bool lanes,
               double margin)
        : kin(k), lower(k->lower), upper(k->upper) {
      for (int f = 0; f < kFingers; ++f) {
        for (int j : {2, 3})
          kin->lower[4 * f + j] =
              std::min(std::max(kin->lower[4 * f + j], 0.), kin->upper[4 * f + j]);
        for (int j = 4 * f; j < 4 * f + 4; ++j) {
          const double middle = (kin->lower[j] + kin->upper[j]) / 2;
          kin->lower[j] = std::min(kin->lower[j] + margin, middle);
          kin->upper[j] = std::max(kin->upper[j] - margin, middle);
        }
        if (!lanes) continue;
        const int a = 4 * f + 1;
        const double spread = .3;
        kin->lower[a] = std::clamp(grasp[a] - spread, lower[a], upper[a]);
        kin->upper[a] = std::clamp(grasp[a] + spread, lower[a], upper[a]);
      }
    }
    ~LaneLimits() {
      kin->lower = lower;
      kin->upper = upper;
    }
  // With boxes, the boxes keep the fingers apart, and postures keep the
  // boxes' slack (joint_margin) from every joint limit.
  } lanes(kin, seed, !boxes, boxes ? joint_margin : 0.);
  const VectorXd cube_pose = x.segment<7>(15);
  const Vector3d center = cube_pose.tail<3>();
  const Eigen::Matrix3d rot =
      Eigen::Quaterniond(x[15], x[16], x[17], x[18]).normalized().toRotationMatrix();
  const double half = kCubeSize / 2, inset = .004;
  const Eigen::Matrix3d grasp_rot =
      Eigen::Quaterniond(grasp_cube[0], grasp_cube[1], grasp_cube[2], grasp_cube[3])
          .normalized()
          .toRotationMatrix();
  const auto with = [&](int f, const VectorXd& base, const VectorXd& finger_q) {
    VectorXd q = base;
    q.segment<4>(4 * f) = finger_q.segment<4>(4 * f);
    return q;
  };
  const auto leg = [&](int f, const VectorXd& a, const VectorXd& b, double from,
                       double to) {
    double closest = 1e9;
    for (int k = 0; k <= 12; ++k) {
      const double s = from + (to - from) * k / 12.;
      closest = std::min(closest, collision->Distance(f, a + s * (b - a), cube_pose));
    }
    return closest;
  };
  // 1. Flat.
  VectorXd flat = q_now;
  for (int f = 0; f < kFingers; ++f)
    for (int j : {0, 2, 3}) flat[4 * f + j] = 0;
  {
    double best = collision->Distance(0, flat, cube_pose);
    VectorXd trial = flat;
    for (int k = 0; k <= 12; ++k) {
      trial[0] = kin->lower[0] + (kin->upper[0] - kin->lower[0]) * k / 12.;
      const double d = collision->Distance(0, trial, cube_pose);
      if (d > best) {
        best = d;
        flat[0] = trial[0];
      }
    }
  }
  RegraspPlan plan;
  plan.targets.resize(15);
  plan.contacts.resize(15);
  plan.normals.resize(15);
  plan.placed.assign(kFingers, false);
  plan.q = flat;
  // 0. Retract: each tip backs 6 mm off the cube along the outward normal
  // at its nearest cube point, so flattening does not drag the cube.
  VectorXd retract = q_now;
  {
    const VectorXd tips = kin->Positions(q_now);
    for (int f = 0; f < kFingers; ++f) {
      const Vector3d local = rot.transpose() * (tips.segment<3>(3 * f) - center);
      Vector3d out = local - local.cwiseMax(-half).cwiseMin(half);
      if (out.norm() < 1e-6) {
        int i = 0;
        local.cwiseAbs().maxCoeff(&i);
        out = Vector3d::Unit(i) * (local[i] > 0 ? 1. : -1.);
      }
      VectorXd qr = q_now;
      const Vector3d goal = tips.segment<3>(3 * f) + .006 * (rot * out.normalized());
      if (kin->FingerIk(f, goal, &qr) < 2e-3 &&
          collision->Distance(f, qr, cube_pose) >
              collision->Distance(f, q_now, cube_pose))
        retract.segment<4>(4 * f) = qr.segment<4>(4 * f);
    }
  }
  MatrixXd knots = q_now.replicate(1, 5);
  knots.col(1) = retract;
  // The fingers with a preferred face (thumb, pinky) pick their spots first.
  for (int f : {0, 4, 1, 2, 3}) {
    const double start = collision->Distance(f, q_now, cube_pose);
    if (leg(f, retract, with(f, retract, flat), 0, 1) < std::min(start, margin) - 5e-4)
      std::printf("flat-curl: finger %d's flatten leg passes closer to the cube "
                  "than it started\n", f);
    // 2. The grasp contact (the face the grasp sphere touches, and the spot's
    // offset from that face's center), moved to the current face whose normal
    // is closest to the grasp face's.
    const Vector3d grasp_b =
        grasp_rot.transpose() * (grasp_spots.segment<3>(3 * f) - grasp_cube.tail<3>());
    int grasp_axis = 0;
    grasp_b.cwiseAbs().maxCoeff(&grasp_axis);
    // A preferred face (thumb, pinky) replaces the grasp face; the pinky aims
    // at that face's center.
    const Vector3d preferred = f == 0 ? thumb_face : f == 4 ? pinky_face : Vector3d::Zero();
    const Vector3d grasp_normal =
        !preferred.isZero()
            ? preferred
            : Vector3d(grasp_rot.col(grasp_axis) * (grasp_b[grasp_axis] > 0 ? 1. : -1.));
    Vector3d offset_b = grasp_b;
    offset_b[grasp_axis] = 0;
    const Vector3d offset =
        f == 4 && !preferred.isZero() ? Vector3d::Zero()
                                      : Vector3d(grasp_rot * offset_b);  // Along the face.
    Vector3d target, normal_used, normal = grasp_normal, surface = center;
    VectorXd qf = with(f, flat, seed);
    bool reached = false;
    double ik_error = NAN;
    // Spots keep the grasp's finger order across the hand (index at +x
    // through pinky at -x) and 13 mm apart, so fingers do not cross.
    const auto apart = [&](const Vector3d& p) {
      for (int g = 0; g < kFingers; ++g) {
        if (g == f || !plan.placed[g]) continue;
        const Vector3d other = plan.targets.segment<3>(3 * g);
        if ((p - other).norm() < .013) return false;
        if (g >= 1 && f >= 1 && (g - f) * (p.x() - other.x()) < .002) return false;
      }
      return true;
    };
    if (boxes) {
      // In-box spots: a sphere center one radius + contact_gap off a face
      // (not the palm's; faces within 45 degrees of the preferred or grasp
      // face first), in the finger's box, nearest the wanted spot (the
      // preferred face's center, plus torque_offset across it; else the grasp
      // offset), not crossing a placed finger, reached curled with the
      // finger's other links clear. Else the in-box point nearest
      // that distance off the cube, so every tip starts in its box.
      const double standoff = kin->radius + contact_gap;
      int face_axis = 0;
      double face_sign = 1, best_alignment = -2;
      for (int i = 0; i < 3; ++i)
        for (double sg : {-1., 1.}) {
          const Vector3d n = sg * rot.col(i);
          if (n.z() < -.7) continue;
          if (n.dot(grasp_normal) > best_alignment) {
            best_alignment = n.dot(grasp_normal);
            face_axis = i;
            face_sign = sg;
          }
        }
      const Vector3d face_n = face_sign * rot.col(face_axis);
      const Vector3d across = Vector3d::UnitZ().cross(face_n);
      const Vector3d along =
          !preferred.isZero()
              ? Vector3d(torque_offset != 0 && across.norm() > .1
                             ? Vector3d(torque_offset * across.normalized())
                             : Vector3d::Zero())
              : Vector3d(grasp_rot * offset_b - (grasp_rot * offset_b).dot(face_n) * face_n);
      const Vector3d wanted = center + half * face_n + along + standoff * face_n;
      struct Spot { double key; Vector3d p, n; };
      std::vector<Spot> candidates;
      for (int i = 0; i < 3; ++i)
        for (double sg : {-1., 1.}) {
          const Vector3d n = sg * rot.col(i);
          if (n.z() < -.7) continue;
          const bool off_face = n.dot(grasp_normal) < std::cos(M_PI / 4);
          const int u = (i + 1) % 3, v = (i + 2) % 3;
          // 1 mm: an in-band box's height range can be ~1-2 mm tall.
          for (double s1 = -half + inset; s1 <= half - inset + 1e-9; s1 += .001)
            for (double s2 = -half + inset; s2 <= half - inset + 1e-9; s2 += .001) {
              Vector3d c_b = Vector3d::Zero();
              c_b[i] = sg * half; c_b[u] = s1; c_b[v] = s2;
              const Vector3d p = center + rot * c_b + standoff * n;
              if (inside(f, p))
                candidates.push_back({(off_face ? 1. : 0.) + (p - wanted).norm(), p, n});
            }
        }
      std::sort(candidates.begin(), candidates.end(),
                [](const Spot& l, const Spot& r) { return l.key < r.key; });
      int crossing = 0, unreachable = 0, colliding = 0;
      for (const auto& spot : candidates) {
        if (!apart(spot.p)) { ++crossing; continue; }
        VectorXd qs = with(f, flat, seed);
        if (kin->FingerIk(f, spot.p, &qs) > 1e-3) { ++unreachable; continue; }
        if (!collision->Ok(f, qs, cube_pose)) { ++colliding; continue; }
        target = spot.p;
        normal_used = normal = spot.n;
        qf = qs;
        reached = true;
        break;
      }
      if (!reached) {
        std::printf("flat-curl: finger %d's %zu in-box face spots: %d crossing, "
                    "%d unreachable, %d colliding; it hovers in its box\n",
                    f, candidates.size(), crossing, unreachable, colliding);
        // The reachable in-box point nearest `standoff` off the cube.
        double best = 1e9;
        const auto& box = boxes->at(f);
        for (double px = box[0][3]; px <= box[0][4] + 1e-9; px += .002)
          for (double py = box[1][3]; py <= box[1][4] + 1e-9; py += .002)
            for (double pz = box[2][3]; pz <= box[2][4] + 1e-9; pz += .001) {
              const Vector3d p(px, py, pz);
              const Vector3d local = rot.transpose() * (p - center);
              const Vector3d out = local - local.cwiseMax(-half).cwiseMin(half);
              const double key = std::abs(out.norm() - standoff);
              if (out.norm() < standoff - 1e-9 || key >= best || !apart(p)) continue;
              VectorXd qs = with(f, flat, seed);
              if (kin->FingerIk(f, p, &qs) > 1e-3) continue;
              best = key;
              target = p;
              normal_used = normal = rot * out.normalized();
              qf = qs;
              reached = true;
            }
      }
    } else {
      int axis = 0;
      double sign = 1, best_alignment = -2;
      for (int i = 0; i < 3; ++i)
        for (double sg : {-1., 1.}) {
          const Vector3d n = sg * rot.col(i);
          if (n.z() < -.7) continue;  // The palm face.
          if (n.dot(grasp_normal) > best_alignment) {
            best_alignment = n.dot(grasp_normal);
            axis = i;
            sign = sg;
          }
        }
      // A turning finger takes the side face whose turning spot sticks out
      // farthest toward the finger (as the cube turns, the next face's).
      if (!preferred.isZero() && torque_offset != 0) {
        double best_reach = -1e9;
        for (int i = 0; i < 3; ++i)
          for (double sg : {-1., 1.}) {
            const Vector3d n = sg * rot.col(i);
            if (std::abs(n.z()) > .7) continue;
            const Vector3d spot = half * n + torque_offset * Vector3d::UnitZ().cross(n);
            if (spot.dot(preferred) > best_reach) {
              best_reach = spot.dot(preferred);
              axis = i;
              sign = sg;
            }
          }
      }
      const Vector3d face_normal = sign * rot.col(axis);
      normal = face_normal;
      // A preferred-face finger (thumb, pinky) pushes torque_offset (signed)
      // along z x n from the face's center, so its normal force turns the cube
      // about z (torque = force * offset) rather than only squeezing it.
      const Vector3d across = Vector3d::UnitZ().cross(face_normal);
      const bool turning = !preferred.isZero() && torque_offset != 0 && across.norm() > .1;
      Vector3d spot_b =
          turning ? Vector3d(rot.transpose() * (torque_offset * across.normalized()))
                  : Vector3d(rot.transpose() * (offset - offset.dot(normal) * normal));
      for (int i = 0; i < 3; ++i)
        spot_b[i] = i == axis ? sign * half
                              : std::clamp(spot_b[i], -half + inset, half - inset);
      surface = center + rot * spot_b;
      // Spots from another plan (e.g. the ratchet planner's), where it placed
      // the finger: its contact (a sphere center touching the cube) and normal.
      if (spots && spots->placed[f] && !turning) {
        normal = spots->normals.segment<3>(3 * f);
        surface = Vector3d(spots->contacts.segment<3>(3 * f)) - kTipRadius * normal;
      }
      normal_used = normal;
      qf = with(f, flat, seed);
      target = surface + kTipRadius * normal;
      // Crude spots: the nearest reachable point within 3 mm will do (8 mm on
      // a preferred face: near it, the finger can still press it).
      ik_error = kin->FingerIk(f, target, &qf);
      reached = ik_error <= (preferred.isZero() ? 3e-3 : 8e-3);
      if (reached) target = kin->Positions(qf).segment<3>(3 * f);
      if (reached && (!apart(target) || !inside(f, target))) reached = false;
      if (!reached) {
        // The nearest reachable, non-crossing spot on any face but the palm's
        // (3 mm grid, inset from the edges), the finger's other links clear.
        struct Spot { double distance; Vector3d p, n; };
        std::vector<Spot> spots;
        for (int i = 0; i < 3; ++i)
          for (double sg : {-1., 1.}) {
            const Vector3d n = sg * rot.col(i);
            if (n.z() < -.7) continue;
            const int u = (i + 1) % 3, v = (i + 2) % 3;
            for (double a = -half + inset; a <= half - inset + 1e-9; a += .003)
              for (double b = -half + inset; b <= half - inset + 1e-9; b += .003) {
                Vector3d c_b = Vector3d::Zero();
                c_b[i] = sg * half; c_b[u] = a; c_b[v] = b;
                const Vector3d p = center + rot * c_b + kTipRadius * n;
                spots.push_back({(p - target).norm(), p, n});
              }
          }
        // With a preferred face, its spots come first.
        const auto off_face = [&](const Spot& s) {
          return !preferred.isZero() && s.n.dot(preferred) < std::cos(M_PI / 4);
        };
        std::sort(spots.begin(), spots.end(), [&](const Spot& l, const Spot& r) {
          if (off_face(l) != off_face(r)) return off_face(r);
          return l.distance < r.distance;
        });
        int crossing = 0, unreachable = 0, colliding = 0, outside = 0;
        for (const auto& spot : spots) {
          if (!apart(spot.p)) { ++crossing; continue; }
          VectorXd qs = with(f, flat, seed);
          if (kin->FingerIk(f, spot.p, &qs) > 3e-3) { ++unreachable; continue; }
          const Vector3d p = kin->Positions(qs).segment<3>(3 * f);
          if (!apart(p)) { ++crossing; continue; }
          if (!inside(f, p)) { ++outside; continue; }
          if (!collision->Ok(f, qs, cube_pose)) { ++colliding; continue; }
          target = p;
          normal_used = spot.n;
          qf = qs;
          reached = true;
          break;
        }
        if (!reached)
          std::printf("flat-curl: finger %d's grid spots: %d crossing, %d unreachable, "
                      "%d outside its box, %d colliding\n", f, crossing, unreachable,
                      outside, colliding);
      }
      plan.normals.segment<3>(3 * f) = normal_used;
      if (reached && contact_gap > 0) {
        double best_error = 1e9;
        Vector3d best_target = target;
        VectorXd best_q = qf;
        for (double s = -.008; s <= .012 + 1e-9; s += .001) {
          VectorXd qs = qf;
          if (kin->FingerIk(f, target + s * normal_used, &qs) > 3e-3 ||
              !inside(f, kin->Positions(qs).segment<3>(3 * f)))
            continue;
          const double error =
              std::abs(collision->Distance(f, qs, cube_pose) - contact_gap);
          if (error < best_error) {
            best_error = error;
            best_target = kin->Positions(qs).segment<3>(3 * f);
            best_q = qs;
          }
        }
        target = best_target;
        qf = best_q;
      }
    }
    knots.block<4, 1>(4 * f, 2) = flat.segment<4>(4 * f);
    if (!reached) {  // Stays flat.
      std::printf("flat-curl: finger %d has no reachable spot (grasp spot IK misses "
                  "by %.1f mm; spot %.3f %.3f %.3f from the cube center, normal %.2f "
                  "%.2f %.2f), it stays flat\n",
                  f, 1e3 * ik_error, (surface - center).x(), (surface - center).y(),
                  (surface - center).z(), normal.x(), normal.y(), normal.z());
      knots.block<4, 1>(4 * f, 3) = flat.segment<4>(4 * f);
      knots.block<4, 1>(4 * f, 4) = flat.segment<4>(4 * f);
      plan.targets.segment<3>(3 * f) = kin->Positions(flat).segment<3>(3 * f);
      plan.contacts.segment<3>(3 * f) = plan.targets.segment<3>(3 * f);
      continue;
    }
    plan.placed[f] = true;
    plan.targets.segment<3>(3 * f) = target;
    plan.contacts.segment<3>(3 * f) = target - contact_gap * normal_used;
    plan.q.segment<4>(4 * f) = qf.segment<4>(4 * f);
    // 3. Curl: straight to the spot, else via a pre-contact posture.
    const VectorXd a = with(f, flat, flat), b = with(f, flat, qf);
    VectorXd pre = (a + b) / 2;
    // The thumb's base sits at the cube's corner: it only stays out of it.
    const double clear = f == 0 ? 0. : margin;
    if (boxes) {
      // Approach along the ray from the cube's center through the spot: curl
      // to a pre-contact point 1-3.5 cm out on it, then move in.
      const Vector3d ray = (target - center).normalized();
      bool found = false;
      VectorXd fallback;
      for (double offset : {.015, .025, .035, .01}) {
        VectorXd qp = qf;
        if (kin->FingerIk(f, target + offset * ray, &qp) > 1e-3) continue;
        const VectorXd p = with(f, flat, qp);
        if (!fallback.size()) fallback = p;
        if (leg(f, a, p, 0, 1) >= clear && leg(f, p, b, 0, .8) >= -5e-4) {
          pre = p;
          found = true;
          break;
        }
      }
      if (!found && fallback.size()) pre = fallback;
      if (!found)
        std::printf("flat-curl: finger %d's ray approach passes within %.1f mm of "
                    "the cube\n", f, 1e3 * clear);
    } else if (leg(f, a, b, 0, .8) < clear) {
      bool found = false;
      for (double offset : {.01, .02, .03}) {
        VectorXd qp = qf;
        if (kin->FingerIk(f, target + offset * normal_used, &qp) > 1e-3) continue;
        const VectorXd p = with(f, flat, qp);
        if (leg(f, a, p, 0, 1) >= clear && leg(f, p, b, 0, .8) >= -5e-4) {
          pre = p;
          found = true;
          break;
        }
      }
      if (!found)
        std::printf("flat-curl: finger %d's curl passes within %.1f mm of the cube\n",
                    f, 1e3 * clear);
    }
    knots.block<4, 1>(4 * f, 3) = pre.segment<4>(4 * f);
    knots.block<4, 1>(4 * f, 4) = qf.segment<4>(4 * f);
  }
  *joints = knots;
  durations->resize(4);
  for (int k = 0; k < 4; ++k)
    (*durations)[k] =
        std::max(.15, (knots.col(k + 1) - knots.col(k)).cwiseAbs().maxCoeff() /
                          (k == 3 ? speed / 2 : speed));
  plan.path = kin->Positions(knots.col(4)).replicate(1, 2);
  return plan;
}

MatrixXd JointRepositionPath(FingertipKinematics* kin,
                             FingerCubeClearance* collision,
                             const VectorXd& q_now, const RegraspPlan& plan,
                             const VectorXd& x, double margin, double speed,
                             VectorXd* durations) {
  const VectorXd cube_pose = x.segment<7>(15);
  const Vector3d center = cube_pose.tail<3>();
  // Knots: start, retracted, via (open finger or the transfer's midpoint),
  // pre-contact, target.
  MatrixXd knots = q_now.replicate(1, 5);
  VectorXd flat = q_now;
  for (int f = 0; f < kFingers; ++f)
    for (int j : {0, 2, 3}) flat[4 * f + j] = 0;
  const auto with = [&](int f, const VectorXd& finger_q) {
    VectorXd q = q_now;
    q.segment<4>(4 * f) = finger_q.segment<4>(4 * f);
    return q;
  };
  // Smallest distance of finger f's links to the cube along a joint line.
  const auto leg = [&](int f, const VectorXd& a, const VectorXd& b) {
    double closest = 1e9;
    for (int k = 0; k <= 12; ++k)
      closest = std::min(closest, collision->Distance(f, with(f, a + k / 12. * (b - a)),
                                                      cube_pose));
    return closest;
  };
  for (int f = 0; f < kFingers; ++f) {
    const double clear = f == 0 ? 0. : margin;
    const Vector3d tip = kin->Positions(q_now).segment<3>(3 * f);
    const Vector3d target = plan.targets.segment<3>(3 * f);
    const Vector3d normal = plan.normals.segment<3>(3 * f);
    const double start = collision->Distance(f, q_now, cube_pose);
    bool found = false;
    // Why the last candidate failed (reported if none is clear).
    const char* reason = "retract IK";
    // Retract candidates: the tip 1-3 cm away from the object's center, then
    // (when unreachable, e.g. a tip on top) the finger 30-100% opened.
    for (int r = 0; r < 6; ++r) {
      VectorXd q_ret = q_now;
      reason = "retract IK";
      if (r < 3) {
        if (kin->FingerIk(f, tip + .01 * (r + 1) * (tip - center).normalized(), &q_ret) >
            1e-3)
          continue;
      } else {
        const double open = std::array<double, 3>{.3, .6, 1.}[r - 3];
        q_ret.segment<4>(4 * f) += open * (flat - q_now).segment<4>(4 * f);
      }
      // Leaving the start: no deeper into the cube than it began.
      reason = "retract collides";
      if (collision->Distance(f, with(f, q_ret), cube_pose) < clear ||
          leg(f, q_now, q_ret) < std::min(start, clear) - 5e-4)
        continue;
      // Pre-contact candidates: 1-3 cm off the target along its normal, then
      // the target posture 30% or 60% opened (the approach curls in).
      for (int p = 0; p < 5; ++p) {
        VectorXd q_pre = plan.q;
        reason = "pre-contact IK";
        if (p < 3) {
          if (kin->FingerIk(f, target + .01 * (p + 1) * normal, &q_pre) > 1e-3) continue;
        } else {
          q_pre.segment<4>(4 * f) +=
              (p == 3 ? .3 : .6) * (flat - plan.q).segment<4>(4 * f);
        }
        // The target itself may touch (IkContact allows the distal link 1 mm).
        reason = "approach collides";
        if (leg(f, q_pre, plan.q) <
            std::min(collision->Distance(f, with(f, plan.q), cube_pose), 0.) - 5e-4)
          continue;
        reason = "transfer collides";
        VectorXd via = (q_ret + q_pre) / 2;
        bool clear_transfer = leg(f, q_ret, q_pre) >= clear;
        if (!clear_transfer) {
          via = q_ret;
          via.segment<4>(4 * f) = flat.segment<4>(4 * f);
          clear_transfer = leg(f, q_ret, via) >= clear && leg(f, via, q_pre) >= clear;
        }
        if (!clear_transfer) continue;
        knots.block<4, 1>(4 * f, 1) = q_ret.segment<4>(4 * f);
        knots.block<4, 1>(4 * f, 2) = via.segment<4>(4 * f);
        knots.block<4, 1>(4 * f, 3) = q_pre.segment<4>(4 * f);
        knots.block<4, 1>(4 * f, 4) = plan.q.segment<4>(4 * f);
        found = true;
        break;
      }
      if (found) break;
    }
    if (!found)
      std::printf("joint reposition: no clear path for finger %d (%s), it holds\n",
                  f, reason);
  }
  durations->resize(4);
  for (int k = 0; k < 4; ++k)
    (*durations)[k] = std::max(
        .12, (knots.col(k + 1) - knots.col(k)).cwiseAbs().maxCoeff() / speed);
  return knots;
}

RegraspPlan PlanGraspReturn(FingertipKinematics* kin, const VectorXd& seed,
                            const VectorXd& grasp_tips,
                            const VectorXd& grasp_cube, const VectorXd& x,
                            double clearance, double max_reach,
                            const ObjectShape& shape) {
  const Eigen::Quaterniond q0(grasp_cube[0], grasp_cube[1], grasp_cube[2],
                              grasp_cube[3]);
  const Eigen::Quaterniond q1(x[15], x[16], x[17], x[18]);
  const Eigen::Quaterniond carry = q1.normalized() * q0.normalized().conjugate();
  RegraspPlan plan;
  plan.targets.resize(15);
  plan.placed.resize(kFingers);
  VectorXd q_new = seed;
  for (int f = 0; f < kFingers; ++f) {
    const Vector3d offset = grasp_tips.segment<3>(3 * f) - grasp_cube.tail<3>();
    // A sphere's spots depend only on its center (it rolls while settling):
    // same direction from the center, onto its surface.
    Vector3d target =
        shape.sphere
            ? Vector3d(x.segment<3>(19) +
                       (shape.half + kTipRadius) * offset.normalized())
            : Vector3d(x.segment<3>(19) + carry * offset);
    // The designed grasp sits at joint limits, so a settled cube can put a
    // spot just out of reach: take the closest reachable point within 10 mm.
    VectorXd qf = seed;
    const double miss = kin->FingerIk(f, target, &qf);
    plan.placed[f] = miss < 1e-2;
    if (!plan.placed[f])
      drake::log()->warn("grasp spot for {} is {:.1f} mm out of reach",
                         kFingerNames[f], 1e3 * miss);
    if (plan.placed[f]) {
      target = kin->Positions(qf).segment<3>(3 * f);
    } else {
      target = x.segment<3>(3 * f);
      qf = seed;
      kin->FingerIk(f, target, &qf);
    }
    plan.targets.segment<3>(3 * f) = target;
    q_new.segment<4>(4 * f) = qf.segment<4>(4 * f);
  }
  plan.limits = FingertipWorkspace(kin, q_new, max_reach);
  plan.path = RepositionPath(x, plan.targets, clearance, shape);
  plan.q = q_new;
  return plan;
}

}  // namespace dairlib::wuji
