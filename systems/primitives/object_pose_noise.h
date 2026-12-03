#pragma once

#include <cstdint>
#include <optional>
#include <random>
#include <string>

#include "dairlib/lcmt_object_state.hpp"
#include "drake/math/roll_pitch_yaw.h"
#include "drake/systems/framework/leaf_system.h"

namespace dairlib::systems {

/// Dedicated channel for the exact measurement consumed by the controller.
inline std::string NoisyObjectStateChannel(const std::string& true_channel) {
  return true_channel + "_NOISY";
}

/// Adds measurement noise to a single quaternion-floating object's LCM state
/// ([qw, qx, qy, qz, x, y, z]). Velocities and message metadata are preserved.
/// Noise is independent per measurement timestamp and system seed, so repeated
/// evaluations of the same measurement agree even across cache invalidations.
class ObjectPoseNoise final : public drake::systems::LeafSystem<double> {
 public:
  // Scales only the translational standard deviations; RPY stays at 3 deg.
  explicit ObjectPoseNoise(bool enabled = true,
                           uint32_t seed = std::random_device{}(),
                           double position_noise_scale = 1.0)
      : ObjectPoseNoise(enabled, seed,
                        position_noise_scale * Eigen::Vector3d(0.005, 0.005, 0.002),
                        3.0 * kPi / 180.0) {}

  // Explicit per-axis position standard deviations (m) and an RPY standard
  // deviation (rad) applied to each of roll, pitch and yaw.
  ObjectPoseNoise(bool enabled, uint32_t seed,
                  const Eigen::Vector3d& position_std, double angle_std)
      : enabled_(enabled), seed_(seed), position_std_(position_std),
        angle_std_(angle_std) {
    DeclareAbstractInputPort("true_object_state",
                             drake::Value<lcmt_object_state>{});
    DeclareAbstractOutputPort("measured_object_state", &ObjectPoseNoise::Calc);
  }

  // Isotropic noise from optional parameters: position std (m) on x/y/z and
  // orientation std (deg) on roll/pitch/yaw; unset values keep the defaults.
  static std::unique_ptr<ObjectPoseNoise> FromStd(
      bool enabled, std::optional<double> position_std,
      std::optional<double> orientation_std_deg) {
    const Eigen::Vector3d pos =
        position_std ? Eigen::Vector3d::Constant(*position_std)
                     : Eigen::Vector3d(0.005, 0.005, 0.002);
    const double angle = orientation_std_deg.value_or(3.0) * kPi / 180.0;
    return std::make_unique<ObjectPoseNoise>(enabled, std::random_device{}(),
                                             pos, angle);
  }

 private:
  void Calc(const drake::systems::Context<double>& context,
            lcmt_object_state* output) const {
    *output = get_input_port().Eval<lcmt_object_state>(context);
    if (!enabled_ || output->position.size() != 7) return;
    auto& p = output->position;
    Eigen::Quaterniond q(p[0], p[1], p[2], p[3]);
    // Subscribers initially contain an empty or zero quaternion measurement.
    if (!q.coeffs().allFinite() || q.norm() < 1e-12) return;
    const auto stamp = static_cast<uint64_t>(output->utime);
    std::seed_seq seeds{seed_, static_cast<uint32_t>(stamp),
                        static_cast<uint32_t>(stamp >> 32)};
    std::mt19937 generator(seeds);
    std::normal_distribution<double> normal(0.0, 1.0);
    p[4] += position_std_[0] * normal(generator);
    p[5] += position_std_[1] * normal(generator);
    p[6] += position_std_[2] * normal(generator);
    // Compose a small rotation rather than adding to quaternion coefficients;
    // this preserves a unit quaternion and behaves well at RPY singularities.
    const double roll = angle_std_ * normal(generator);
    const double pitch = angle_std_ * normal(generator);
    const double yaw = angle_std_ * normal(generator);
    const Eigen::Quaterniond measured =
        (drake::math::RollPitchYawd(roll, pitch, yaw).ToQuaternion() *
         q.normalized()).normalized();
    p[0] = measured.w();
    p[1] = measured.x();
    p[2] = measured.y();
    p[3] = measured.z();
  }

  static constexpr double kPi = 3.14159265358979323846;
  const bool enabled_;
  const uint32_t seed_;
  const Eigen::Vector3d position_std_;
  const double angle_std_;
};

}  // namespace dairlib::systems
