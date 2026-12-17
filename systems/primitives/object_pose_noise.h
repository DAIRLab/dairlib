#pragma once

#include <cmath>
#include <cstdint>
#include <mutex>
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
///
/// The noise is a first-order Gauss-Markov (exponentially correlated) process
/// per channel (NASA/TP-2018-219822, Sec. 6.2.4): b' = -b/tau + w. Between
/// measurement stamps dt apart, b <- exp(-dt/tau) b + N(0, s(dt)) with
/// s(dt) = sigma^2 (1 - exp(-2 dt/tau)), i.e. q = 2 sigma^2 / tau, so the
/// steady-state std of every channel equals its configured sigma. The process
/// starts at b = 0 (a freshly calibrated sensor): the first sample, and any
/// sample whose stamp goes backward (e.g. a sim reset), is noise-free, and the
/// error then grows toward sigma over a few tau. Re-evaluating the same stamp reuses the
/// same noise, so cache invalidations do not advance the process. The process
/// state lives in the system (one stream per instance), not in the Context.
class ObjectPoseNoise final : public drake::systems::LeafSystem<double> {
 public:
  // Scales only the translational standard deviations; RPY stays at 3 deg.
  static constexpr double kDefaultTau = 0.3;  // Gauss-Markov time constant (s)

  explicit ObjectPoseNoise(bool enabled = true,
                           uint32_t seed = std::random_device{}(),
                           double position_noise_scale = 1.0)
      : ObjectPoseNoise(enabled, seed,
                        position_noise_scale * Eigen::Vector3d(0.005, 0.005, 0.002),
                        3.0 * kPi / 180.0) {}

  // Explicit per-axis position standard deviations (m) and an RPY standard
  // deviation (rad) applied to each of roll, pitch and yaw. These are the
  // steady-state stds of the Gauss-Markov process with time constant tau (s).
  ObjectPoseNoise(bool enabled, uint32_t seed,
                  const Eigen::Vector3d& position_std, double angle_std,
                  double tau = kDefaultTau)
      : enabled_(enabled), tau_(tau), generator_(seed) {
    std_ << position_std, Eigen::Vector3d::Constant(angle_std);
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
    const Eigen::Matrix<double, 6, 1> b = Advance(output->utime);
    p[4] += b[0];
    p[5] += b[1];
    p[6] += b[2];
    // Compose a small rotation rather than adding to quaternion coefficients;
    // this preserves a unit quaternion and behaves well at RPY singularities.
    const Eigen::Quaterniond measured =
        (drake::math::RollPitchYawd(b[3], b[4], b[5]).ToQuaternion() *
         q.normalized()).normalized();
    p[0] = measured.w();
    p[1] = measured.x();
    p[2] = measured.y();
    p[3] = measured.z();
  }

  // Propagates the Gauss-Markov state to `utime` (microseconds) and returns
  // [dx, dy, dz, roll, pitch, yaw].
  Eigen::Matrix<double, 6, 1> Advance(int64_t utime) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (initialized_ && utime == last_utime_) return bias_;
    if (!initialized_ || utime < last_utime_) {
      // First sample or backward stamp (reset): start from b = 0.
      bias_.setZero();
    } else {
      std::normal_distribution<double> normal(0.0, 1.0);
      const double phi =
          tau_ > 0
              ? std::exp(-1e-6 * static_cast<double>(utime - last_utime_) / tau_)
              : 0.0;
      const double gain = std::sqrt(1.0 - phi * phi);
      for (int i = 0; i < 6; ++i)
        bias_[i] = phi * bias_[i] + gain * std_[i] * normal(generator_);
    }
    last_utime_ = utime;
    initialized_ = true;
    return bias_;
  }

  static constexpr double kPi = 3.14159265358979323846;
  const bool enabled_;
  const double tau_;
  Eigen::Matrix<double, 6, 1> std_;
  mutable std::mutex mutex_;
  mutable std::mt19937 generator_;
  mutable Eigen::Matrix<double, 6, 1> bias_ = Eigen::Matrix<double, 6, 1>::Zero();
  mutable int64_t last_utime_ = 0;
  mutable bool initialized_ = false;
};

}  // namespace dairlib::systems
