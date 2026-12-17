#include "systems/primitives/object_pose_noise.h"

#include <cmath>

#include <gtest/gtest.h>

namespace dairlib::systems {
namespace {
lcmt_object_state Measurement() {
  lcmt_object_state message{};
  message.utime = 123456;
  message.object_name = "cube";
  message.num_positions = 7;
  message.num_velocities = 6;
  message.position = {1, 0, 0, 0, .1, .2, .3};
  message.velocity = {1, 2, 3, 4, 5, 6};
  message.position_names = {"qw", "qx", "qy", "qz", "x", "y", "z"};
  return message;
}

TEST(ObjectPoseNoiseTest, DisabledAndEmptyMessagesPassThrough) {
  ObjectPoseNoise noise(false, 42);
  auto context = noise.CreateDefaultContext();
  const auto input = Measurement();
  noise.get_input_port().FixValue(context.get(), input);
  const auto& output = noise.get_output_port().Eval<lcmt_object_state>(*context);
  EXPECT_EQ(output.position, input.position);
  EXPECT_EQ(output.velocity, input.velocity);
  ObjectPoseNoise enabled(true, 42);
  auto empty_context = enabled.CreateDefaultContext();
  enabled.get_input_port().FixValue(empty_context.get(), lcmt_object_state{});
  EXPECT_TRUE(enabled.get_output_port()
                  .Eval<lcmt_object_state>(*empty_context).position.empty());
}

TEST(ObjectPoseNoiseTest, StableMeasurementAndPreservedMetadata) {
  ObjectPoseNoise noise(true, 42);
  auto context = noise.CreateDefaultContext();
  const auto input = Measurement();
  noise.get_input_port().FixValue(context.get(), input);
  // The process starts at zero: the first measurement is noise-free.
  EXPECT_EQ(noise.get_output_port().Eval<lcmt_object_state>(*context).position,
            input.position);
  auto second = input;
  second.utime += 100'000;
  noise.get_input_port().FixValue(context.get(), second);
  const auto first = noise.get_output_port().Eval<lcmt_object_state>(*context);
  EXPECT_NE(first.position, input.position);
  EXPECT_EQ(first.velocity, input.velocity);
  EXPECT_EQ(first.utime, second.utime);
  EXPECT_EQ(first.object_name, input.object_name);
  EXPECT_EQ(first.position_names, input.position_names);
  EXPECT_EQ(first.num_positions, input.num_positions);
  EXPECT_EQ(first.num_velocities, input.num_velocities);
  // Re-fixing the input and changing context time invalidates output caches.
  context->SetTime(10);
  noise.get_input_port().FixValue(context.get(), second);
  EXPECT_EQ(noise.get_output_port().Eval<lcmt_object_state>(*context).position,
            first.position);
  auto next = second;
  ++next.utime;
  noise.get_input_port().FixValue(context.get(), next);
  EXPECT_NE(noise.get_output_port().Eval<lcmt_object_state>(*context).position,
            first.position);
}

TEST(ObjectPoseNoiseTest, GaussianStatisticsAndUnitQuaternions) {
  ObjectPoseNoise noise(true, 123);
  auto context = noise.CreateDefaultContext();
  auto input = Measurement();
  Eigen::Matrix<double, 6, 1> sum = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 6> products = Eigen::Matrix<double, 6, 6>::Zero();
  constexpr int kSamples = 10000;
  for (int i = 0; i < kSamples; ++i) {
    // Stamps 2 s apart (>> tau = 0.3 s), so samples are nearly independent
    // draws from the stationary distribution.
    input.utime = 2'000'000LL * (i + 1);
    noise.get_input_port().FixValue(context.get(), input);
    const auto& p = noise.get_output_port()
                        .Eval<lcmt_object_state>(*context).position;
    const Eigen::Quaterniond q(p[0], p[1], p[2], p[3]);
    EXPECT_NEAR(q.norm(), 1.0, 1e-14);
    Eigen::Matrix<double, 6, 1> sample;
    sample.head<3>() << (p[4] - .1) / .005, (p[5] - .2) / .005,
        (p[6] - .3) / .002;
    sample.tail<3>() = drake::math::RollPitchYawd(q).vector() /
                       (3.0 * 3.14159265358979323846 / 180.0);
    sum += sample;
    products += sample * sample.transpose();
  }
  const auto mean = (sum / kSamples).eval();
  const auto covariance =
      (products / kSamples - mean * mean.transpose()).eval();
  for (int i = 0; i < 6; ++i) {
    EXPECT_NEAR(mean[i], 0.0, .04);
    for (int j = 0; j < 6; ++j)
      EXPECT_NEAR(covariance(i, j), i == j ? 1.0 : 0.0, .06);
  }
}
TEST(ObjectPoseNoiseTest, GaussMarkovCorrelation) {
  // With dt = tau the lag-one autocorrelation of each channel is exp(-1).
  ObjectPoseNoise noise(true, 7, Eigen::Vector3d::Constant(.01), .05, .3);
  auto context = noise.CreateDefaultContext();
  auto input = Measurement();
  constexpr int kSamples = 40000;
  double prev = 0, sum_xx = 0, sum_xy = 0;
  for (int i = 0; i < kSamples; ++i) {
    input.utime = 300'000LL * (i + 1);
    noise.get_input_port().FixValue(context.get(), input);
    const double x = (noise.get_output_port()
                          .Eval<lcmt_object_state>(*context).position[4] - .1);
    if (i > 0) sum_xy += x * prev;
    sum_xx += x * x;
    prev = x;
  }
  EXPECT_NEAR(std::sqrt(sum_xx / kSamples), .01, .0005);
  EXPECT_NEAR(sum_xy / sum_xx, std::exp(-1.0), .02);
}

}  // namespace
}  // namespace dairlib::systems
