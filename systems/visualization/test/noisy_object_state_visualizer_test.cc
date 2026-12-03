#include "systems/visualization/noisy_object_state_visualizer.h"
#include "systems/visualization/object_state_triad.h"

#include <limits>

#include <gtest/gtest.h>

namespace dairlib::systems {
TEST(NoisyObjectStateVisualizerTest, DrawsMeasurementAndHidesInvalidPose) {
  auto meshcat = std::make_shared<drake::geometry::Meshcat>();
  // Existing true-state geometry must survive overlay initialization.
  meshcat->SetObject("visualizer/true_object", drake::geometry::Sphere(.02));
  NoisyObjectStateVisualizer overlay(
      meshcat, "systems/visualization/test/noisy_object.sdf", "noisy_object/0");
  // Without a measurement it is shrunk away; its checkbox is never set.
  const auto hidden = meshcat->GetPackedTransform("noisy_object/0");
  ASSERT_FALSE(hidden.empty());
  const auto initial = meshcat->GetPackedProperty("noisy_object/0", "visible");
  lcmt_object_state measurement{};
  measurement.position = {1, 0, 0, 0, .1, .2, .3};
  overlay.Draw(measurement);
  EXPECT_NE(meshcat->GetPackedTransform("noisy_object/0"), hidden);
  EXPECT_EQ(meshcat->GetPackedProperty("noisy_object/0", "visible"), initial);
  EXPECT_TRUE(meshcat->HasPath("visualizer/true_object"));
  // The floating body transform follows the exact received noisy position.
  const std::string body = "noisy_object/0/noisy_object/0_pose_trace/object/body";
  const auto object = meshcat->GetPackedObject(body + "/noisy_object/0_pose_trace/object/box");
  ASSERT_FALSE(object.empty());
  // Meshcat encodes the material opacity as a msgpack double (0.35).
  EXPECT_NE(object.find(std::string("opacity\xcb\x3f\xd6\x66\x66\x66\x66\x66\x66", 16)),
            std::string::npos);
  const auto first = meshcat->GetPackedTransform(body);
  ASSERT_FALSE(first.empty());
  measurement.position[4] += .005;
  overlay.Draw(measurement);
  EXPECT_NE(meshcat->GetPackedTransform(body), first);
  // A user's unchecked box stays unchecked through draws, invalid poses,
  // resets and new measurements.
  meshcat->SetProperty("noisy_object/0", "visible", false);
  const auto unchecked = meshcat->GetPackedProperty("noisy_object/0", "visible");
  overlay.Draw(measurement);
  EXPECT_EQ(meshcat->GetPackedProperty("noisy_object/0", "visible"), unchecked);
  measurement.position[4] = std::numeric_limits<double>::quiet_NaN();
  overlay.Draw(measurement);
  EXPECT_EQ(meshcat->GetPackedTransform("noisy_object/0"), hidden);
  overlay.Reset();
  EXPECT_EQ(meshcat->GetPackedTransform("noisy_object/0"), hidden);
  measurement.position[4] = .1;
  overlay.Draw(measurement);
  EXPECT_NE(meshcat->GetPackedTransform("noisy_object/0"), hidden);
  EXPECT_EQ(meshcat->GetPackedProperty("noisy_object/0", "visible"), unchecked);
  EXPECT_TRUE(meshcat->HasPath("visualizer/true_object"));
}
TEST(ObjectStateTriadTest, TrueAndNoisyFramesTrackSeparateMeasurements) {
  auto meshcat = std::make_shared<drake::geometry::Meshcat>();
  const std::string actual = "c3_state/c3_actual_object";
  const std::string noisy = "c3_state/c3_actual_object_noisy";
  ObjectStateTriad true_triad(meshcat, actual);
  ObjectStateTriad noisy_triad(meshcat, noisy, .5);
  const auto hidden = meshcat->GetPackedTransform(noisy);  // Shrunk away.
  lcmt_object_state truth{};
  truth.position = {1, 0, 0, 0, .1, .2, .3};
  true_triad.Draw(truth);
  const auto true_transform = meshcat->GetPackedTransform(actual);
  ASSERT_FALSE(true_transform.empty());
  auto measured = truth;
  measured.position[4] += .005;
  noisy_triad.Draw(measured);
  const auto noisy_transform = meshcat->GetPackedTransform(noisy);
  ASSERT_FALSE(noisy_transform.empty());
  for (const std::string axis : {"x-axis", "y-axis", "z-axis"}) {
    EXPECT_FALSE(meshcat->GetPackedObject(actual + "/" + axis).empty());
    EXPECT_FALSE(meshcat->GetPackedObject(noisy + "/" + axis).empty());
  }
  measured.position = {std::cos(.03), 0, 0, std::sin(.03), .1, .2, .3};
  noisy_triad.Draw(measured);
  EXPECT_EQ(meshcat->GetPackedTransform(actual), true_transform);
  EXPECT_NE(meshcat->GetPackedTransform(noisy), noisy_transform);
  // The checkbox is the user's: draws and resets never change it.
  meshcat->SetProperty(noisy, "visible", false);
  const auto unchecked = meshcat->GetPackedProperty(noisy, "visible");
  noisy_triad.Draw(measured);
  noisy_triad.Draw(lcmt_object_state{});
  noisy_triad.Reset();
  EXPECT_EQ(meshcat->GetPackedTransform(noisy), hidden);
  noisy_triad.Draw(measured);
  EXPECT_EQ(meshcat->GetPackedProperty(noisy, "visible"), unchecked);
  EXPECT_EQ(meshcat->GetPackedTransform(actual), true_transform);
}
}  // namespace dairlib::systems
