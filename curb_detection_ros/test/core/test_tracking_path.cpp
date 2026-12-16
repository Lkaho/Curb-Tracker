#include "curb_detection_ros/core/tracking_path.h"

#include <limits>
#include <optional>

#include <Eigen/Core>
#include <gtest/gtest.h>

namespace {

using curb_detection::generateTrackingPath;

/// 2xN track positions (x_begin + i * dx, f(x)) for i = 0 .. count - 1.
template <typename F>
Eigen::Matrix2Xf makeTracks(int count, float x_begin, float dx, F f) {
  Eigen::Matrix2Xf tracks(2, count);
  for (int i = 0; i < count; ++i) {
    const float x = x_begin + static_cast<float>(i) * dx;
    tracks(0, i) = x;
    tracks(1, i) = f(x);
  }
  return tracks;
}

TEST(GenerateTrackingPath, HorizontalCurbIsSampledOverTheTrackRange) {
  // x = 0, 0.5, ..., 4.0 and the step 0.25 are exact in float.
  const Eigen::Matrix2Xf tracks = makeTracks(9, 0.f, 0.5f, [](float) { return 1.05f; });
  const std::optional<Eigen::Matrix2Xf> path = generateTrackingPath(tracks, 2, 0.25f);
  ASSERT_TRUE(path.has_value());
  ASSERT_EQ(path->cols(), 17);
  for (Eigen::Index k = 0; k < path->cols(); ++k) {
    EXPECT_NEAR((*path)(0, k), 0.25 * static_cast<double>(k), 1e-5) << "sample " << k;
    EXPECT_NEAR((*path)(1, k), 1.05, 1e-4) << "sample " << k;
  }
}

TEST(GenerateTrackingPath, SlopedCurbFollowsTheLine) {
  const Eigen::Matrix2Xf tracks = makeTracks(5, 0.f, 1.f, [](float x) { return 0.5f * x + 1.f; });
  const std::optional<Eigen::Matrix2Xf> path = generateTrackingPath(tracks, 1, 0.5f);
  ASSERT_TRUE(path.has_value());
  ASSERT_EQ(path->cols(), 9);
  for (Eigen::Index k = 0; k < path->cols(); ++k) {
    const double x = (*path)(0, k);
    EXPECT_NEAR(x, 0.5 * static_cast<double>(k), 1e-5) << "sample " << k;
    EXPECT_NEAR((*path)(1, k), 0.5 * x + 1.0, 1e-4) << "sample " << k;
  }
}

TEST(GenerateTrackingPath, SingleTrackWithOrderZeroGivesOnePoint) {
  Eigen::Matrix2Xf tracks(2, 1);
  tracks << 2.f, 1.5f;
  const std::optional<Eigen::Matrix2Xf> path = generateTrackingPath(tracks, 0, 0.2f);
  ASSERT_TRUE(path.has_value());
  ASSERT_EQ(path->cols(), 1);
  EXPECT_FLOAT_EQ((*path)(0, 0), 2.f);
  EXPECT_FLOAT_EQ((*path)(1, 0), 1.5f);
}

// B10: without a fit there is no path (formerly a y = 0 path from zero coefficients).
TEST(GenerateTrackingPath, FewerThanOrderPlusOneTracksGiveNoPath) {
  const Eigen::Matrix2Xf tracks = makeTracks(2, 0.f, 1.f, [](float) { return 1.05f; });
  EXPECT_FALSE(generateTrackingPath(tracks, 2, 0.2f).has_value());
  EXPECT_TRUE(generateTrackingPath(tracks, 1, 0.2f).has_value());
}

TEST(GenerateTrackingPath, NoTracksGiveNoPath) {
  EXPECT_FALSE(generateTrackingPath(Eigen::Matrix2Xf(2, 0), 2, 0.2f).has_value());
  EXPECT_FALSE(generateTrackingPath(Eigen::Matrix2Xf(2, 0), 0, 0.2f).has_value());
}

TEST(GenerateTrackingPath, NonPositiveSampleIntervalGivesNoPath) {
  const Eigen::Matrix2Xf tracks = makeTracks(5, 0.f, 1.f, [](float) { return 1.05f; });
  EXPECT_FALSE(generateTrackingPath(tracks, 2, 0.f).has_value());
  EXPECT_FALSE(generateTrackingPath(tracks, 2, -0.2f).has_value());
  EXPECT_FALSE(
      generateTrackingPath(tracks, 2, std::numeric_limits<float>::quiet_NaN()).has_value());
}

TEST(GenerateTrackingPath, NegativeOrderGivesNoPath) {
  const Eigen::Matrix2Xf tracks = makeTracks(5, 0.f, 1.f, [](float) { return 1.05f; });
  EXPECT_FALSE(generateTrackingPath(tracks, -1, 0.2f).has_value());
}

}  // namespace
