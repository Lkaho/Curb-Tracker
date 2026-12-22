#include "curb_detection_ros/core/config.h"

#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace {

using curb_detection::DetectorConfig;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

/// True if one of @p messages contains @p text.
bool containsMessage(const std::vector<std::string>& messages, const std::string& text) {
  for (const std::string& message : messages) {
    if (message.find(text) != std::string::npos) {
      return true;
    }
  }
  return false;
}

/// Expects exactly one message, naming @p field.
void expectSingleViolation(const DetectorConfig& config, const std::string& field) {
  const std::vector<std::string> messages = config.validate();
  ASSERT_EQ(messages.size(), std::size_t{1}) << "field " << field;
  EXPECT_NE(messages[0].find(field), std::string::npos) << messages[0];
}

TEST(DetectorConfigValidate, DefaultConfigIsValid) {
  EXPECT_TRUE(DetectorConfig{}.validate().empty());
}

TEST(DetectorConfigValidate, NegativeFitOrder) {
  DetectorConfig config;
  config.fit.order = -1;
  expectSingleViolation(config, "fit.order (fit_order)");
}

TEST(DetectorConfigValidate, NonPositiveCauchyLossScale) {
  DetectorConfig config;
  config.fit.cauchy_loss_scale = 0.0;
  expectSingleViolation(config, "fit.cauchy_loss_scale");
  config.fit.cauchy_loss_scale = kNaN;
  expectSingleViolation(config, "fit.cauchy_loss_scale");
}

TEST(DetectorConfigValidate, NonPositiveSampleInterval) {
  DetectorConfig config;
  config.path.sample_interval = 0.f;
  const std::vector<std::string> messages = config.validate();
  ASSERT_EQ(messages.size(), std::size_t{1});
  EXPECT_EQ(messages[0], "path.sample_interval (waypoints_sample_interval) must be > 0, got 0");
  config.path.sample_interval = -0.2f;
  expectSingleViolation(config, "path.sample_interval (waypoints_sample_interval)");
  config.path.sample_interval = std::numeric_limits<float>::quiet_NaN();
  expectSingleViolation(config, "path.sample_interval (waypoints_sample_interval)");
}

TEST(DetectorConfigValidate, NegativeCropLength) {
  DetectorConfig config;
  config.preprocess.crop.x_low = -3.0;
  config.preprocess.crop.x_up = 1.0;
  expectSingleViolation(config, "(crop_x_low + crop_x_up)");
  config.preprocess.crop.x_low = 0.0;
  config.preprocess.crop.x_up = kNaN;
  expectSingleViolation(config, "(crop_x_low + crop_x_up)");
}

TEST(DetectorConfigValidate, NegativeOrNaNCropWidth) {
  DetectorConfig config;
  config.preprocess.crop.y = -1.0;
  expectSingleViolation(config, "preprocess.crop.y (crop_y)");
  config.preprocess.crop.y = kNaN;
  expectSingleViolation(config, "preprocess.crop.y (crop_y)");
}

TEST(DetectorConfigValidate, NonPositiveClusterRadius) {
  DetectorConfig config;
  config.cluster.radius = 0.f;
  const std::vector<std::string> messages = config.validate();
  ASSERT_EQ(messages.size(), std::size_t{1});
  EXPECT_EQ(messages[0],
            "cluster.radius (dbscan_radius) must be > 0 when cluster.enable (ENABLE_DBSCAN) is "
            "true, got 0");
  config.cluster.radius = std::numeric_limits<float>::quiet_NaN();
  expectSingleViolation(config, "cluster.radius (dbscan_radius)");
}

TEST(DetectorConfigValidate, NonPositiveClusterMinPoints) {
  DetectorConfig config;
  config.cluster.min_points = 0;
  expectSingleViolation(config, "cluster.min_points (min_p_in_radius)");
}

TEST(DetectorConfigValidate, NegativeHistoryDistanceThreshold) {
  DetectorConfig config;
  config.cluster.history_distance_threshold = -0.1;
  const std::vector<std::string> messages = config.validate();
  ASSERT_EQ(messages.size(), std::size_t{1});
  EXPECT_EQ(messages[0],
            "cluster.history_distance_threshold (chamfer_distance_threshold) must be >= 0 when "
            "cluster.enable (ENABLE_DBSCAN) is true, got -0.1");
  config.cluster.history_distance_threshold = kNaN;
  expectSingleViolation(config, "cluster.history_distance_threshold (chamfer_distance_threshold)");
  // 0 switches the comparison off.
  config.cluster.history_distance_threshold = 0.0;
  EXPECT_TRUE(config.validate().empty());
}

TEST(DetectorConfigValidate, NegativeMaxHistoryMisses) {
  DetectorConfig config;
  config.cluster.max_history_misses = -1;
  const std::vector<std::string> messages = config.validate();
  ASSERT_EQ(messages.size(), std::size_t{1});
  EXPECT_EQ(messages[0],
            "cluster.max_history_misses must be >= 0 when cluster.enable (ENABLE_DBSCAN) is "
            "true, got -1");
  config.cluster.max_history_misses = 0;
  EXPECT_TRUE(config.validate().empty());
}

TEST(DetectorConfigValidate, NonPositiveMedianKernelSize) {
  DetectorConfig config;
  config.preprocess.median_kernel_size = 0;
  expectSingleViolation(config, "preprocess.median_kernel_size");
}

TEST(DetectorConfigValidate, NegativeReferenceCell) {
  DetectorConfig config;
  config.preprocess.curb_reference_row = -1;
  expectSingleViolation(config, "preprocess.curb_reference_row");
  config.preprocess.curb_reference_row = 30;
  config.preprocess.curb_reference_col = -1;
  expectSingleViolation(config, "preprocess.curb_reference_col");
}

TEST(DetectorConfigValidate, NegativeMaxTrackAge) {
  DetectorConfig config;
  config.tracker.max_track_age = -1;
  expectSingleViolation(config, "tracker.max_track_age");
}

// B11: with ENABLE_DBSCAN=false the cluster parameters are unused.
TEST(DetectorConfigValidate, DisabledClusteringIgnoresClusterParameters) {
  DetectorConfig config;
  config.cluster.enable = false;
  config.cluster.radius = 0.f;
  config.cluster.min_points = 0;
  config.cluster.history_distance_threshold = -1.0;
  config.cluster.max_history_misses = -1;
  EXPECT_TRUE(config.validate().empty());
}

TEST(DetectorConfigValidate, NegativeXLowWithNonNegativeLengthIsValid) {
  DetectorConfig config;
  config.preprocess.crop.x_low = -1.0;
  config.preprocess.crop.x_up = 3.0;
  EXPECT_TRUE(config.validate().empty());
}

// An empty crop window is accepted here; the node only warns about it.
TEST(DetectorConfigValidate, EmptyCropIsValid) {
  DetectorConfig config;
  config.preprocess.crop.x_low = 0.0;
  config.preprocess.crop.x_up = 0.0;
  config.preprocess.crop.y = 0.0;
  EXPECT_TRUE(config.validate().empty());
}

TEST(DetectorConfigValidate, DistanceThresholdAndTrackerFitOrderAreNotChecked) {
  DetectorConfig config;
  config.tracker.distance_threshold = -1.0;
  config.tracker.fit_order = -1;
  EXPECT_TRUE(config.validate().empty());
}

TEST(DetectorConfigValidate, ReportsEveryViolation) {
  DetectorConfig config;
  config.fit.order = -1;
  config.path.sample_interval = 0.f;
  config.preprocess.crop.y = -1.0;
  config.cluster.min_points = 0;
  const std::vector<std::string> messages = config.validate();
  EXPECT_GE(messages.size(), std::size_t{4});
  EXPECT_TRUE(containsMessage(messages, "fit.order"));
  EXPECT_TRUE(containsMessage(messages, "path.sample_interval"));
  EXPECT_TRUE(containsMessage(messages, "preprocess.crop.y"));
  EXPECT_TRUE(containsMessage(messages, "cluster.min_points"));
}

}  // namespace
