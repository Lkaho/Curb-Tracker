#include "curb_detection_ros/node/parameters.h"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>

#include "log_capture.h"

// Parameter loading on plain rclcpp::Node instances (no CurbDetectionNode), one
// node name per test case; port plan 4.2, H11-H15.

namespace {

using curb_detection::DetectorConfig;
using curb_detection::loadNodeConfig;
using curb_detection::NodeConfig;
using curb_detection::test::countLogs;

const char kEmptyCropWarning[] = "The crop area is empty";
const char kErrorPrefix[] = "Invalid curb_detection parameters:";

/// The 12 parameters in the order of the port plan (4.2), then the parameters added
/// after the port (the reference cell and the chamfer distance), with their types.
const std::vector<std::pair<std::string, rclcpp::ParameterType>> kParameters = {
    {"map_frame_id", rclcpp::ParameterType::PARAMETER_STRING},
    {"base_frame_id", rclcpp::ParameterType::PARAMETER_STRING},
    {"curb_detection_rate", rclcpp::ParameterType::PARAMETER_DOUBLE},
    {"crop_x_low", rclcpp::ParameterType::PARAMETER_DOUBLE},
    {"crop_x_up", rclcpp::ParameterType::PARAMETER_DOUBLE},
    {"crop_y", rclcpp::ParameterType::PARAMETER_DOUBLE},
    {"fit_order", rclcpp::ParameterType::PARAMETER_INTEGER},
    {"ENABLE_DBSCAN", rclcpp::ParameterType::PARAMETER_BOOL},
    {"dbscan_radius", rclcpp::ParameterType::PARAMETER_DOUBLE},
    {"min_p_in_radius", rclcpp::ParameterType::PARAMETER_INTEGER},
    {"distance_threshold", rclcpp::ParameterType::PARAMETER_DOUBLE},
    {"waypoints_sample_interval", rclcpp::ParameterType::PARAMETER_DOUBLE},
    {"curb_reference_row", rclcpp::ParameterType::PARAMETER_INTEGER},
    {"curb_reference_col", rclcpp::ParameterType::PARAMETER_INTEGER},
    {"chamfer_distance_threshold", rclcpp::ParameterType::PARAMETER_DOUBLE},
};

std::shared_ptr<rclcpp::Node> makeNode(const std::string& name,
                                       const std::vector<rclcpp::Parameter>& overrides = {}) {
  return std::make_shared<rclcpp::Node>(name, rclcpp::NodeOptions().parameter_overrides(overrides));
}

/// Returns what() of the std::invalid_argument thrown by loadNodeConfig(), or "" (and fails).
std::string loadError(rclcpp::Node& node) {
  try {
    loadNodeConfig(node);
  } catch (const std::invalid_argument& e) {
    return e.what();
  }
  ADD_FAILURE() << "loadNodeConfig() did not throw std::invalid_argument";
  return std::string();
}

/// Number of non-overlapping occurrences of @p needle in @p text.
std::size_t countOccurrences(const std::string& text, const std::string& needle) {
  std::size_t count = 0;
  for (std::size_t pos = text.find(needle); pos != std::string::npos;
       pos = text.find(needle, pos + needle.size())) {
    ++count;
  }
  return count;
}

TEST(Parameters, DefaultsMatchBaseline) {
  const std::string name = "params_defaults";
  const std::size_t warnings_before = countLogs(name, kEmptyCropWarning);
  const auto node = makeNode(name);
  const NodeConfig config = loadNodeConfig(*node);

  EXPECT_EQ(config.map_frame_id, "map");
  EXPECT_EQ(config.base_frame_id, "base_link");
  EXPECT_EQ(config.detection_rate, 10.0);
  EXPECT_EQ(config.detector.preprocess.crop.x_low, 0.0);
  EXPECT_EQ(config.detector.preprocess.crop.x_up, 0.0);
  EXPECT_EQ(config.detector.preprocess.crop.y, 0.0);
  EXPECT_EQ(config.detector.fit.order, 3);
  EXPECT_TRUE(config.detector.cluster.enable);
  EXPECT_EQ(config.detector.cluster.radius, 0.2f);
  EXPECT_EQ(config.detector.cluster.min_points, 100);
  EXPECT_EQ(config.detector.tracker.distance_threshold, 0.2);
  EXPECT_EQ(config.detector.path.sample_interval, 0.2f);
  // The former hard-coded reference cell (30, 5).
  EXPECT_EQ(config.detector.preprocess.curb_reference_row, 30);
  EXPECT_EQ(config.detector.preprocess.curb_reference_col, 5);
  // Not in the baseline: the comparison of the clusters with the tracked curb.
  EXPECT_EQ(config.detector.cluster.history_distance_threshold, 0.15);

  // Fields without a parameter keep their DetectorConfig defaults.
  const DetectorConfig defaults;
  EXPECT_EQ(config.detector.preprocess.curb_reference_row, defaults.preprocess.curb_reference_row);
  EXPECT_EQ(config.detector.preprocess.curb_reference_col, defaults.preprocess.curb_reference_col);
  EXPECT_EQ(config.detector.preprocess.elevation_layer, defaults.preprocess.elevation_layer);
  EXPECT_EQ(config.detector.preprocess.median_kernel_size, defaults.preprocess.median_kernel_size);
  EXPECT_EQ(config.detector.feature.far_edge_margin, defaults.feature.far_edge_margin);
  EXPECT_EQ(config.detector.tracker.max_track_age, defaults.tracker.max_track_age);
  EXPECT_EQ(config.detector.tracker.process_noise, defaults.tracker.process_noise);
  EXPECT_EQ(config.detector.fit.cauchy_loss_scale, defaults.fit.cauchy_loss_scale);
  EXPECT_EQ(config.detector.cluster.max_history_misses, defaults.cluster.max_history_misses);
  EXPECT_EQ(config.detector.cluster.history_distance_threshold,
            defaults.cluster.history_distance_threshold);

  // The default crop window is empty: one warning, as in the former node.
  EXPECT_EQ(countLogs(name, kEmptyCropWarning) - warnings_before, 1u);
}

TEST(Parameters, ShippedYamlLoads) {
  const std::string name = "params_shipped_yaml";
  const std::size_t warnings_before = countLogs(name, kEmptyCropWarning);
  const auto node = std::make_shared<rclcpp::Node>(
      name, rclcpp::NodeOptions().arguments(
                {"--ros-args", "--params-file",
                 CURB_DETECTION_SOURCE_DIR "/config/curb_detection.yaml"}));
  const NodeConfig config = loadNodeConfig(*node);

  EXPECT_EQ(config.map_frame_id, "map");
  EXPECT_EQ(config.base_frame_id, "base_link");
  EXPECT_EQ(config.detection_rate, 2.0);
  EXPECT_EQ(config.detector.preprocess.crop.x_low, 2.0);
  EXPECT_EQ(config.detector.preprocess.crop.x_up, 3.0);
  EXPECT_EQ(config.detector.preprocess.crop.y, 3.0);
  EXPECT_EQ(config.detector.fit.order, 2);
  EXPECT_TRUE(config.detector.cluster.enable);
  EXPECT_EQ(config.detector.cluster.radius, 0.2f);
  EXPECT_EQ(config.detector.cluster.min_points, 3);
  EXPECT_EQ(config.detector.tracker.distance_threshold, 0.1);
  EXPECT_EQ(config.detector.path.sample_interval, 0.05f);
  EXPECT_EQ(config.detector.preprocess.curb_reference_row, 30);
  EXPECT_EQ(config.detector.preprocess.curb_reference_col, 5);
  EXPECT_EQ(config.detector.cluster.history_distance_threshold, 0.15);
  EXPECT_EQ(countLogs(name, kEmptyCropWarning), warnings_before);
}

TEST(Parameters, IntegerAcceptedForDouble) {
  // Given in NodeOptions and on the command line (--ros-args -p).
  const auto node = std::make_shared<rclcpp::Node>(
      "params_integer_for_double",
      rclcpp::NodeOptions()
          .parameter_overrides({{"crop_x_up", 3}, {"curb_detection_rate", 5}})
          .arguments({"--ros-args", "-p", "crop_y:=4"}));
  const NodeConfig config = loadNodeConfig(*node);

  EXPECT_EQ(config.detector.preprocess.crop.x_up, 3.0);
  EXPECT_EQ(config.detection_rate, 5.0);
  EXPECT_EQ(config.detector.preprocess.crop.y, 4.0);
  for (const char* name : {"crop_x_up", "curb_detection_rate", "crop_y"}) {
    EXPECT_EQ(node->get_parameter(name).get_type(), rclcpp::ParameterType::PARAMETER_DOUBLE)
        << name;
  }
  EXPECT_EQ(node->get_parameter("crop_x_up").as_double(), 3.0);
  EXPECT_EQ(node->get_parameter("curb_detection_rate").as_double(), 5.0);
}

TEST(Parameters, IntegralDoubleAcceptedForInteger) {
  const auto node =
      makeNode("params_double_for_integer", {{"fit_order", 2.0}, {"min_p_in_radius", 3.0}});
  const NodeConfig config = loadNodeConfig(*node);

  EXPECT_EQ(config.detector.fit.order, 2);
  EXPECT_EQ(config.detector.cluster.min_points, 3);
  for (const char* name : {"fit_order", "min_p_in_radius"}) {
    EXPECT_EQ(node->get_parameter(name).get_type(), rclcpp::ParameterType::PARAMETER_INTEGER)
        << name;
  }
  EXPECT_EQ(node->get_parameter("fit_order").as_int(), 2);
  EXPECT_EQ(node->get_parameter("min_p_in_radius").as_int(), 3);
}

TEST(Parameters, InvalidValuesListAllErrors) {
  const std::string name = "params_invalid_values";
  const std::size_t warnings_before = countLogs(name, kEmptyCropWarning);
  const auto node = makeNode(name, {{"curb_detection_rate", 0.0}, {"fit_order", -1}});
  const std::string error = loadError(*node);

  EXPECT_EQ(error.rfind(kErrorPrefix, 0), 0u) << error;
  EXPECT_NE(error.find("\n  - fit.order (fit_order) must be >= 0, got -1"), std::string::npos)
      << error;
  EXPECT_NE(error.find("\n  - detection_rate (curb_detection_rate) must be > 0, got 0"),
            std::string::npos)
      << error;
  EXPECT_EQ(countOccurrences(error, "\n  - "), 2u) << error;
  // The empty-crop warning is only logged after a successful validation.
  EXPECT_EQ(countLogs(name, kEmptyCropWarning), warnings_before);
}

TEST(Parameters, WrongTypesAreReportedWithOtherErrors) {
  const auto node = makeNode("params_wrong_types", {{"fit_order", 2.5},
                                                    {"ENABLE_DBSCAN", "maybe"},
                                                    {"map_frame_id", 5},
                                                    {"curb_detection_rate", 0.0}});
  const std::string error = loadError(*node);

  EXPECT_EQ(error.rfind(kErrorPrefix, 0), 0u) << error;
  EXPECT_NE(error.find("\n  - fit_order must be an integer, got 2.5"), std::string::npos)
      << error;
  EXPECT_NE(error.find("\n  - ENABLE_DBSCAN: "), std::string::npos) << error;
  EXPECT_NE(error.find("\n  - map_frame_id: "), std::string::npos) << error;
  EXPECT_NE(error.find("\n  - detection_rate (curb_detection_rate) must be > 0, got 0"),
            std::string::npos)
      << error;
  // Type errors first, then the value errors of validateNodeConfig().
  EXPECT_LT(error.find("ENABLE_DBSCAN: "), error.find("detection_rate (curb_detection_rate)"))
      << error;
  EXPECT_EQ(countOccurrences(error, "\n  - "), 4u) << error;
}

TEST(Parameters, IntegerOutOfRangeIsRejected) {
  // int64_t{1} << 40: rclcpp::ParameterValue(long long) is ambiguous on Humble.
  const auto node =
      makeNode("params_int_range", {{"fit_order", int64_t{1} << 40}, {"min_p_in_radius", -1e10}});
  const std::string error = loadError(*node);

  EXPECT_EQ(error.rfind(kErrorPrefix, 0), 0u) << error;
  EXPECT_NE(error.find("\n  - fit_order must be within the int range, got 1099511627776"),
            std::string::npos)
      << error;
  // An integral double is converted first and then range-checked.
  EXPECT_NE(error.find("\n  - min_p_in_radius must be within the int range, got -10000000000"),
            std::string::npos)
      << error;
  EXPECT_EQ(countOccurrences(error, "\n  - "), 2u) << error;
}

TEST(Parameters, DescriptorsAreReadOnlyAndDescribed) {
  const auto node = makeNode("params_descriptors");
  loadNodeConfig(*node);

  std::vector<std::string> names;
  for (const auto& parameter : kParameters) {
    names.push_back(parameter.first);
  }
  const std::vector<rcl_interfaces::msg::ParameterDescriptor> descriptors =
      node->describe_parameters(names);
  ASSERT_EQ(descriptors.size(), kParameters.size());
  for (std::size_t i = 0; i < descriptors.size(); ++i) {
    const rcl_interfaces::msg::ParameterDescriptor& descriptor = descriptors[i];
    SCOPED_TRACE(kParameters[i].first);
    EXPECT_EQ(descriptor.name, kParameters[i].first);
    EXPECT_EQ(descriptor.type, static_cast<uint8_t>(kParameters[i].second));
    EXPECT_TRUE(descriptor.read_only);
    EXPECT_FALSE(descriptor.description.empty());
    EXPECT_FALSE(descriptor.additional_constraints.empty());
    // No ranges (H12): the rules are checked by validateNodeConfig().
    EXPECT_TRUE(descriptor.integer_range.empty());
    EXPECT_TRUE(descriptor.floating_point_range.empty());
  }
}

TEST(Parameters, ReferenceCellIsConfigurable) {
  const auto node =
      makeNode("params_reference_cell", {{"curb_reference_row", 49}, {"curb_reference_col", 41.0}});
  const NodeConfig config = loadNodeConfig(*node);

  EXPECT_EQ(config.detector.preprocess.curb_reference_row, 49);
  EXPECT_EQ(config.detector.preprocess.curb_reference_col, 41);
  EXPECT_EQ(node->get_parameter("curb_reference_col").get_type(),
            rclcpp::ParameterType::PARAMETER_INTEGER);
}

TEST(Parameters, NegativeReferenceCellIsRejected) {
  const auto node =
      makeNode("params_reference_cell_negative",
               {{"curb_reference_row", -1}, {"curb_reference_col", -2}, {"fit_order", 2.5}});
  const std::string error = loadError(*node);

  EXPECT_EQ(error.rfind(kErrorPrefix, 0), 0u) << error;
  EXPECT_NE(error.find("\n  - fit_order must be an integer, got 2.5"), std::string::npos)
      << error;
  EXPECT_NE(error.find("\n  - preprocess.curb_reference_row must be >= 0, got -1"),
            std::string::npos)
      << error;
  EXPECT_NE(error.find("\n  - preprocess.curb_reference_col must be >= 0, got -2"),
            std::string::npos)
      << error;
  EXPECT_EQ(countOccurrences(error, "\n  - "), 3u) << error;
}

TEST(Parameters, ChamferDistanceThresholdIsConfigurable) {
  const auto node = makeNode("params_chamfer", {{"chamfer_distance_threshold", 0.3}});
  EXPECT_EQ(loadNodeConfig(*node).detector.cluster.history_distance_threshold, 0.3);

  // 0 switches the comparison off; an integer is accepted for the double.
  const auto off = makeNode("params_chamfer_off", {{"chamfer_distance_threshold", 0}});
  EXPECT_EQ(loadNodeConfig(*off).detector.cluster.history_distance_threshold, 0.0);
  EXPECT_EQ(off->get_parameter("chamfer_distance_threshold").get_type(),
            rclcpp::ParameterType::PARAMETER_DOUBLE);
}

TEST(Parameters, NegativeChamferDistanceThresholdIsRejected) {
  const auto node = makeNode("params_chamfer_negative", {{"chamfer_distance_threshold", -0.1}});
  const std::string error = loadError(*node);

  EXPECT_EQ(error.rfind(kErrorPrefix, 0), 0u) << error;
  EXPECT_NE(error.find("\n  - cluster.history_distance_threshold (chamfer_distance_threshold) "
                       "must be >= 0 when cluster.enable (ENABLE_DBSCAN) is true, got -0.1"),
            std::string::npos)
      << error;
  EXPECT_EQ(countOccurrences(error, "\n  - "), 1u) << error;

  // B11: without clustering the value is not used and not checked.
  const auto unused = makeNode("params_chamfer_unused",
                               {{"chamfer_distance_threshold", -0.1}, {"ENABLE_DBSCAN", false}});
  EXPECT_EQ(loadNodeConfig(*unused).detector.cluster.history_distance_threshold, -0.1);
}

TEST(Parameters, UnknownKeysAreIgnored) {
  // A nested ROS1-style key and an unknown name.
  const auto node =
      makeNode("params_unknown_keys", {{"curb_detection.fit_order", 7}, {"no_such_parameter", 1}});
  const NodeConfig config = loadNodeConfig(*node);

  EXPECT_EQ(config.detector.fit.order, 3);
  EXPECT_FALSE(node->has_parameter("no_such_parameter"));
  EXPECT_FALSE(node->has_parameter("curb_detection.fit_order"));
}

}  // namespace
