#include "curb_detection_ros/node/curb_detection_node.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "log_capture.h"
#include "synthetic_map.h"

// CurbDetectionNode in one process: construction, parameter errors and the
// full pipeline from a synthetic grid map and a static TF to
// /tracking_path and the markers (port plan 10.2). The node class is always
// written fully qualified: the test suite (fixture) is also named
// CurbDetectionNode.

namespace {

using curb_detection::test::countLogs;
using curb_detection::test::kCurbY;
using curb_detection::test::makeSyntheticMap;
using sensor_msgs::msg::PointCloud2;
using visualization_msgs::msg::Marker;
using SteadyClock = std::chrono::steady_clock;

/**
 * @brief Node options of the in-process cases: the parameters of baseConfig()
 *        in test/core/test_curb_detector.cpp, the default frames (map,
 *        base_link) and the given detection rate.
 *
 * @param rate      curb_detection_rate [Hz].
 * @param node_name Node name (remapped with __node) or empty for the default.
 */
rclcpp::NodeOptions curbOptions(double rate, const std::string& node_name = std::string()) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"crop_x_low", 2.0},
                               {"crop_x_up", 3.0},
                               {"crop_y", 4.0},
                               {"ENABLE_DBSCAN", true},
                               {"dbscan_radius", 0.25},
                               {"min_p_in_radius", 3},
                               {"distance_threshold", 0.1},
                               {"waypoints_sample_interval", 0.2},
                               {"curb_detection_rate", rate}});
  if (!node_name.empty()) {
    options.arguments({"--ros-args", "-r", "__node:=" + node_name});
  }
  return options;
}

/// Expects @p actual to be exactly @p expected.
void expectStamp(const builtin_interfaces::msg::Time& actual, const rclcpp::Time& expected) {
  EXPECT_EQ(rclcpp::Time(actual, expected.get_clock_type()).nanoseconds(), expected.nanoseconds());
}

/**
 * @brief The curb node and a driver node in one SingleThreadedExecutor, which
 *        also serves /tf_static of the curb node (H21).
 *
 * The driver publishes the synthetic map with the stamp S and optionally an
 * identity static transform map -> base_link; it records the first /tracking_path and the first
 * elevation_map_marker and fitted_fusion_curb markers.
 */
class Rig {
 public:
  /**
   * @param rate       curb_detection_rate [Hz].
   * @param curb_name  Node name of the curb node; empty for the default.
   * @param publish_tf Whether to publish the static transform map -> base_link.
   * @param unknown_rows Number of rows at the far edge of the map without a height (NaN).
   */
  Rig(double rate, const std::string& curb_name, bool publish_tf, int unknown_rows = 0)
      : curb_(std::make_shared<curb_detection::CurbDetectionNode>(curbOptions(rate, curb_name))),
        driver_(std::make_shared<rclcpp::Node>("curb_detection_test_driver")),
        stamp_(driver_->now()) {
    if (publish_tf) {
      tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(driver_);
      geometry_msgs::msg::TransformStamped transform;
      transform.header.stamp = stamp_;
      transform.header.frame_id = "map";
      transform.child_frame_id = "base_link";
      transform.transform.rotation.w = 1.0;
      tf_broadcaster_->sendTransform(transform);
    }

    // The outputs first. Depth 100, so that no message is lost between two
    // executor turns and the first message is really the first one.
    const rclcpp::QoS output_qos = rclcpp::QoS(rclcpp::KeepLast(100)).reliable();
    path_sub_ = driver_->create_subscription<PointCloud2>(
        "/tracking_path", output_qos, [this](PointCloud2::ConstSharedPtr msg) {
          if (!first_path_) {
            first_path_ = *msg;
          }
        });
    elevation_marker_sub_ = driver_->create_subscription<Marker>(
        "/elevation_map_marker", output_qos, [this](Marker::ConstSharedPtr msg) {
          if (!first_elevation_marker_) {
            first_elevation_marker_ = *msg;
          }
        });
    fitted_marker_sub_ = driver_->create_subscription<Marker>(
        "/fitted_fusion_curb", output_qos, [this](Marker::ConstSharedPtr msg) {
          if (!first_fitted_marker_) {
            first_fitted_marker_ = *msg;
          }
        });

    const rclcpp::QoS input_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    map_pub_ = driver_->create_publisher<grid_map_msgs::msg::GridMap>(
        "/elevation_mapping/elevation_map_raw", input_qos);

    map_msg_ = makeSyntheticMap(stamp_, "map", unknown_rows);

    executor_.add_node(curb_);
    executor_.add_node(driver_);
  }

  Rig(const Rig&) = delete;
  Rig& operator=(const Rig&) = delete;

  /// Stamp S of the map and the static transform.
  const rclcpp::Time& stamp() const { return stamp_; }
  const std::optional<PointCloud2>& firstPath() const { return first_path_; }
  const std::optional<Marker>& firstElevationMarker() const { return first_elevation_marker_; }
  const std::optional<Marker>& firstFittedMarker() const { return first_fitted_marker_; }

  /**
   * @brief Spins until the driver's subscriptions see the curb node's
   *        publishers and the curb node's subscriptions see the driver's
   *        publishers.
   * @return false if this did not happen within 10 s.
   */
  bool waitForMatching() {
    return spinUntil(
        [this] {
          return path_sub_->get_publisher_count() >= 1 &&
                 elevation_marker_sub_->get_publisher_count() >= 1 &&
                 fitted_marker_sub_->get_publisher_count() >= 1 &&
                 map_pub_->get_subscription_count() >= 1;
        },
        std::chrono::seconds(10), false);
  }

  /**
   * @brief Republishes the same map (stamp S) every 100 ms and spins
   *        until @p done returns true.
   *
   * Reliable, volatile topics do not deliver earlier messages to late
   * subscriptions, hence the republishing. A failed TF lookup does not change
   * the detector state, so the first result does not depend on the number of
   * republished messages.
   *
   * @return false if @p done did not become true within @p timeout.
   */
  bool driveUntil(const std::function<bool()>& done, std::chrono::milliseconds timeout) {
    return spinUntil(done, timeout, true);
  }

 private:
  bool spinUntil(const std::function<bool()>& done, std::chrono::milliseconds timeout,
                 bool publish_inputs) {
    const SteadyClock::time_point deadline = SteadyClock::now() + timeout;
    SteadyClock::time_point next_publish = SteadyClock::now();
    while (!done()) {
      const SteadyClock::time_point now = SteadyClock::now();
      if (now >= deadline) {
        return false;
      }
      if (publish_inputs && now >= next_publish) {
        map_pub_->publish(map_msg_);
        next_publish = now + std::chrono::milliseconds(100);
      }
      executor_.spin_some(std::chrono::milliseconds(10));
    }
    return true;
  }

  std::shared_ptr<curb_detection::CurbDetectionNode> curb_;
  std::shared_ptr<rclcpp::Node> driver_;
  rclcpp::Time stamp_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<PointCloud2>::SharedPtr path_sub_;
  rclcpp::Subscription<Marker>::SharedPtr elevation_marker_sub_;
  rclcpp::Subscription<Marker>::SharedPtr fitted_marker_sub_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr map_pub_;

  grid_map_msgs::msg::GridMap map_msg_;
  std::optional<PointCloud2> first_path_;
  std::optional<Marker> first_elevation_marker_;
  std::optional<Marker> first_fitted_marker_;

  // Declared after the nodes, so that it is destroyed first.
  rclcpp::executors::SingleThreadedExecutor executor_;
};

/// Fixture of the CurbDetectionNode test suite (same name as the suite).
class CurbDetectionNode : public ::testing::Test {};

// H21: with a TF listener that owned a spin thread, a destruction shortly
// after the construction could hang until shutdown.
TEST_F(CurbDetectionNode, ConstructDestroyRepeatedlyIsFast) {
  const SteadyClock::time_point start = SteadyClock::now();
  for (int i = 0; i < 20; ++i) {
    auto node = std::make_shared<curb_detection::CurbDetectionNode>(curbOptions(10.0));
    node.reset();
  }
  EXPECT_LT(SteadyClock::now() - start, std::chrono::seconds(5));
}

// H26: the parameters are loaded first, so the constructor throws before any
// publisher, subscription, timer or TF listener exists.
TEST_F(CurbDetectionNode, InvalidParametersThrowWithoutHanging) {
  const rclcpp::NodeOptions options = curbOptions(0.0);  // curb_detection_rate must be > 0
  const SteadyClock::time_point start = SteadyClock::now();
  EXPECT_THROW(std::make_shared<curb_detection::CurbDetectionNode>(options),
               std::invalid_argument);
  EXPECT_LT(SteadyClock::now() - start, std::chrono::seconds(2));
}

TEST_F(CurbDetectionNode, PublishesTrackingPathFromSyntheticMap) {
  Rig rig(10.0, std::string(), true);
  ASSERT_TRUE(rig.waitForMatching());
  ASSERT_TRUE(rig.driveUntil([&rig] { return rig.firstPath().has_value(); },
                             std::chrono::seconds(20)));

  const PointCloud2& path = *rig.firstPath();
  EXPECT_EQ(path.header.frame_id, "map");
  expectStamp(path.header.stamp, rig.stamp());
  // Layout of pcl::toROSMsg(pcl::PointCloud<pcl::PointXYZ>) (H24).
  EXPECT_EQ(path.height, 1u);
  EXPECT_EQ(path.point_step, 16u);
  ASSERT_EQ(path.fields.size(), 3u);
  const char* const names[] = {"x", "y", "z"};
  for (std::size_t i = 0; i < 3; ++i) {
    SCOPED_TRACE(names[i]);
    EXPECT_EQ(path.fields[i].name, names[i]);
    EXPECT_EQ(path.fields[i].datatype, sensor_msgs::msg::PointField::FLOAT32);
    EXPECT_EQ(path.fields[i].offset, 4u * i);
    EXPECT_EQ(path.fields[i].count, 1u);
  }

  // First frame of the core smoke test (identity transform).
  ASSERT_EQ(path.width, 20u);
  std::vector<float> xs;
  sensor_msgs::PointCloud2ConstIterator<float> x(path, "x");
  sensor_msgs::PointCloud2ConstIterator<float> y(path, "y");
  for (; x != x.end(); ++x, ++y) {
    xs.push_back(*x);
    EXPECT_NEAR(*y, kCurbY, 1e-3) << "sample " << xs.size() - 1;
  }
  ASSERT_EQ(xs.size(), 20u);
  EXPECT_NEAR(xs.front(), -1.85, 1e-4);
  EXPECT_NEAR(xs.back(), 1.95, 1e-4);
  for (std::size_t k = 1; k < xs.size(); ++k) {
    EXPECT_NEAR(xs[k] - xs[k - 1], 0.2, 1e-4) << "sample " << k;
  }

  // H22: the TF lookup must not use the overload that logs "[tf2_buffer] ...".
  EXPECT_EQ(countLogs("tf2_buffer", ""), 0u);
}

TEST_F(CurbDetectionNode, PublishesMarkersInMapAndBaseFrames) {
  Rig rig(10.0, std::string(), true);
  ASSERT_TRUE(rig.waitForMatching());
  ASSERT_TRUE(rig.driveUntil(
      [&rig] {
        return rig.firstElevationMarker().has_value() && rig.firstFittedMarker().has_value();
      },
      std::chrono::seconds(20)));

  // Map-frame marker: the elevation of every map cell (100 x 100).
  const Marker& elevation = *rig.firstElevationMarker();
  EXPECT_EQ(elevation.header.frame_id, "map");
  expectStamp(elevation.header.stamp, rig.stamp());
  EXPECT_EQ(elevation.type, Marker::SPHERE_LIST);
  EXPECT_EQ(elevation.id, 0);
  EXPECT_EQ(elevation.ns, "original_elevation_map");
  EXPECT_EQ(elevation.points.size(), 10000u);

  // Base-frame marker: the tracking path samples.
  const Marker& fitted = *rig.firstFittedMarker();
  EXPECT_EQ(fitted.header.frame_id, "base_link");
  expectStamp(fitted.header.stamp, rig.stamp());
  EXPECT_EQ(fitted.type, Marker::SPHERE_LIST);
  EXPECT_EQ(fitted.id, 0);
  EXPECT_EQ(fitted.ns, "fitted_fusion_curb");
  EXPECT_EQ(fitted.points.size(), 20u);
}

// Cells without a measurement are NaN in the map: they are not drawn (at height
// 0 they would look like measured ground), and the detection runs without them.
TEST_F(CurbDetectionNode, UnknownCellsAreNotDrawn) {
  Rig rig(10.0, std::string(), true, 10);
  ASSERT_TRUE(rig.waitForMatching());
  ASSERT_TRUE(rig.driveUntil(
      [&rig] { return rig.firstElevationMarker().has_value() && rig.firstPath().has_value(); },
      std::chrono::seconds(20)));
  EXPECT_EQ(rig.firstElevationMarker()->points.size(), 9000u);
  for (const auto& point : rig.firstElevationMarker()->points) {
    ASSERT_TRUE(std::isfinite(point.z));
  }
}

// H44: a 10 us timer period cannot be met, so the overrun warning appears.
TEST_F(CurbDetectionNode, WarnsWhenCycleOverrunsTimerPeriod) {
  // A node name of its own, so that warnings of other cases cannot count.
  const std::string name = "curb_detection_overrun_test";
  const std::string text = "overran the timer period";
  const std::size_t before = countLogs(name, text);

  Rig rig(100000.0, name, true);
  ASSERT_TRUE(rig.waitForMatching());
  EXPECT_TRUE(rig.driveUntil([&] { return countLogs(name, text) > before; },
                             std::chrono::seconds(20)));
  EXPECT_GE(countLogs(name, text) - before, 1u);
}

TEST_F(CurbDetectionNode, NoTrackingPathWithoutTf) {
  const std::string name = "curb_detection_no_tf_test";
  const std::string text = "Received an exception trying to transform";
  const std::size_t before = countLogs(name, text);

  Rig rig(10.0, name, false);
  ASSERT_TRUE(rig.waitForMatching());
  // Without the transform map -> base_link every timer event logs the lookup
  // exception (wait up to 20 s, so that a slow machine cannot fail the case);
  // no path may arrive, also not within a short extra window.
  EXPECT_TRUE(rig.driveUntil([&] { return countLogs(name, text) > before; },
                             std::chrono::seconds(20)));
  rig.driveUntil([] { return false; }, std::chrono::milliseconds(500));
  EXPECT_FALSE(rig.firstPath().has_value());
}

}  // namespace
