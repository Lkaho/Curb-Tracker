#include "curb_detection_ros/node/curb_detection_node.h"

#include <chrono>
#include <exception>
#include <functional>
#include <string>
#include <utility>

#include <Eigen/LU>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <pcl/common/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2/exceptions.h>
#include <tf2_eigen/tf2_eigen.hpp>

#include "curb_detection_ros/core/elevation_preprocessor.h"
#include "curb_detection_ros/node/qos.h"

namespace curb_detection {

namespace {

/// Removes at most one leading '/' (like tf::strip_leading_slash of tf1).
std::string stripLeadingSlash(const std::string& frame) {
  if (!frame.empty() && frame[0] == '/') {
    return frame.substr(1);
  }
  return frame;
}

/// Logs the outcome of CurbDetector::process() with the texts of the original node (L1).
void logStatus(const rclcpp::Logger& logger, DetectionStatus status) {
  // No default label, so that -Wswitch reports a missing status.
  switch (status) {
    case DetectionStatus::kReferenceUnavailable:
      RCLCPP_ERROR(logger,
                   "Cannot find the index of the robot position or of the curb reference cell in "
                   "the hit map.");
      RCLCPP_ERROR(logger, "Elevation Map Preprocess Failed!");
      break;
    case DetectionStatus::kCropFailed:
      RCLCPP_ERROR(logger, "Cannot crop the elevation map!");
      RCLCPP_ERROR(logger, "Elevation Map Preprocess Failed!");
      break;
    case DetectionStatus::kNotEnoughFeaturePoints:
      RCLCPP_ERROR(logger, "Feature Points are not Enough for Curb Points Extraction!");
      RCLCPP_ERROR(logger, "Extract Curb Feature Points Failed!");
      break;
    case DetectionStatus::kNotEnoughClusterPoints:
      RCLCPP_ERROR(logger, "Feature Points are not Enough for Curb Points Extraction!");
      RCLCPP_ERROR(logger, "Curb Post Process Failed!");
      break;
    case DetectionStatus::kNoClusterNearHistory:
      RCLCPP_WARN(logger,
                  "Every cluster lies chamfer_distance_threshold or more beside the tracked "
                  "curb: frame skipped.");
      break;
    case DetectionStatus::kTrackingPathUnavailable:
      RCLCPP_ERROR(logger, "Curb Post Process Failed!");
      break;
    case DetectionStatus::kOk:
      RCLCPP_DEBUG(logger, "Curb Detection Finished!");
      break;
  }
}

}  // namespace

CurbDetectionNode::CurbDetectionNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("curb_detection_node", options),
      config_(loadNodeConfig(*this)),
      detector_(config_.detector),
      visualizer_(*this, config_.map_frame_id, config_.base_frame_id) {
  using std::placeholders::_1;
  grid_map_sub_ = create_subscription<grid_map_msgs::msg::GridMap>(
      "/elevation_mapping/elevation_map_raw", inputQoS(),
      std::bind(&CurbDetectionNode::gridMapCallback, this, _1));
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", inputQoS(), std::bind(&CurbDetectionNode::odomCallback, this, _1));
  tracking_path_pub_ =
      create_publisher<sensor_msgs::msg::PointCloud2>("/tracking_path", trackingPathQoS());
  // ROS time (the node clock), like the timer of the former ROS1 node (H20).
  timer_ = rclcpp::create_timer(this, get_clock(),
                                rclcpp::Duration::from_seconds(1.0 / config_.detection_rate),
                                [this] {
                                  timerCallback();
                                  warnIfCycleOverran();
                                });
}

void CurbDetectionNode::gridMapCallback(const grid_map_msgs::msg::GridMap::ConstSharedPtr& msg) {
  grid_map::GridMap map;
  try {
    if (!grid_map::GridMapRosConverter::fromMessage(*msg, map)) {
      RCLCPP_ERROR(get_logger(), "Failed to convert the grid map message; message ignored.");
      return;
    }
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "Failed to convert the grid map message; message ignored: %s",
                 e.what());
    return;
  }

  const std::string& layer = config_.detector.preprocess.elevation_layer;
  if (!map.exists(layer)) {
    RCLCPP_ERROR(get_logger(), "Grid map message has no layer \"%s\"; message ignored.",
                 layer.c_str());
    return;
  }

  // Q16: the map is assumed to be in map_frame_id; a different frame is only reported.
  if (stripLeadingSlash(map.getFrameId()) != stripLeadingSlash(config_.map_frame_id)) {
    RCLCPP_WARN_ONCE(get_logger(),
                     "Grid map frame \"%s\" differs from map_frame_id \"%s\"; the map is assumed "
                     "to be in map_frame_id.",
                     map.getFrameId().c_str(), config_.map_frame_id.c_str());
  }

  map.convertToDefaultStartIndex();
  map_ = std::move(map);
  // grid_map 2.x keeps the header at the top level of the message (H23).
  map_header_ = msg->header;
  has_map_ = true;
}

void CurbDetectionNode::odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
  robot_position_ = Eigen::Vector2d(msg->pose.pose.position.x, msg->pose.pose.position.y);
  has_odom_ = true;
}

void CurbDetectionNode::timerCallback() {
  if (!has_map_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "No elevation map!");
    return;
  }
  if (!has_odom_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "No odom!");
    return;
  }

  // 1. remove the NaN values of the stored map (in place, idempotent)
  grid_map::Matrix& elevation = map_.get(config_.detector.preprocess.elevation_layer);
  replaceNaN(elevation);
  visualizer_.publishElevationMap(elevation, map_, map_header_);

  // 2. look up the transform from the map frame to the robot frame at the map stamp
  Eigen::Matrix4f T_base_map;
  if (!lookupBaseFromMap(rclcpp::Time(map_header_.stamp), T_base_map)) {
    RCLCPP_ERROR(get_logger(), "Failed to get transform matrix!");
    RCLCPP_ERROR(get_logger(), "Elevation Map Preprocess Failed!");
    return;
  }

  // 3. run the detection pipeline
  const bool had_reference = detector_.heightReference().has_value();
  const DetectionResult result = detector_.process(map_, T_base_map, robot_position_);
  const auto& reference = detector_.heightReference();
  if (!had_reference && reference) {
    RCLCPP_INFO(get_logger(), "Reference heights determined: curb = %f, ground = %f",
                reference->curb, reference->ground);
  }

  if (result.history_dropped) {
    RCLCPP_WARN(get_logger(),
                "Every cluster lay beside the tracked curb in %d frames in a row: tracks "
                "removed, starting again from this frame.",
                config_.detector.cluster.max_history_misses + 1);
  }

  // 4. publish the intermediate results in stage order, then report the status
  publishResult(result, T_base_map);
  logStatus(get_logger(), result.status);
}

void CurbDetectionNode::warnIfCycleOverran() {
  // If the next tick is already due at the end of a cycle, the detection is
  // slower than the timer period. /tf is then processed only between cycles
  // (single-threaded executor, H21), so the TF lookups at the map stamp fail
  // continuously while this persists (H44).
  if (timer_->time_until_trigger() <= std::chrono::nanoseconds::zero()) {
    // One literal on one line, so that the log text can be found with grep.
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Curb detection cycle overran the timer period of %g s (curb_detection_rate = %g Hz). /tf and /tf_static are processed only between cycles, so TF lookups fail while this persists; lower curb_detection_rate.",
        1.0 / config_.detection_rate, config_.detection_rate);
  }
}

bool CurbDetectionNode::lookupBaseFromMap(const rclcpp::Time& stamp,
                                          Eigen::Matrix4f& T_base_map) const {
  // tf1's lookupTransform ignored one leading '/' of a frame id, while tf2
  // rejects it with an exception. Stripping it here keeps the former behaviour;
  // message headers keep the configured strings (Q8). No timeout: like tf1,
  // the lookup does not wait.
  //
  // The TF listener has no spin thread (see the header), so this uses the
  // tf2::BufferCore overload without a timeout (tf2::TimePoint argument), as
  // the former ROS1 node did. It needs no dedicated thread and logs nothing.
  // The tf2_ros::Buffer overload taking an rclcpp::Time forwards to the
  // overload with a timeout, which logs a "[tf2_buffer] Do not call
  // canTransform ..." error on every call when the listener has no dedicated
  // thread (port plan H22).
  geometry_msgs::msg::TransformStamped transform;
  try {
    transform = tf_buffer_.lookupTransform(stripLeadingSlash(config_.base_frame_id),
                                           stripLeadingSlash(config_.map_frame_id),
                                           tf2_ros::fromRclcpp(stamp));
  } catch (const tf2::TransformException& ex) {
    RCLCPP_ERROR(get_logger(),
                 "Received an exception trying to transform from \"%s\" to \"%s\": %s",
                 config_.base_frame_id.c_str(), config_.map_frame_id.c_str(), ex.what());
    return false;
  }
  T_base_map = tf2::transformToEigen(transform).matrix().cast<float>();
  return true;
}

void CurbDetectionNode::publishResult(const DetectionResult& result,
                                      const Eigen::Matrix4f& T_base_map) const {
  // A field is present exactly when its stage ran, which reproduces the former
  // publication timing of every topic.
  if (result.elevation_local) {
    visualizer_.publishFilteredElevationMap(*result.elevation_local, map_, map_header_);
  }
  if (result.crop_grid) {
    visualizer_.publishCropGrid(*result.crop_grid, map_header_);
  }
  if (result.feature_points) {
    visualizer_.publishFeaturePoints(*result.feature_points, map_header_);
  }
  if (result.clustered_points) {
    visualizer_.publishClusteredPoints(*result.clustered_points, map_header_);
  }
  if (result.frame_curb_points) {
    visualizer_.publishFrameCurbPoints(*result.frame_curb_points, map_header_);
  }
  if (result.predicted_track_points) {
    visualizer_.publishPredictedTrackPoints(*result.predicted_track_points, map_header_);
  }
  if (result.tracking_path) {
    publishTrackingPath(*result.tracking_path, T_base_map);
  }
}

void CurbDetectionNode::publishTrackingPath(const Eigen::Matrix2Xf& path,
                                            const Eigen::Matrix4f& T_base_map) const {
  visualizer_.publishFittedFusionCurb(path, map_header_);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  for (Eigen::Index i = 0; i < path.cols(); ++i) {
    cloud.push_back(pcl::PointXYZ(path(0, i), path(1, i), 0));
  }
  // PartialPivLU is the algorithm of the former dynamic-size (MatrixX4f) inverse (N1).
  pcl::PointCloud<pcl::PointXYZ> cloud_map;
  pcl::transformPointCloud(cloud, cloud_map, Eigen::Matrix4f(T_base_map.partialPivLu().inverse()));
  sensor_msgs::msg::PointCloud2 msg;
  pcl::toROSMsg(cloud_map, msg);
  // The configured frame string, not stripped (as in the original node, H24).
  msg.header.frame_id = config_.map_frame_id;
  msg.header.stamp = map_header_.stamp;
  tracking_path_pub_->publish(msg);
}

}  // namespace curb_detection
