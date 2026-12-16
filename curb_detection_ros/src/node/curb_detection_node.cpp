#include "curb_detection_ros/node/curb_detection_node.h"

#include <exception>
#include <string>
#include <utility>

#include <Eigen/LU>
#include <geometry_msgs/TransformStamped.h>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <pcl/common/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/console.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2_eigen/tf2_eigen.h>

#include "curb_detection_ros/core/elevation_preprocessor.h"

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
void logStatus(DetectionStatus status) {
  // No default label, so that -Wswitch reports a missing status.
  switch (status) {
    case DetectionStatus::kReferenceUnavailable:
      ROS_ERROR(
          "Cannot find the index of the robot position or of the curb reference cell in the hit "
          "map.");
      ROS_ERROR("Elevation Map Preprocess Failed!");
      break;
    case DetectionStatus::kCropFailed:
      ROS_ERROR("Cannot crop the elevation map!");
      ROS_ERROR("Elevation Map Preprocess Failed!");
      break;
    case DetectionStatus::kNotEnoughFeaturePoints:
      ROS_ERROR("Feature Points are not Enough for Curb Points Extraction!");
      ROS_ERROR("Extract Curb Feature Points Failed!");
      break;
    case DetectionStatus::kNotEnoughClusterPoints:
      ROS_ERROR("Feature Points are not Enough for Curb Points Extraction!");
      ROS_ERROR("Curb Post Process Failed!");
      break;
    case DetectionStatus::kTrackingPathUnavailable:
      ROS_ERROR("Curb Post Process Failed!");
      break;
    case DetectionStatus::kOk:
      ROS_DEBUG("Curb Detection Finished!");
      break;
  }
}

}  // namespace

CurbDetectionNode::CurbDetectionNode(ros::NodeHandle nh, NodeConfig config)
    : config_(std::move(config)),
      detector_(config_.detector),
      visualizer_(nh, config_.map_frame_id, config_.base_frame_id) {
  grid_map_sub_ = nh.subscribe("/elevation_mapping/elevation_map_raw", 1,
                               &CurbDetectionNode::gridMapCallback, this);
  odom_sub_ = nh.subscribe("/odom", 1, &CurbDetectionNode::odomCallback, this);
  tracking_path_pub_ = nh.advertise<sensor_msgs::PointCloud2>("/tracking_path", 1);
  timer_ = nh.createTimer(ros::Duration(1.0 / config_.detection_rate),
                          &CurbDetectionNode::timerCallback, this);
}

void CurbDetectionNode::gridMapCallback(const grid_map_msgs::GridMap::ConstPtr& msg) {
  grid_map::GridMap map;
  try {
    if (!grid_map::GridMapRosConverter::fromMessage(*msg, map)) {
      ROS_ERROR("Failed to convert the grid map message; message ignored.");
      return;
    }
  } catch (const std::exception& e) {
    ROS_ERROR("Failed to convert the grid map message; message ignored: %s", e.what());
    return;
  }

  const std::string& layer = config_.detector.preprocess.elevation_layer;
  if (!map.exists(layer)) {
    ROS_ERROR("Grid map message has no layer \"%s\"; message ignored.", layer.c_str());
    return;
  }

  // Q16: the map is assumed to be in map_frame_id; a different frame is only reported.
  if (stripLeadingSlash(map.getFrameId()) != stripLeadingSlash(config_.map_frame_id)) {
    ROS_WARN_ONCE(
        "Grid map frame \"%s\" differs from map_frame_id \"%s\"; the map is assumed to be in "
        "map_frame_id.",
        map.getFrameId().c_str(), config_.map_frame_id.c_str());
  }

  map.convertToDefaultStartIndex();
  map_ = std::move(map);
  map_header_ = msg->info.header;
  has_map_ = true;
}

void CurbDetectionNode::odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
  robot_position_ = Eigen::Vector2d(msg->pose.pose.position.x, msg->pose.pose.position.y);
  has_odom_ = true;
}

void CurbDetectionNode::timerCallback(const ros::TimerEvent&) {
  if (!has_map_) {
    ROS_WARN_THROTTLE(5, "No elevation map!");
    return;
  }
  if (!has_odom_) {
    ROS_WARN_THROTTLE(5, "No odom!");
    return;
  }

  // 1. remove the NaN values of the stored map (in place, idempotent)
  grid_map::Matrix& elevation = map_.get(config_.detector.preprocess.elevation_layer);
  replaceNaN(elevation);
  visualizer_.publishElevationMap(elevation, map_, map_header_);

  // 2. look up the transform from the map frame to the robot frame at the map stamp
  Eigen::Matrix4f T_base_map;
  if (!lookupBaseFromMap(map_header_.stamp, T_base_map)) {
    ROS_ERROR("Failed to get transform matrix!");
    ROS_ERROR("Elevation Map Preprocess Failed!");
    return;
  }

  // 3. run the detection pipeline
  const bool had_reference = detector_.heightReference().has_value();
  const DetectionResult result = detector_.process(map_, T_base_map, robot_position_);
  const auto& reference = detector_.heightReference();
  if (!had_reference && reference) {
    ROS_INFO("Reference heights determined: curb = %f, ground = %f", reference->curb,
             reference->ground);
  }

  // 4. publish the intermediate results in stage order, then report the status
  publishResult(result, T_base_map);
  logStatus(result.status);
}

bool CurbDetectionNode::lookupBaseFromMap(const ros::Time& stamp,
                                          Eigen::Matrix4f& T_base_map) const {
  // tf1's lookupTransform ignored one leading '/' of a frame id, while tf2
  // rejects it with an exception. Stripping it here keeps the former behaviour;
  // message headers keep the configured strings (Q8). No timeout: like tf1,
  // the lookup does not wait.
  geometry_msgs::TransformStamped transform;
  try {
    transform = tf_buffer_.lookupTransform(stripLeadingSlash(config_.base_frame_id),
                                           stripLeadingSlash(config_.map_frame_id), stamp);
  } catch (const tf2::TransformException& ex) {
    ROS_ERROR("Received an exception trying to transform from \"%s\" to \"%s\": %s",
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
  sensor_msgs::PointCloud2 msg;
  pcl::toROSMsg(cloud_map, msg);
  // The configured frame string, not stripped (as in the original node).
  msg.header.frame_id = config_.map_frame_id;
  msg.header.stamp = map_header_.stamp;
  tracking_path_pub_.publish(msg);
}

}  // namespace curb_detection
