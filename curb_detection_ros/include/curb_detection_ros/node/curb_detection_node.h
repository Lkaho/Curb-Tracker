#pragma once

#include <Eigen/Core>
#include <grid_map_core/GridMap.hpp>
#include <grid_map_msgs/GridMap.h>
#include <nav_msgs/Odometry.h>
#include <ros/node_handle.h>
#include <ros/publisher.h>
#include <ros/subscriber.h>
#include <ros/time.h>
#include <ros/timer.h>
#include <std_msgs/Header.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "curb_detection_ros/core/curb_detector.h"
#include "curb_detection_ros/node/parameters.h"
#include "curb_detection_ros/node/visualizer.h"

/**
 * @file
 * @brief ROS node wrapping CurbDetector.
 */

namespace curb_detection {

/**
 * @brief ROS node: subscribes to the elevation map and the odometry, runs
 *        CurbDetector on a timer and publishes /tracking_path and the markers.
 *
 * Interface:
 * - subscribes /elevation_mapping/elevation_map_raw (grid_map_msgs/GridMap)
 *   and /odom (nav_msgs/Odometry), queue size 1;
 * - publishes /tracking_path (sensor_msgs/PointCloud2, queue size 1) in
 *   map_frame_id and the markers of Visualizer;
 * - looks up the transform map_frame_id -> base_frame_id with tf2 at the stamp
 *   of the map, without waiting.
 *
 * Threading (Q12): all callbacks (grid map, odometry, timer) run in the single
 * ros::spin() thread of main(), so the members need no locking. The thread of
 * the tf2 listener only fills the buffer.
 *
 * Map frame (Q16): the grid map is assumed to be in map_frame_id. The TF lookup
 * always uses map_frame_id -> base_frame_id; the frame_id of the map message is
 * only compared with map_frame_id (both without one leading '/'), and a
 * mismatch is reported once with ROS_WARN_ONCE.
 *
 * Timer (Q8): every timer event processes the last received map, also when no
 * new map arrived since the previous event. The same stamp gives the same TF
 * transform, and CurbDetector measures the motion against the last frame with
 * a successful single-frame fit (Q11), so the motion is the identity only if
 * the previous event on this map reached that fit.
 */
class CurbDetectionNode {
 public:
  /**
   * @brief Creates the detector, the visualizer and the tf2 listener, then
   *        subscribes, advertises /tracking_path and starts the timer.
   *
   * @pre validateNodeConfig(config) is empty (see loadNodeConfig()).
   *
   * @param nh     Public NodeHandle; all topics are resolved relative to it.
   * @param config Node configuration.
   */
  CurbDetectionNode(ros::NodeHandle nh, NodeConfig config);

  // The callbacks are bound to this; tf2_ros::Buffer is not copyable.
  CurbDetectionNode(const CurbDetectionNode&) = delete;
  CurbDetectionNode& operator=(const CurbDetectionNode&) = delete;
  CurbDetectionNode(CurbDetectionNode&&) = delete;
  CurbDetectionNode& operator=(CurbDetectionNode&&) = delete;

 private:
  /**
   * @brief Stores the map with the default start index (B13: a message that
   *        cannot be converted or has no elevation layer is ignored).
   */
  void gridMapCallback(const grid_map_msgs::GridMap::ConstPtr& msg);

  /// Stores the x and y of the odometry position.
  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);

  /// Runs the detection on the last map and publishes the result.
  void timerCallback(const ros::TimerEvent&);

  /**
   * @brief Looks up the transform from map_frame_id to base_frame_id.
   *
   * @param stamp      Time of the transform; no waiting.
   * @param T_base_map Output: transform from the map frame to the base frame.
   * @return false (and logs ROS_ERROR) if the lookup failed.
   */
  bool lookupBaseFromMap(const ros::Time& stamp, Eigen::Matrix4f& T_base_map) const;

  /// Publishes the present result fields in stage order.
  void publishResult(const DetectionResult& result, const Eigen::Matrix4f& T_base_map) const;

  /**
   * @brief Publishes the path on fitted_fusion_curb (base frame) and on
   *        /tracking_path (transformed into the map frame).
   */
  void publishTrackingPath(const Eigen::Matrix2Xf& path, const Eigen::Matrix4f& T_base_map) const;

  NodeConfig config_;
  CurbDetector detector_;
  Visualizer visualizer_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_{tf_buffer_};

  ros::Subscriber grid_map_sub_;
  ros::Subscriber odom_sub_;
  ros::Publisher tracking_path_pub_;
  ros::Timer timer_;

  /// Last received map, with the default start index.
  grid_map::GridMap map_;
  /// Header of the last received map message (info.header).
  std_msgs::Header map_header_;
  /// Last odometry position (x, y) [m].
  Eigen::Vector2d robot_position_ = Eigen::Vector2d::Zero();
  bool has_map_ = false;
  bool has_odom_ = false;
};

}  // namespace curb_detection
