#pragma once

#include <Eigen/Core>
#include <grid_map_core/GridMap.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "curb_detection_ros/core/curb_detector.h"
#include "curb_detection_ros/node/parameters.h"
#include "curb_detection_ros/node/visualizer.h"

/**
 * @file
 * @brief ROS2 node wrapping CurbDetector.
 */

namespace curb_detection {

/**
 * @brief ROS2 node: subscribes to the elevation map and the odometry, runs
 *        CurbDetector on a timer and publishes /tracking_path and the markers.
 *
 * Interface (QoS in node/qos.h: KeepLast(<former queue size>), reliable,
 * volatile):
 * - subscribes /elevation_mapping/elevation_map_raw (grid_map_msgs/msg/GridMap)
 *   and /odom (nav_msgs/msg/Odometry), depth 1;
 * - publishes /tracking_path (sensor_msgs/msg/PointCloud2, depth 1) in
 *   map_frame_id and the markers of Visualizer;
 * - looks up the transform map_frame_id -> base_frame_id with tf2 at the stamp
 *   of the map, without waiting.
 *
 * Parameters: see loadNodeConfig(); they are declared and validated before any
 * publisher, subscription, timer or TF listener of this node is created.
 *
 * Threading (Q12, port plan H21): one single-threaded executor (rclcpp::spin()
 * in main()) serves the timer, the map and odometry subscriptions and the /tf
 * and /tf_static subscriptions of the TF listener, so the members need no
 * locking. /tf is therefore only processed between detection cycles:
 * curb_detection_rate must stay below the detection throughput (one cycle
 * must be shorter than 1 / curb_detection_rate). Under sustained overload the
 * TF lookups keep failing, and warnIfCycleOverran() logs a throttled warning
 * (H44).
 *
 * Timer (H20): the timer runs on the node clock (ROS time), so use_sim_time and
 * bag playback work; with use_sim_time it does not fire before /clock arrives.
 *
 * Map frame (Q16): the grid map is assumed to be in map_frame_id. The TF lookup
 * always uses map_frame_id -> base_frame_id; the frame_id of the map message is
 * only compared with map_frame_id (both without one leading '/'), and a
 * mismatch is reported once with RCLCPP_WARN_ONCE.
 *
 * Timer events (Q8): every timer event processes the last received map, also
 * when no new map arrived since the previous event. The same stamp gives the
 * same TF transform, and CurbDetector measures the motion against the last
 * frame with a successful single-frame fit (Q11), so the motion is the identity
 * only if the previous event on this map reached that fit.
 */
class CurbDetectionNode : public rclcpp::Node {
 public:
  /**
   * @brief Loads the parameters, creates the detector, the visualizer and the
   *        TF listener, then subscribes, creates the /tracking_path publisher
   *        and starts the timer.
   *
   * The default node name is "curb_detection_node".
   *
   * @param options Node options (parameter overrides, remapping arguments).
   * @throws std::invalid_argument if the parameters are invalid (see
   *         loadNodeConfig()).
   */
  explicit CurbDetectionNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  /**
   * @brief Stores the map with the default start index (B13: a message that
   *        cannot be converted or has no elevation layer is ignored).
   */
  void gridMapCallback(const grid_map_msgs::msg::GridMap::ConstSharedPtr& msg);

  /// Stores the x and y of the odometry position.
  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& msg);

  /// Runs the detection on the last map and publishes the result.
  void timerCallback();

  /**
   * @brief Logs a throttled warning if the timer is already due again at the
   *        end of a detection cycle (H44).
   */
  void warnIfCycleOverran();

  /**
   * @brief Looks up the transform from map_frame_id to base_frame_id.
   *
   * @param stamp      Time of the transform; no waiting.
   * @param T_base_map Output: transform from the map frame to the base frame.
   * @return false (and logs an error) if the lookup failed.
   */
  bool lookupBaseFromMap(const rclcpp::Time& stamp, Eigen::Matrix4f& T_base_map) const;

  /// Publishes the present result fields in stage order.
  void publishResult(const DetectionResult& result, const Eigen::Matrix4f& T_base_map) const;

  /**
   * @brief Publishes the path on fitted_fusion_curb (base frame) and on
   *        /tracking_path (transformed into the map frame).
   */
  void publishTrackingPath(const Eigen::Matrix2Xf& path, const Eigen::Matrix4f& T_base_map) const;

  // Declaration order matters: the configuration comes first, so invalid
  // parameters fail fast before this node creates any publisher,
  // subscription, timer or the TF listener (port plan H26). Members are
  // destroyed in reverse order, so the timer and the subscriptions go before
  // the TF listener and buffer.
  NodeConfig config_;
  CurbDetector detector_;
  Visualizer visualizer_;
  tf2_ros::Buffer tf_buffer_{get_clock()};
  // spin_thread = false is deliberate. In Humble, a TransformListener with its
  // own spin thread can hang in its destructor when it is destroyed shortly
  // after construction. /tf and /tf_static are served by this node's
  // single-threaded executor instead. The lookups use the tf2::BufferCore
  // overload without a timeout, which needs no dedicated thread. See port
  // plan H21, H22.
  tf2_ros::TransformListener tf_listener_{tf_buffer_, this, false};

  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr grid_map_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr tracking_path_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  /// Last received map, with the default start index.
  grid_map::GridMap map_;
  /// Header of the last received map message (grid_map 2.x: msg->header, H23).
  std_msgs::msg::Header map_header_;
  /// Last odometry position (x, y) [m].
  Eigen::Vector2d robot_position_ = Eigen::Vector2d::Zero();
  bool has_map_ = false;
  bool has_odom_ = false;
};

}  // namespace curb_detection
