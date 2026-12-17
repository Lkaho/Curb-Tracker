#pragma once

#include <rclcpp/qos.hpp>

/**
 * @file
 * @brief Quality of service of the topics of CurbDetectionNode.
 *
 * Every profile is KeepLast(<queue size of the former ROS1 node>), reliable
 * and volatile, the closest match of a ROS1 TCP connection with that queue
 * size (port plan H19). The inputs stay reliable (H41): a best-effort
 * publisher is incompatible with them, and rclcpp reports that with an
 * incompatible QoS warning.
 */

namespace curb_detection {

/**
 * @brief QoS of /tracking_path (former queue size 1).
 *
 * This is the contract between curb_detection_ros (publisher) and
 * mpc_controller (subscriber): it must equal mpc_controller::trackingPathQoS()
 * (port plan H19).
 */
inline rclcpp::QoS trackingPathQoS() {
  return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
}

/// QoS of the inputs /elevation_mapping/elevation_map_raw and /odom (former queue size 1).
inline rclcpp::QoS inputQoS() {
  return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
}

/// QoS of the 8 marker topics of Visualizer (former queue size 100).
inline rclcpp::QoS markerQoS() {
  return rclcpp::QoS(rclcpp::KeepLast(100)).reliable().durability_volatile();
}

}  // namespace curb_detection
