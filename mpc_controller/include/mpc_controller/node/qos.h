#pragma once

#include <rclcpp/qos.hpp>

// Quality of service of the topics of MpcControllerNode.
//
// Every profile is KeepLast(<queue size of the former ROS1 node>), reliable
// and volatile, the closest match of a ROS1 TCP connection with that queue
// size (port plan H19). The inputs stay reliable (H41): a best-effort
// publisher is incompatible with them, and rclcpp reports that with an
// incompatible QoS warning.

namespace mpc_controller {

// QoS of /tracking_path (former queue size 1).
//
// This is the contract between curb_detection_ros (publisher) and
// mpc_controller (subscriber): it must equal curb_detection::trackingPathQoS()
// (port plan H19).
inline rclcpp::QoS trackingPathQoS() {
  return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
}

// QoS of the input /odometry/filtered (former queue size 1).
inline rclcpp::QoS odometryQoS() {
  return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
}

// QoS of the output /cmd_vel (former queue size 200).
inline rclcpp::QoS commandQoS() {
  return rclcpp::QoS(rclcpp::KeepLast(200)).reliable().durability_volatile();
}

// QoS of the 3 marker topics of Visualizer (former queue size 100).
inline rclcpp::QoS markerQoS() {
  return rclcpp::QoS(rclcpp::KeepLast(100)).reliable().durability_volatile();
}

}  // namespace mpc_controller
