#pragma once

#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>

#include "mpc_controller/core/config_loader.h"
#include "mpc_controller/core/controller.h"
#include "mpc_controller/node/node_config.h"
#include "mpc_controller/node/visualizer.h"

namespace mpc_controller {

// ROS2 node wrapping mpcc::MpccController (P16, P4). QoS in node/qos.h:
// KeepLast(<former queue size>), reliable, volatile.
//   subscribes /odometry/filtered (nav_msgs/msg/Odometry, depth 1) and
//   /tracking_path (sensor_msgs/msg/PointCloud2, depth 1);
//   publishes /cmd_vel (geometry_msgs/msg/Twist, depth 200) from a 0.05 s
//   timer, and the markers of Visualizer.
// Parameters: see loadNodeConfig(); they are read, and the JSON configuration
// is loaded and validated, before any publisher, subscription or timer of this
// node is created.
// Threading (port plan H21): the callbacks run in one single-threaded executor
// (rclcpp::spin() in main()), as in the former ROS1 node; no locking is done.
// Timer (H20): the timer runs on the node clock (ROS time), so use_sim_time and
// bag playback work; with use_sim_time it does not fire before /clock arrives.
class MpcControllerNode : public rclcpp::Node {
 public:
  // Loads the parameters and the JSON configuration, creates the controller
  // and the visualizer, then the /cmd_vel publisher, the subscriptions and the
  // timer. Logs the configuration warnings and a summary of the configuration
  // and the interface. The default node name is "mpc_node". share_dir is the
  // share directory of the package (see loadNodeConfig()); tests inject their
  // own. Throws mpcc::ConfigError for an invalid configuration.
  explicit MpcControllerNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
                             const std::string& share_dir = packageShareDirectory());

  // The callbacks are bound to this.
  MpcControllerNode(const MpcControllerNode&) = delete;
  MpcControllerNode& operator=(const MpcControllerNode&) = delete;
  MpcControllerNode(MpcControllerNode&&) = delete;
  MpcControllerNode& operator=(MpcControllerNode&&) = delete;

  // Resolved (remapped) names of all subscribed and published topics.
  std::string interfaceSummary() const;

 private:
  // Sets the pose (yaw from the rotation matrix, P23) and remembers the
  // odometry frame. The twist is not used (B4).
  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& msg);
  // Replaces the path; invalid clouds and paths rejected by the spline are
  // ignored and the previous path is kept (B2, B8).
  void pathCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg);
  // One control cycle: project_state marker, /cmd_vel, predict_path marker.
  void timerCallback();

  // Declaration order matters: the configuration comes first, so an invalid
  // configuration fails fast before this node creates any publisher,
  // subscription or timer (port plan H26).
  NodeConfig node_config_;
  mpcc::LoadedConfig loaded_;
  mpcc::MpccController controller_;
  Visualizer visualizer_;
  std_msgs::msg::Header path_header_;  // header of the last accepted path
  std::string odom_frame_;             // frame of the last odometry, leading '/' removed

  // Declared last so that they are destroyed first: their callbacks use the
  // members above.
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr path_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace mpc_controller
