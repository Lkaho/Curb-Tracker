#pragma once

#include <string>

#include <rclcpp/node.hpp>

namespace mpc_controller {

// ROS2 parameters of the node. Both are parameters of the node itself
// (node-private, no prefix); the former ROS1 node read
// "mpc_controller/config_file" and "mpc_controller/map_frame_id" relative to
// its namespace (port plan H11).
struct NodeConfig {
  std::string config_file;   // absolute, lexically normalized path of config.json
  std::string map_frame_id;  // frame_id of all three markers (B5)
};

// Share directory of the installed mpc_controller package
// (ament_index_cpp::get_package_share_directory), or "" if the package is not
// found in the ament index (port plan H16).
std::string packageShareDirectory();

// Declares and reads the parameters of node (string, read-only, no range):
//   config_file   default <share_dir>/config/config.json ("" if share_dir is
//                 empty); a relative value is resolved against share_dir
//                 (mpcc::resolveConfigFilePath), never against the working
//                 directory of the process; an absolute one is lexically
//                 normalized;
//   map_frame_id  default "odom", used as is.
// share_dir is the share directory of the package, normally
// packageShareDirectory(); tests inject their own.
// Throws mpcc::ConfigError if a parameter is given with a type other than
// string, if the config_file value is empty, or if share_dir is empty while
// config_file is relative or not given (port plan H17).
NodeConfig loadNodeConfig(rclcpp::Node& node, const std::string& share_dir);

}  // namespace mpc_controller
