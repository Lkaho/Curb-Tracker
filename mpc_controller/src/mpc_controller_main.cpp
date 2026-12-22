#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "mpc_controller/node/mpc_controller_node.h"

int main(int argc, char** argv) {
  std::shared_ptr<mpc_controller::MpcControllerNode> node;
  try {
    // rclcpp::init is inside the try: it throws for invalid ROS arguments, e.g.
    // a parameter file in the format of the former ROS1 node, which then ends
    // the process with FATAL and code 1 like a configuration error instead of
    // aborting it (port plan H26).
    rclcpp::init(argc, argv);
    node = std::make_shared<mpc_controller::MpcControllerNode>();
  } catch (const std::exception& e) {
    // mpcc::ConfigError and any other startup error (H26).
    RCLCPP_FATAL(rclcpp::get_logger("mpc_node"), "%s", e.what());
    rclcpp::shutdown();  // returns false if init itself failed
    return 1;
  }
  rclcpp::spin(node);
  // Destroy the node while the rclcpp SIGINT handler is still installed:
  // rclcpp::shutdown() uninstalls it, and a SIGINT that arrives during the
  // destruction would then kill the process. Same order as
  // curb_detection_main.cpp (port plan H26, T9).
  node.reset();
  rclcpp::shutdown();
  return 0;
}
