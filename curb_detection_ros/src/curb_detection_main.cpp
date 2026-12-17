#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "curb_detection_ros/node/curb_detection_node.h"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<curb_detection::CurbDetectionNode>());
  } catch (const std::exception& e) {
    // Invalid parameters (std::invalid_argument) and any other startup error
    // end the process with code 1, as in the former ROS1 node (H26).
    RCLCPP_FATAL(rclcpp::get_logger("curb_detection_node"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
