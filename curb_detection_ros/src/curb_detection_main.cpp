#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "curb_detection_ros/node/curb_detection_node.h"

int main(int argc, char** argv) {
  int code = 0;
  try {
    // rclcpp::init is inside the try: it throws for invalid ROS arguments, e.g.
    // a parameter file in the flat format of the former ROS1 node, which then
    // ends the process with FATAL and code 1 like an invalid parameter instead
    // of an uncaught exception that aborts it (port plan H26).
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<curb_detection::CurbDetectionNode>());
  } catch (const std::exception& e) {
    // Invalid parameters (std::invalid_argument) and any other startup error
    // end the process with code 1, as in the former ROS1 node (H26).
    RCLCPP_FATAL(rclcpp::get_logger("curb_detection_node"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();  // returns false if init itself failed
  return code;
}
