#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>

#include "log_capture.h"

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  // After rclcpp::init(), which installs the rclcpp log output handler.
  curb_detection::test::installLogCapture();
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
