#include <exception>

#include <ros/ros.h>

#include "curb_detection_ros/node/curb_detection_node.h"
#include "curb_detection_ros/node/parameters.h"

int main(int argc, char** argv) {
  ros::init(argc, argv, "curb_detection_node");
  ros::NodeHandle nh;
  try {
    curb_detection::CurbDetectionNode node(nh, curb_detection::loadNodeConfig(nh));
    ros::spin();
  } catch (const std::exception& e) {
    ROS_FATAL("%s", e.what());
    return 1;
  }
  return 0;
}
