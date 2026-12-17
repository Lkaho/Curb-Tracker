#include <chrono>
#include <memory>
#include <string>

#include <grid_map_msgs/msg/grid_map.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "synthetic_map.h"

// Test fixture of the launch tests (port plan 10.2): publishes the synthetic
// elevation map of synthetic_map.h and the odometry of a robot at the origin,
// the inputs of the curb_detection node. It republishes both periodically, so
// that a subscription that is discovered late cannot miss the inputs (reliable,
// volatile topics do not deliver earlier messages to late subscriptions). The
// timers run on wall time, so that the fixture also publishes before /clock
// exists; the stamps come from now(), which is the simulation time with
// use_sim_time.
//
// Parameters: map_topic, odom_topic, frame_id (frame of the map and of the
// odometry header), child_frame_id (odometry child frame), map_period and
// odom_period [s].

namespace {

class SyntheticInputs : public rclcpp::Node {
 public:
  SyntheticInputs()
      : rclcpp::Node("synthetic_inputs"),
        frame_id_(declare_parameter<std::string>("frame_id", "map")),
        child_frame_id_(declare_parameter<std::string>("child_frame_id", "base_link")) {
    const std::string map_topic =
        declare_parameter<std::string>("map_topic", "/elevation_mapping/elevation_map_raw");
    const std::string odom_topic = declare_parameter<std::string>("odom_topic", "/odom");
    const double map_period = declare_parameter<double>("map_period", 0.5);
    const double odom_period = declare_parameter<double>("odom_period", 0.1);

    const rclcpp::QoS qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    map_pub_ = create_publisher<grid_map_msgs::msg::GridMap>(map_topic, qos);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic, qos);

    map_timer_ =
        create_wall_timer(std::chrono::duration<double>(map_period), [this] { publishMap(); });
    odom_timer_ = create_wall_timer(std::chrono::duration<double>(odom_period),
                                    [this] { publishOdometry(); });
  }

 private:
  void publishMap() { map_pub_->publish(curb_detection::test::makeSyntheticMap(now(), frame_id_)); }

  void publishOdometry() {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = now();
    odom.header.frame_id = frame_id_;
    odom.child_frame_id = child_frame_id_;
    odom.pose.pose.orientation.w = 1.0;
    odom_pub_->publish(odom);
  }

  const std::string frame_id_;
  const std::string child_frame_id_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::TimerBase::SharedPtr map_timer_;
  rclcpp::TimerBase::SharedPtr odom_timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SyntheticInputs>());
  rclcpp::shutdown();
  return 0;
}
