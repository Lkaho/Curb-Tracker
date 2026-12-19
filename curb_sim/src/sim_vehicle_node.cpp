// sim_vehicle: the vehicle interface of the simulation.
//
// - /cmd_vel (geometry_msgs/Twist: linear.x forward speed, angular.z yaw rate,
//   as mpc_controller publishes it) is limited like a car-like vehicle
//   (CommandLimiter) and sent at a fixed rate to /sim/cmd_vel, the command
//   topic of the gazebo_ros_planar_move plugin. Without a command for
//   command_timeout seconds the vehicle brakes to a stop.
// - /sim/ground_truth (nav_msgs/Odometry, the pose of the model in the Gazebo
//   world from the plugin) is republished on /odom in an odometry frame that
//   starts at the first received pose, together with the TF odom_frame_id ->
//   base_frame_id. The odometry is exact (no drift, no noise).
//
// Timers and stamps use ROS time; run it with use_sim_time:=true.

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "curb_sim/vehicle_model.h"

namespace curb_sim {

namespace {

rcl_interfaces::msg::ParameterDescriptor describe(const std::string& text) {
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = text;
  descriptor.read_only = true;
  return descriptor;
}

}  // namespace

class SimVehicleNode : public rclcpp::Node {
 public:
  SimVehicleNode() : rclcpp::Node("sim_vehicle") {
    loadLimits();
    command_timeout_ = declare_parameter<double>(
        "command_timeout", 0.5,
        describe("Brake to a stop when no /cmd_vel arrived for this long [s], > 0."));
    const double rate = declare_parameter<double>(
        "rate", 50.0, describe("Rate of /sim/cmd_vel [Hz] (ROS time), > 0."));
    odom_frame_id_ = declare_parameter<std::string>(
        "odom_frame_id", "odom", describe("Frame of /odom and parent frame of the TF."));
    base_frame_id_ = declare_parameter<std::string>(
        "base_frame_id", "base_footprint",
        describe("Child frame of /odom and of the TF (the root link of the vehicle model)."));
    publish_tf_ = declare_parameter<bool>(
        "publish_tf", true, describe("Publish the TF odom_frame_id -> base_frame_id."));

    std::vector<std::string> errors = validate(limits_);
    if (!(command_timeout_ > 0.0)) {
      errors.push_back("command_timeout must be > 0");
    }
    if (!(rate > 0.0)) {
      errors.push_back("rate must be > 0");
    }
    if (!errors.empty()) {
      std::ostringstream message;
      message << "Invalid parameters of sim_vehicle:";
      for (const auto& error : errors) {
        message << "\n  - " << error;
      }
      throw std::invalid_argument(message.str());
    }
    limiter_.emplace(limits_);

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/sim/cmd_vel", rclcpp::QoS(1));
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::QoS(10));
    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", rclcpp::QoS(1), [this](const geometry_msgs::msg::Twist::ConstSharedPtr msg) {
          target_ = VelocityCommand{msg->linear.x, msg->angular.z};
          last_command_time_ = now();
        });
    ground_truth_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/sim/ground_truth", rclcpp::QoS(10),
        [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg) { groundTruthCallback(*msg); });
    timer_ = rclcpp::create_timer(
        this, get_clock(),
        rclcpp::Duration(std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / rate))),
        [this]() { timerCallback(); });

    RCLCPP_INFO(get_logger(),
                "Vehicle limits: wheelbase %.3f m, steering %.3f rad, speed [-%.2f, %.2f] m/s, "
                "acceleration %.2f m/s^2; command timeout %.2f s",
                limits_.wheelbase, limits_.max_steering_angle, limits_.max_reverse_speed,
                limits_.max_speed, limits_.max_acceleration, command_timeout_);
  }

 private:
  void loadLimits() {
    VehicleLimits defaults;
    limits_.wheelbase = declare_parameter<double>(
        "wheelbase", defaults.wheelbase, describe("Wheelbase [m], > 0."));
    limits_.max_steering_angle = declare_parameter<double>(
        "max_steering_angle", defaults.max_steering_angle,
        describe("Steering limit [rad], in (0, pi/2); limits the curvature to "
                 "tan(max_steering_angle) / wheelbase."));
    limits_.max_speed = declare_parameter<double>("max_speed", defaults.max_speed,
                                                  describe("Forward speed limit [m/s], >= 0."));
    limits_.max_reverse_speed = declare_parameter<double>(
        "max_reverse_speed", defaults.max_reverse_speed,
        describe("Backward speed limit [m/s], >= 0."));
    limits_.max_acceleration = declare_parameter<double>(
        "max_acceleration", defaults.max_acceleration,
        describe("Acceleration and deceleration limit [m/s^2], > 0."));
  }

  void timerCallback() {
    const rclcpp::Time stamp = now();
    double dt = 0.0;
    if (last_tick_) {
      dt = (stamp - *last_tick_).seconds();
    }
    last_tick_ = stamp;

    // Zero (brake) until the first command and after a timeout.
    VelocityCommand target;
    if (last_command_time_ && (stamp - *last_command_time_).seconds() <= command_timeout_) {
      target = target_;
      timed_out_ = false;
    } else if (last_command_time_ && !timed_out_) {
      RCLCPP_WARN(get_logger(), "No /cmd_vel for %.2f s: braking", command_timeout_);
      timed_out_ = true;
    }

    const VelocityCommand output = limiter_->update(target, dt);
    geometry_msgs::msg::Twist twist;
    twist.linear.x = output.speed;
    twist.angular.z = output.yaw_rate;
    cmd_pub_->publish(twist);
  }

  void groundTruthCallback(const nav_msgs::msg::Odometry& msg) {
    const auto& p = msg.pose.pose.position;
    const auto& q = msg.pose.pose.orientation;
    const Pose2D pose{p.x, p.y, p.z, yawFromQuaternion(q.x, q.y, q.z, q.w)};
    if (!origin_) {
      origin_ = pose;
      RCLCPP_INFO(get_logger(),
                  "Odometry frame '%s' starts at the first ground-truth pose (%.3f, %.3f, %.3f), "
                  "yaw %.3f rad, of frame '%s'",
                  odom_frame_id_.c_str(), pose.x, pose.y, pose.z, pose.yaw,
                  msg.header.frame_id.c_str());
    }
    const Pose2D relative = relativePose(*origin_, pose);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = msg.header.stamp;
    odom.header.frame_id = odom_frame_id_;
    odom.child_frame_id = base_frame_id_;
    odom.pose.pose.position.x = relative.x;
    odom.pose.pose.position.y = relative.y;
    odom.pose.pose.position.z = relative.z;
    odom.pose.pose.orientation.z = std::sin(relative.yaw / 2.0);
    odom.pose.pose.orientation.w = std::cos(relative.yaw / 2.0);
    // The twist of the plugin is in the child frame already.
    odom.twist.twist = msg.twist.twist;
    for (int i = 0; i < 6; ++i) {
      odom.pose.covariance[i * 7] = 1e-6;
      odom.twist.covariance[i * 7] = 1e-6;
    }
    odom_pub_->publish(odom);

    if (tf_broadcaster_) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header = odom.header;
      transform.child_frame_id = base_frame_id_;
      transform.transform.translation.x = relative.x;
      transform.transform.translation.y = relative.y;
      transform.transform.translation.z = relative.z;
      transform.transform.rotation = odom.pose.pose.orientation;
      tf_broadcaster_->sendTransform(transform);
    }
  }

  VehicleLimits limits_;
  std::optional<CommandLimiter> limiter_;  // set once the limits are valid
  double command_timeout_ = 0.5;
  std::string odom_frame_id_;
  std::string base_frame_id_;
  bool publish_tf_ = true;

  VelocityCommand target_;
  std::optional<rclcpp::Time> last_command_time_;
  std::optional<rclcpp::Time> last_tick_;
  bool timed_out_ = false;
  std::optional<Pose2D> origin_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ground_truth_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace curb_sim

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  std::shared_ptr<curb_sim::SimVehicleNode> node;
  try {
    node = std::make_shared<curb_sim::SimVehicleNode>();
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("sim_vehicle"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
