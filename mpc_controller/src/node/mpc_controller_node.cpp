#include "mpc_controller/node/mpc_controller_node.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "mpc_controller/node/path_conversion.h"
#include "mpc_controller/node/qos.h"

namespace mpc_controller {

namespace {

constexpr double kTimerPeriod = 0.05;  // [s] command period, independent of Ts (P4)

}  // namespace

MpcControllerNode::MpcControllerNode(const rclcpp::NodeOptions& options,
                                     const std::string& share_dir)
    : rclcpp::Node("mpc_node", options),
      node_config_(loadNodeConfig(*this, share_dir)),
      loaded_(mpcc::loadMpccConfig(node_config_.config_file)),
      controller_(loaded_.config),
      visualizer_(*this, node_config_.map_frame_id),
      cmd_pub_(create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", commandQoS())),
      odom_sub_(create_subscription<nav_msgs::msg::Odometry>(
          "/odometry/filtered", odometryQoS(),
          std::bind(&MpcControllerNode::odomCallback, this, std::placeholders::_1))),
      path_sub_(create_subscription<sensor_msgs::msg::PointCloud2>(
          "/tracking_path", trackingPathQoS(),
          std::bind(&MpcControllerNode::pathCallback, this, std::placeholders::_1))),
      // ROS time (the node clock), like the timer of the former ROS1 node (H20).
      timer_(rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(kTimerPeriod),
                                  [this] { timerCallback(); })) {
  for (const std::string& warning : loaded_.warnings) {
    RCLCPP_WARN(get_logger(), "%s", warning.c_str());
  }
  RCLCPP_INFO(get_logger(),
              "Configuration %s (model %s, cost %s, bounds %s, normalization %s): "
              "Ts %g s, n_sqp %d, initial_velocity %g m/s; marker frame '%s'; %s",
              loaded_.config_file.c_str(), loaded_.resolved_files[0].c_str(),
              loaded_.resolved_files[1].c_str(), loaded_.resolved_files[2].c_str(),
              loaded_.resolved_files[3].c_str(), loaded_.config.solver.Ts,
              loaded_.config.solver.n_sqp, loaded_.config.model.initial_velocity,
              node_config_.map_frame_id.c_str(), interfaceSummary().c_str());
}

std::string MpcControllerNode::interfaceSummary() const {
  return "subscribes " + std::string(odom_sub_->get_topic_name()) + " (nav_msgs/Odometry), " +
         path_sub_->get_topic_name() + " (sensor_msgs/PointCloud2); publishes " +
         cmd_pub_->get_topic_name() + " (geometry_msgs/Twist), markers " +
         visualizer_.topicSummary();
}

void MpcControllerNode::odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
  const Eigen::Quaterniond q(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                             msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
  const Eigen::Matrix3d R(q);
  const double yaw = std::atan2(R(1, 0), R(0, 0));
  controller_.setPose(msg->pose.pose.position.x, msg->pose.pose.position.y, yaw);
  odom_frame_ = stripLeadingSlashes(msg->header.frame_id);
}

void MpcControllerNode::pathCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) {
  const PathParseResult parsed = pathFromCloud(*msg);
  std::string reason;
  if (!parsed.ok) {
    if (parsed.error == kEmptyCloudError) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No track and curb received");
      return;
    }
    reason = parsed.error;
  } else if (!controller_.setPath(parsed.x, parsed.y)) {
    reason = std::to_string(parsed.x.size()) +
             " points rejected by the spline (need >= 3 finite points with strictly increasing "
             "arc length)";
  }
  if (!reason.empty()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Ignoring invalid tracking path: %s",
                         reason.c_str());
    return;
  }

  path_header_ = msg->header;
  visualizer_.drawFollowPath(controller_.path(), path_header_);

  // The path is used in the odometry frame without any transform (P19).
  const std::string path_frame = stripLeadingSlashes(msg->header.frame_id);
  if (!odom_frame_.empty() && path_frame != odom_frame_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                         "tracking path frame '%s' differs from odometry frame '%s'; no "
                         "transform is applied",
                         path_frame.c_str(), odom_frame_.c_str());
  }
}

void MpcControllerNode::timerCallback() {
  if (!controller_.hasPose()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No odom received");
    return;
  }
  if (!controller_.hasPath()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No track and curb received");
    return;
  }
  const std::optional<mpcc::ControllerStep> step = controller_.step();
  if (!step) {
    return;
  }
  visualizer_.drawProjectionState(step->solve.warm_start);

  const int n_sqp = controller_.config().solver.n_sqp;
  if (step->solve.failed_qp_solves >= std::max(n_sqp - 1, 1)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                         "MPCC: %d of %d QP solves failed (last status %d, %d consecutive failed "
                         "cycles)",
                         step->solve.failed_qp_solves, n_sqp, step->solve.last_status,
                         step->solve.consecutive_failed_ticks);
  }
  if (step->solve.warm_start_reset) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                         "MPCC: warm start reset after %d consecutive failed cycles",
                         step->solve.consecutive_failed_ticks);
  }
  RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 500, "MPCC: v %.3f delta %.3f",
                        step->solve.horizon[0].xk.v, step->state.delta);

  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = step->command.linear;
  cmd.angular.z = step->command.angular;
  if (!std::isfinite(cmd.linear.x) || !std::isfinite(cmd.angular.z)) {
    // Published unchanged (Q15).
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                          "MPCC: non-finite command (linear %f, angular %f) is being published",
                          cmd.linear.x, cmd.angular.z);
  }
  cmd_pub_->publish(cmd);
  visualizer_.drawPredictPath(step->solve.horizon, path_header_);
}

}  // namespace mpc_controller
