#include "mpc_controller/node/visualizer.h"

#include <Eigen/Core>
#include <geometry_msgs/msg/point.hpp>

#include "mpc_controller/node/qos.h"

namespace mpc_controller {

namespace {

geometry_msgs::msg::Point groundPoint(const double x, const double y) {
  geometry_msgs::msg::Point p;
  p.x = x;
  p.y = y;
  p.z = 0.0;
  return p;
}

}  // namespace

Visualizer::Visualizer(rclcpp::Node& node, const std::string& frame_id)
    : frame_id_(frame_id),
      clock_(node.get_clock()),
      predict_pub_(
          node.create_publisher<visualization_msgs::msg::Marker>("predict_path", markerQoS())),
      reference_pub_(
          node.create_publisher<visualization_msgs::msg::Marker>("reference", markerQoS())),
      project_state_pub_(
          node.create_publisher<visualization_msgs::msg::Marker>("project_state", markerQoS())) {}

void Visualizer::drawProjectionState(const mpcc::Horizon& warm_start) const {
  visualization_msgs::msg::Marker state;
  state.header.frame_id = frame_id_;
  state.header.stamp = clock_->now();
  state.ns = "state";
  state.id = 0;
  state.type = visualization_msgs::msg::Marker::SPHERE_LIST;
  state.action = visualization_msgs::msg::Marker::ADD;
  state.pose.orientation.w = 1.0;
  state.scale.x = 0.2;
  state.scale.y = 0.2;
  state.scale.z = 0.2;
  state.color.a = 1.0;
  state.color.r = 0.0;
  state.color.g = 1.0;
  state.color.b = 0.0;
  for (const mpcc::OptVariables& stage : warm_start) {
    state.points.push_back(groundPoint(stage.xk.X, stage.xk.Y));
  }
  project_state_pub_->publish(state);
}

void Visualizer::drawFollowPath(const mpcc::ArcSpline& path,
                                const std_msgs::msg::Header& header) const {
  visualization_msgs::msg::Marker ref;
  ref.header.frame_id = frame_id_;
  ref.header.stamp = header.stamp;
  ref.ns = "reference";
  ref.id = 0;
  ref.type = visualization_msgs::msg::Marker::SPHERE_LIST;
  ref.action = visualization_msgs::msg::Marker::ADD;
  ref.pose.orientation.w = 1.0;
  ref.scale.x = 0.1;
  ref.scale.y = 0.1;
  ref.scale.z = 0.1;
  ref.color.a = 1.0;
  ref.color.r = 1.0;
  ref.color.g = 0.0;
  ref.color.b = 0.0;
  const double length = path.length();
  for (double i = 0.0; i < length; i += 0.2) {
    const Eigen::Vector2d pos = path(i, 0);
    ref.points.push_back(groundPoint(pos(0), pos(1)));
  }
  reference_pub_->publish(ref);
}

void Visualizer::drawPredictPath(const mpcc::Horizon& horizon,
                                 const std_msgs::msg::Header& header) const {
  visualization_msgs::msg::Marker line_strip;
  line_strip.header.frame_id = frame_id_;
  line_strip.header.stamp = header.stamp;
  line_strip.type = visualization_msgs::msg::Marker::LINE_STRIP;
  line_strip.action = visualization_msgs::msg::Marker::ADD;
  line_strip.id = 1000;
  line_strip.pose.orientation.w = 1.0;
  line_strip.color.r = 0;
  line_strip.color.g = 0;
  line_strip.color.b = 1;
  line_strip.color.a = 1;
  line_strip.scale.x = 0.1;
  for (const mpcc::OptVariables& stage : horizon) {
    line_strip.points.push_back(groundPoint(stage.xk.X, stage.xk.Y));
  }
  predict_pub_->publish(line_strip);
}

std::string Visualizer::topicSummary() const {
  return std::string(predict_pub_->get_topic_name()) + ", " + reference_pub_->get_topic_name() +
         ", " + project_state_pub_->get_topic_name();
}

}  // namespace mpc_controller
