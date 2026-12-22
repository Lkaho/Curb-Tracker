#pragma once

#include <string>

#include <rclcpp/clock.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "mpc_controller/core/arc_spline.h"
#include "mpc_controller/core/types.h"

namespace mpc_controller {

// Publishes the three visualization_msgs::msg::Marker messages of the
// controller. All fields are those of the original visualization code, except
// that every marker uses the frame given to the constructor (map_frame_id, B5).
class Visualizer {
 public:
  // Creates the publishers predict_path, reference and project_state on node
  // (relative names, markerQoS(): KeepLast(100), reliable, volatile) and keeps
  // the node clock for the project_state stamp.
  Visualizer(rclcpp::Node& node, const std::string& frame_id);

  // project_state: SPHERE_LIST (ns "state", id 0, green, 0.2 m spheres) of the
  // warm start positions, stamped with the current time of the node clock (ROS
  // time, port plan H27).
  void drawProjectionState(const mpcc::Horizon& warm_start) const;

  // reference: SPHERE_LIST (ns "reference", id 0, red, 0.1 m spheres) of the
  // path sampled every 0.2 m of arc length, stamped with header.stamp.
  void drawFollowPath(const mpcc::ArcSpline& path, const std_msgs::msg::Header& header) const;

  // predict_path: LINE_STRIP (no ns, id 1000, blue, 0.1 m wide) through the
  // horizon positions, stamped with header.stamp.
  void drawPredictPath(const mpcc::Horizon& horizon, const std_msgs::msg::Header& header) const;

  // Resolved (remapped) topic names of the three marker publishers.
  std::string topicSummary() const;

 private:
  std::string frame_id_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr predict_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr reference_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr project_state_pub_;
};

}  // namespace mpc_controller
