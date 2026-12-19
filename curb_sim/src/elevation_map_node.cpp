// elevation_map: turns the LiDAR point cloud into the elevation map that
// curb_detection_ros reads.
//
// Every cloud on /rs_points (sensor_msgs/PointCloud2) whose transform into
// map_frame_id is available (tf2 MessageFilter) is fused into a GridMap
// (ElevationMapper). Before that the map is moved so that its centre is
// (map_center_offset_x, map_center_offset_y) in robot_frame_id. The map is
// published on /elevation_mapping/elevation_map_raw (grid_map_msgs/GridMap,
// frame map_frame_id, stamp of the cloud, default start index, layer
// "elevation" by default) after every cloud.
//
// Run it with use_sim_time:=true in the simulation.

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <message_filters/subscriber.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/exceptions.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/buffer_interface.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_listener.h>

#include "curb_sim/elevation_mapper.h"

namespace curb_sim {

namespace {

rcl_interfaces::msg::ParameterDescriptor describe(const std::string& text) {
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = text;
  descriptor.read_only = true;
  return descriptor;
}

}  // namespace

class ElevationMapNode : public rclcpp::Node {
 public:
  ElevationMapNode() : rclcpp::Node("elevation_map") {
    map_frame_id_ = declare_parameter<std::string>(
        "map_frame_id", "odom", describe("Frame of the map (the odometry frame)."));
    robot_frame_id_ = declare_parameter<std::string>(
        "robot_frame_id", "base_link", describe("Frame the map centre follows."));
    offset_x_ = declare_parameter<double>(
        "map_center_offset_x", 2.5,
        describe("Map centre in robot_frame_id, x (forward) [m]. The map stays axis-aligned "
                 "in map_frame_id; only its centre follows the robot."));
    offset_y_ = declare_parameter<double>("map_center_offset_y", 0.0,
                                          describe("Map centre in robot_frame_id, y [m]."));
    min_range_ = declare_parameter<double>(
        "min_range", 0.4, describe("Points closer to the sensor are dropped [m], >= 0."));
    max_range_ = declare_parameter<double>(
        "max_range", 15.0, describe("Points farther from the sensor are dropped [m], > min_range."));

    ElevationMapperConfig config;
    config.layer = declare_parameter<std::string>("layer", config.layer,
                                                  describe("Name of the height layer."));
    config.length_x = declare_parameter<double>("length_x", config.length_x,
                                                describe("Map size along x [m], > 0."));
    config.length_y = declare_parameter<double>("length_y", config.length_y,
                                                describe("Map size along y [m], > 0."));
    config.resolution =
        declare_parameter<double>("resolution", config.resolution, describe("Cell size [m], > 0."));
    config.min_height = declare_parameter<double>(
        "min_height", config.min_height,
        describe("Points lower than this (map frame) are dropped [m]."));
    config.max_height = declare_parameter<double>(
        "max_height", config.max_height,
        describe("Points higher than this (map frame) are dropped [m], >= min_height."));
    config.fusion_weight = declare_parameter<double>(
        "fusion_weight", config.fusion_weight,
        describe("Weight of a new scan in the fused cell height, in (0, 1]."));
    config.hole_fill_passes = static_cast<int>(declare_parameter<int64_t>(
        "hole_fill_passes", config.hole_fill_passes,
        describe("Hole filling passes of the published map, >= 0.")));
    config.hole_fill_min_neighbours = static_cast<int>(declare_parameter<int64_t>(
        "hole_fill_min_neighbours", config.hole_fill_min_neighbours,
        describe("Valid 8-neighbours an empty cell needs to be filled, in [1, 8].")));

    std::vector<std::string> errors = validate(config);
    if (!(min_range_ >= 0.0)) {
      errors.push_back("min_range must be >= 0");
    }
    if (!(max_range_ > min_range_)) {
      errors.push_back("max_range must be > min_range");
    }
    if (!errors.empty()) {
      std::ostringstream message;
      message << "Invalid parameters of elevation_map:";
      for (const auto& error : errors) {
        message << "\n  - " << error;
      }
      throw std::invalid_argument(message.str());
    }
    mapper_ = std::make_unique<ElevationMapper>(config, map_frame_id_);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_buffer_->setCreateTimerInterface(std::make_shared<tf2_ros::CreateTimerROS>(
        get_node_base_interface(), get_node_timers_interface()));
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, false);

    map_pub_ = create_publisher<grid_map_msgs::msg::GridMap>(
        "/elevation_mapping/elevation_map_raw",
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile());

    cloud_sub_.subscribe(this, "/rs_points", rmw_qos_profile_sensor_data);
    tf_filter_ = std::make_shared<tf2_ros::MessageFilter<sensor_msgs::msg::PointCloud2>>(
        cloud_sub_, *tf_buffer_, map_frame_id_, 5, get_node_logging_interface(),
        get_node_clock_interface(), std::chrono::milliseconds(500));
    tf_filter_->registerCallback(
        std::bind(&ElevationMapNode::cloudCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
                "Map %.1f x %.1f m, resolution %.2f m, frame '%s', centre (%.2f, %.2f) in '%s'",
                config.length_x, config.length_y, config.resolution, map_frame_id_.c_str(),
                offset_x_, offset_y_, robot_frame_id_.c_str());
  }

 private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) {
    // The tf2::TimePoint overload has no timeout and needs no dedicated TF
    // thread (the listener runs on this node's executor). The rclcpp::Time
    // overload forwards to the one with a timeout, which logs an error on every
    // call without a dedicated thread (as in curb_detection_ros).
    const tf2::TimePoint stamp = tf2_ros::fromRclcpp(rclcpp::Time(msg->header.stamp));
    Eigen::Isometry3d map_from_sensor;
    Eigen::Isometry3d map_from_robot;
    try {
      map_from_sensor = tf2::transformToEigen(
          tf_buffer_->lookupTransform(map_frame_id_, msg->header.frame_id, stamp));
      map_from_robot =
          tf2::transformToEigen(tf_buffer_->lookupTransform(map_frame_id_, robot_frame_id_, stamp));
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Cloud dropped: %s", e.what());
      return;
    }

    const Eigen::Vector3d centre = map_from_robot * Eigen::Vector3d(offset_x_, offset_y_, 0.0);
    mapper_->moveTo(grid_map::Position(centre.x(), centre.y()));

    const Eigen::Isometry3f transform = map_from_sensor.cast<float>();
    std::vector<Eigen::Vector3f> points;
    points.reserve(static_cast<std::size_t>(msg->width) * msg->height);
    sensor_msgs::PointCloud2ConstIterator<float> x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(*msg, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
      const Eigen::Vector3f point(*x, *y, *z);
      if (!point.allFinite()) {
        continue;
      }
      const float range = point.norm();
      if (range < min_range_ || range > max_range_) {
        continue;
      }
      points.push_back(transform * point);
    }
    const std::size_t used = mapper_->addScan(points);

    grid_map::GridMap map = mapper_->exportMap();
    map.setTimestamp(rclcpp::Time(msg->header.stamp).nanoseconds());
    map_pub_->publish(*grid_map::GridMapRosConverter::toMessage(map));

    if (!published_) {
      published_ = true;
      RCLCPP_INFO(get_logger(), "First map published (%zu of %zu points used)", used,
                  points.size());
    }
  }

  std::string map_frame_id_;
  std::string robot_frame_id_;
  double offset_x_ = 0.0;
  double offset_y_ = 0.0;
  double min_range_ = 0.0;
  double max_range_ = 0.0;
  bool published_ = false;

  std::unique_ptr<ElevationMapper> mapper_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr map_pub_;
  message_filters::Subscriber<sensor_msgs::msg::PointCloud2> cloud_sub_;
  std::shared_ptr<tf2_ros::MessageFilter<sensor_msgs::msg::PointCloud2>> tf_filter_;
};

}  // namespace curb_sim

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  std::shared_ptr<curb_sim::ElevationMapNode> node;
  try {
    node = std::make_shared<curb_sim::ElevationMapNode>();
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("elevation_map"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
