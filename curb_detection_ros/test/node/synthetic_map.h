#pragma once

#include <cstdint>
#include <limits>
#include <memory>
#include <string>

#include <Eigen/Core>
#include <grid_map_core/GridMap.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <rclcpp/time.hpp>

/**
 * @file
 * @brief Synthetic elevation map with one straight curb, for the node tests
 *        and test fixtures (header-only, no gtest dependency).
 */

namespace curb_detection {
namespace test {

/// Height of the curb cells [m].
constexpr float kCurbHeight = 0.15f;
/// y of the curb cells: the high cells next to the step at y = 1.0 [m].
constexpr double kCurbY = 1.05;

/**
 * @brief Map message with the geometry of makeMap() in
 *        test/core/test_curb_detector.cpp.
 *
 * 10 m x 10 m, resolution 0.1 m, centred at the origin, one layer "elevation":
 * kCurbHeight where the cell centre has y > 1.0, else 0.
 *
 * @param stamp        Stamp of the message header.
 * @param frame        Frame of the map.
 * @param unknown_rows Number of rows at the far edge (+x) without a height (NaN).
 */
inline grid_map_msgs::msg::GridMap makeSyntheticMap(const rclcpp::Time& stamp,
                                                    const std::string& frame,
                                                    int unknown_rows = 0) {
  grid_map::GridMap map({"elevation"});
  map.setFrameId(frame);
  map.setTimestamp(static_cast<grid_map::Time>(stamp.nanoseconds()));
  map.setGeometry(grid_map::Length(10.0, 10.0), 0.1, grid_map::Position(0.0, 0.0));
  grid_map::Matrix& elevation = map["elevation"];
  for (Eigen::Index i = 0; i < elevation.rows(); ++i) {
    for (Eigen::Index j = 0; j < elevation.cols(); ++j) {
      grid_map::Position position;
      map.getPosition(grid_map::Index(i, j), position);
      elevation(i, j) = position.y() > 1.0 ? kCurbHeight : 0.f;
    }
  }
  elevation.topRows(unknown_rows).setConstant(std::numeric_limits<float>::quiet_NaN());
  const std::unique_ptr<grid_map_msgs::msg::GridMap> msg =
      grid_map::GridMapRosConverter::toMessage(map);
  // Assigned explicitly so that the stamp is exactly the given one.
  msg->header.stamp = stamp;
  return *msg;
}

}  // namespace test
}  // namespace curb_detection
