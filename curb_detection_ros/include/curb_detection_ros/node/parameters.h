#pragma once

#include <string>
#include <vector>

#include <rclcpp/node.hpp>

#include "curb_detection_ros/core/config.h"

/**
 * @file
 * @brief Configuration of the curb detection node and its loading from the
 *        ROS2 node parameters.
 *
 * This is the only place of the package that reads ROS parameters.
 */

namespace curb_detection {

/**
 * @brief Complete configuration of CurbDetectionNode.
 *
 * Every field is read by loadNodeConfig() from a parameter of the node itself
 * (node-private, no prefix: e.g. wheel_diameter). The former ROS1 node read
 * /curb_detection/<name> (port plan H11). The defaults are those of the
 * original node.
 */
struct NodeConfig {
  /**
   * @brief Map frame (parameter map_frame_id).
   *
   * Source frame of the TF lookup, frame of /tracking_path and of the
   * map-frame markers. Stored exactly as configured; only the TF lookup
   * ignores one leading '/' (Q8).
   */
  std::string map_frame_id = "map";
  /**
   * @brief Robot base frame (parameter base_frame_id).
   *
   * Target frame of the TF lookup and frame of the base-frame markers. Stored
   * exactly as configured; only the TF lookup ignores one leading '/' (Q8).
   */
  std::string base_frame_id = "base_link";
  /// Frequency of the detection timer [Hz] (parameter curb_detection_rate); must be > 0.
  double detection_rate = 10.0;
  /**
   * @brief Parameters of the detection pipeline.
   *
   * Read from the parameters crop_x_low, crop_x_up, crop_y (preprocess.crop),
   * wheel_diameter (preprocess.wheel_diameter), ENABLE_DBSCAN (cluster.enable), dbscan_radius
   * (cluster.radius), min_p_in_radius (cluster.min_points), distance_threshold
   * (tracker.distance_threshold) and waypoints_sample_interval
   * (path.sample_interval). All other fields keep their DetectorConfig defaults.
   */
  DetectorConfig detector;
};

/**
 * @brief Declares the node parameters, then reads, validates and returns the
 *        node configuration.
 *
 * Declares the 13 parameters on @p node with the defaults of the original
 * node, each with a read-only descriptor (description, rule text, no range;
 * port plan H12). Type rules (H13): a double parameter accepts an integer
 * value, an integer parameter accepts an integral floating-point value; any
 * other type mismatch, a non-integral value for an integer parameter and an
 * integer outside the int range (H14) are errors. Unknown parameters are
 * ignored.
 *
 * Logs a warning if the crop window is empty (crop_x_low + crop_x_up == 0 or
 * crop_y == 0), because then no curb can be detected.
 *
 * @param node Node whose parameters are declared and read.
 * @return The configuration; validateNodeConfig() returns no error for it.
 * @throws std::invalid_argument if a parameter has a wrong type or is out of
 *         range, or if validateNodeConfig() reports errors; the message lists
 *         all of them (B14, H15).
 */
NodeConfig loadNodeConfig(rclcpp::Node& node);

/**
 * @brief Checks the parameter values.
 *
 * Runs DetectorConfig::validate() and additionally requires
 * detection_rate > 0 (NaN is rejected).
 *
 * @param config Configuration to check.
 * @return One human-readable message per violation; empty if the
 *         configuration is valid.
 */
std::vector<std::string> validateNodeConfig(const NodeConfig& config);

}  // namespace curb_detection
