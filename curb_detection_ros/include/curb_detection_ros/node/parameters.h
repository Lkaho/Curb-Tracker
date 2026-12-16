#pragma once

#include <string>
#include <vector>

#include <ros/node_handle.h>

#include "curb_detection_ros/core/config.h"

/**
 * @file
 * @brief Configuration of the curb detection node and its loading from the ROS
 *        parameter server.
 *
 * This is the only place of the package that reads ROS parameters.
 */

namespace curb_detection {

/**
 * @brief Complete configuration of CurbDetectionNode.
 *
 * Every field is read by loadNodeConfig() from the parameter
 * "curb_detection/<name>" of the public NodeHandle, i.e.
 * /curb_detection/<name> for a node in the global namespace (Q15). The
 * defaults are those of the original node.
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
   * fit_order (fit.order), ENABLE_DBSCAN (cluster.enable), dbscan_radius
   * (cluster.radius), min_p_in_radius (cluster.min_points), distance_threshold
   * (tracker.distance_threshold) and waypoints_sample_interval
   * (path.sample_interval). All other fields keep their DetectorConfig defaults.
   */
  DetectorConfig detector;
};

/**
 * @brief Reads, validates and returns the node configuration.
 *
 * Reads the 12 parameters "curb_detection/<name>" from @p nh with the types
 * and defaults of the original node. Logs a warning if the crop window is
 * empty (crop_x_low + crop_x_up == 0 or crop_y == 0), because then no curb
 * can be detected.
 *
 * @param nh Public NodeHandle of the node (Q15).
 * @return The configuration; validateNodeConfig() returns no error for it.
 * @throws std::invalid_argument if validateNodeConfig() reports errors; the
 *         message lists all of them (B14).
 */
NodeConfig loadNodeConfig(const ros::NodeHandle& nh);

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
